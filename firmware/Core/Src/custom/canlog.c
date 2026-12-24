#include "canlog.h"
#include "can.h"
#include "canpoll.h"
#include "candiag.h"
#include "kline.h"      /* KLine_IsActive/KLine_Tick — TIM6 dispatch */
#include "filter.h"     /* frame filter: RX hook and tick */
#include "tim.h"
#include <string.h>

// Tracks hardware rollovers (every 71.5 minutes) to build the upper 32-bits
static volatile uint32_t tim5_overflow_count = 0;

static volatile uint8_t overrunCount = 0;

static volatile bool canInitialised = false;
static volatile bool canActiveMode = false;   /* true = CAN_MODE_NORMAL, can transmit */

// Paused by the user via S2. Independent of bench mode and of CAN
// silent/normal mode — don't conflate them.
//
// Pause deliberately does NOT force a sync or track pending data. Pausing
// means "I have enough", so anything stranded in the ring at that moment is
// expendable — powering off during a pause loses it and that's accepted.
// Resuming simply appends the next frame and carries on.
static volatile bool loggingPaused = false;

#define SYNC_EVERY_N_SWAPS 20
static uint32_t insertRolloverCounter = 0;

/*
 * LED indicators.
 *
 * Both live here rather than in appmode.c so each compare register has exactly
 * one writer — two owners with separate state flags drift out of step.
 *
 * LED_1 (PB8, TIM4 CH3) — toggles every LED1_CALLS_PER_TOGGLE invocations of
 *   Process_RxFifo0MsgPendingCallback(). It counts ISR *calls*, not frames, so
 *   it means "the CAN peripheral is delivering", independent of what we then do
 *   with the data. It keeps flashing while paused, which is the whole point:
 *   it separates a dead bus from a dead capture path.
 *
 * LED_2 (PB9, TIM4 CH4) — toggles every LED2_DISCARDS_PER_TOGGLE frames thrown
 *   away *because of a pause*. Deliberately not driven by spam-gate discards,
 *   which are intentional suppression rather than loss. So this light means
 *   "paused, and real data is going in the bin". Staying dark while paused on a
 *   quiet bus is correct — the screen already says Paused, and a main-loop
 *   blink there would add nothing.
 *
 * ONBOARD_LED (PA1, TIM2 CH2) — toggles every LED_SPAM_DISCARDS_PER_TOGGLE
 *   frames thrown away by the spam gate. Only visible when the unit is in a
 *   clear case, as the daughter board covers it. Dark whenever the gate is
 *   inactive, so lit-and-flashing means "suppression is running".
 *
 * Together: LED_1 alone = logging, bus live. LED_1 + LED_2 = paused, bus live,
 * losing frames. LED_1 + PA1 = logging, spam gate suppressing. Neither = quiet
 * bus.
 *
 * 999 lights all of these — confirmed on hardware, not assumed. PA1 gets there
 * differently: TIM2 CH2 is OCPOLARITY_LOW where TIM4's channels are the default
 * HIGH, so the polarity setting cancels out the opposite wiring and the same
 * compare value works for both.
 */
#define LED1_CALLS_PER_TOGGLE     64
#define LED2_DISCARDS_PER_TOGGLE  64

/*
 * Much coarser than the other two on purpose, and the range is bounded rather
 * than open-ended.
 *
 * The gate cannot arm below about 2450 frames/s: SPAM_TRIGGER_COUNT frames
 * inside SPAM_WINDOW_US means 49 intervals in under 20ms, so under 408us each.
 * The measured Yamaha key-off flood sits at 6944 frames/s.
 *
 * At 1024 that whole span lands between 1.2 Hz and 3.4 Hz — always a visible
 * flash. At 64 (what LED_1 and LED_2 use) the top end would be a ~54 Hz blur.
 * No per-bike retuning needed; the arming threshold guarantees the floor.
 */
#define LED_SPAM_DISCARDS_PER_TOGGLE  1024

#define LED_ON_CMP   999
#define LED_OFF_CMP  0

/*
 * No-activity timeout.
 *
 * These LEDs toggle on events, so when the events stop they freeze at whatever
 * half of the cycle they were in. Half the time that leaves one lit with nothing
 * happening — the light then reports a stale toggle state rather than activity.
 *
 * Timed from the last EVENT, not the last toggle. A toggle only happens every
 * N events, so on a slow bus the gap between toggles is legitimately long and
 * timing from it would blink the LED off during normal running.
 *
 * 500ms is comfortably longer than any inter-frame gap on a live bus and short
 * enough to look responsive. Serviced from the main loop, which can be stalled
 * up to ~120ms by an f_sync() — still well inside the window.
 */
#define LED_ACTIVITY_TIMEOUT_MS   500u

static uint32_t led1CallCounter     = 0;
static bool     led1On              = false;
static uint32_t led2DiscardCounter  = 0;
static bool     led2On              = false;
static uint32_t ledSpamCounter      = 0;
static bool     ledSpamOn           = false;

/*
 * Stamped at the top of the RX callback, before any gating — so it measures
 * BUS activity, not capture. Frames discarded because of a pause or the spam
 * gate still count, because the bike is plainly awake either way.
 *
 * Drives both the LED_1 timeout and the idle detection in appmode.
 */
static volatile uint32_t lastRxActivityMs    = 0;
static volatile uint32_t led2LastEventMs    = 0;
static volatile uint32_t ledSpamLastEventMs = 0;

static void Led1_Set(bool on) {
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, on ? LED_ON_CMP : LED_OFF_CMP);
	led1On = on;
}

static void Led2_Set(bool on) {
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, on ? LED_ON_CMP : LED_OFF_CMP);
	led2On = on;
}

// ONBOARD_LED is PA1 -> TIM2 CH2. Spam-gate discard indicator.
static void LedSpam_Set(bool on) {
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, on ? LED_ON_CMP : LED_OFF_CMP);
	ledSpamOn = on;
}

/*
 * Clears any activity LED left lit by a toggle that never got its partner.
 * Must run from the main loop: the events that drive these LEDs come from the
 * RX ISR, and the whole point is that the ISR has stopped firing.
 *
 * Only ever turns LEDs off. Nothing here can light one, so it can't fight the
 * ISR for ownership — worst case it clears a lamp a few hundred microseconds
 * before the ISR sets it again, which is invisible.
 */
void CANLog_ServiceLeds(void) {
	/*
	 * Stamps first, tick second — the same read-order rule as
	 * CANLog_MsSinceLastFrame. Here the cost of getting it wrong would only be
	 * a spurious LED-off flicker, but the correct order is free. All three
	 * stamps are written from interrupt context.
	 */
	const uint32_t last1    = lastRxActivityMs;
	const uint32_t last2    = led2LastEventMs;
	const uint32_t lastSpam = ledSpamLastEventMs;
	const uint32_t now      = HAL_GetTick();

	// Subtract, don't compare against an addition — HAL_GetTick() wraps at
	// 49.7 days and only the subtraction stays correct across it.
	if (led1On && (now - last1) >= LED_ACTIVITY_TIMEOUT_MS) {
		Led1_Set(false);
	}

	if (led2On && (now - last2) >= LED_ACTIVITY_TIMEOUT_MS) {
		Led2_Set(false);
	}

	if (ledSpamOn && (now - lastSpam) >= LED_ACTIVITY_TIMEOUT_MS) {
		LedSpam_Set(false);
	}
}

static volatile bool syncRequested = false;  // main loop checks/clears this

static volatile uint16_t lastWriteResult = 0;
static volatile uint16_t lastWriteCount = 0;
static volatile uint16_t lastSyncError = 0;

static volatile uint32_t highWaterMarkBytes = 0;
static volatile uint32_t waterMarkBytes = 0;

/*
 * Spam gate — the key-off flood.
 *
 * One module on the bike floods the bus when the key is turned off: ID 0x401,
 * DLC 1, payload 0x80, one frame every 144us for roughly 30 seconds. Measured,
 * not estimated. That's 6944 frames/s and 333 kB/s of byte-identical records;
 * left unfiltered it adds megabytes of nothing to each log file.
 *
 * Detection is deliberately dumb: consecutive byte-identical frames. Once
 * SPAM_TRIGGER_COUNT of them land inside SPAM_WINDOW_US the gate arms and they
 * stop being logged, until ANY different frame arrives. A different frame means
 * the bus is genuinely active again, which is precisely when we want everything
 * — so resetting on it is the intended behaviour, not a weakness.
 */
#define SPAM_TRIGGER_COUNT   50
#define SPAM_WINDOW_US       20000ULL

/*
 * Largest gap between two identical frames that can still count as part of the
 * same burst. Derived, not picked: SPAM_TRIGGER_COUNT frames inside
 * SPAM_WINDOW_US means SPAM_TRIGGER_COUNT-1 intervals, so no single gap may
 * exceed this or the burst can't qualify anyway.
 *
 * Without it, a single isolated 0x401 followed by a quiet gap (around 100ms is
 * typical) and then the flood at its usual 144us would anchor spamRunStartUs
 * to the lone straggler. By frame 50 the elapsed time would be far beyond the
 * 20ms window and the gate would refuse to arm. Worse, it could never recover:
 * the anchor is only reset by a DIFFERENT frame, and the flood is hundreds of
 * thousands of byte-identical frames with nothing different in between. One
 * badly placed gap would disable the gate for the whole 30-second flood, with
 * the ring saturated and real overruns.
 *
 * Re-anchoring on an over-long gap makes the window measure the burst rather
 * than time-since-some-earlier-straggler.
 */
#define SPAM_MAX_GAP_US      (SPAM_WINDOW_US / (SPAM_TRIGGER_COUNT - 1))

/*
 * Synthetic marker frame, emitted once when the gate arms. 0x7FF is the
 * lowest-priority valid 11-bit ID, so nothing downstream has to cope with an
 * out-of-spec address.
 *
 * There is deliberately no matching "gate cleared" marker. The gate only ever
 * clears because a non-identical frame arrived, and that frame is logged
 * immediately — its appearance after a run of identical ones IS the clear
 * signal. A second synthetic frame would carry no information the stream
 * doesn't already hold.
 */
#define SPAM_MARKER_ID       0x7FF

/*
 * Before the gate starts discarding, frames keep being logged until the insert
 * head wraps back to 0.
 *
 * Without this the ring can freeze below the BUFFER_SIZE flush threshold, so
 * the onset frames and the start marker never reach the card. On a bus that
 * then goes quiet for good, that data is simply lost.
 *
 * Position 0 is used rather than a separate alignment constant because
 * TOTAL_POOL_SIZE is already asserted to be a whole multiple of both
 * RECORD_SIZE and BUFFER_SIZE. The wrap point is therefore guaranteed to be
 * both record-aligned and chunk-aligned by the same asserts that keep the rest
 * of the buffer honest — no second constant that could drift out of step.
 *
 * Everything pending flushes and the file ends on a whole record rather than a
 * truncated one. Worst case costs TOTAL_RECORDS-1 extra records, about 73ms of
 * flood at the measured 144us spacing.
 */
static volatile bool spamGateActive   = false;
static volatile bool spamGateArming   = false;
static uint32_t      spamArmingPushes = 0;

static uint32_t      spamLastId     = 0xFFFFFFFFu;  // no real ID can match
static uint8_t       spamLastDlc    = 0xFF;
static uint8_t       spamLastData[8];
static uint32_t      spamRunCount   = 0;
static uint64_t      spamRunStartUs = 0;
static uint64_t      spamLastFrameUs = 0;   // for the inter-frame gap test

static void CANLog_EmitSpamMarker(uint32_t offendingId);
static void CANLog_ResetSpamGate(void);

static inline uint64_t CANLog_GetUs(void);

// The flat aligned memory pool
__attribute__((aligned(4)))  CanLogRecord_t stress_pool[TOTAL_RECORDS];
uint8_t *raw_pool = (uint8_t*) stress_pool;

// Tracking pointers (Byte Offsets)
volatile uint32_t buf_insert_head_pos = 0; // Where the ISR writes next
volatile uint32_t buf_read_head_pos = 0; // The start of the oldest unwritten data

void log_ring_buffer_push(CanLogRecord_t *new_record) {

	// 1. Calculate future head position after writing this record

	uint32_t next_insert_head_pos = buf_insert_head_pos + RECORD_SIZE;

	if (next_insert_head_pos >= TOTAL_POOL_SIZE) {
		// when we're done with this insert we'll be repositioning at the start
		next_insert_head_pos = 0; // Wrap around at 12,288 bytes
	}

	// 2. Overrun Protection: Check if this record would encroach on unwritten tail bytes
	// Since records wrap, we check if the new record crosses the tail boundary
	uint32_t used_bytes = 0;
	if (buf_insert_head_pos >= buf_read_head_pos) {
		// insert head is after read head
		used_bytes = buf_insert_head_pos - buf_read_head_pos;
	} else {
		// insert head has wrapped around and is before read head
		used_bytes = (TOTAL_POOL_SIZE - buf_read_head_pos)
				+ buf_insert_head_pos;
	}

	if ((used_bytes + RECORD_SIZE) > (TOTAL_POOL_SIZE - BUFFER_SIZE)) {
		overrunCount++;
		return;
	}

	// 3. Safe to write: Copy record data into the flat byte pool
	memcpy(&raw_pool[buf_insert_head_pos], new_record, RECORD_SIZE);

	// 4. Update insert head position pointer
	buf_insert_head_pos = next_insert_head_pos;

	// we rolled around the end of the main buffer to the start.
	if (next_insert_head_pos == 0) {
		insertRolloverCounter++;

		// The data-rate LED is deliberately NOT toggled from here. Pool
		// rollover is 1024 records, which on a normal bus is a toggle every
		// couple of seconds and reads as "dead". It hangs off ISR call count at
		// the top of Process_RxFifo0MsgPendingCallback() instead.

		if (insertRolloverCounter >= SYNC_EVERY_N_SWAPS) {
			// Request a sync; the main loop picks this up via
			// CANLog_SyncRequested().

			insertRolloverCounter = 0;

			syncRequested = true;
		}
	}
}

/*
 * Advance the spam gate's arming window. MUST be called after every push into
 * the ring, from wherever that push happened.
 *
 * The RX ISR is not the only thing that moves the insert head —
 * CANLog_EmitRecord() pushes from the TIM6 tick and from thread context.
 *
 * Arming waits for buf_insert_head_pos to come back round to 0, so everything
 * already in the ring reaches the card before suppression starts. A push from
 * anywhere else can BE the one that lands on 0, and an ISR-only check would
 * then never see it — by its next push the head is 48. Arming would fall
 * through to the spamArmingPushes safety valve up to 512 records late.
 *
 * Not fatal, because that valve exists, but an invariant about the ring that
 * quietly stops holding because a second writer appeared is exactly how ring
 * bugs happen. One implementation, called from every writer, so it cannot
 * drift.
 */
static void CANLog_ServiceSpamArming(void) {

	if (!spamGateArming) {
		return;
	}

	// Counts CALLS, not successful pushes — deliberately. If the ring is
	// overrunning the head stops advancing, so the wrap would never arrive and
	// the gate would never arm. The count is the safety valve for that.
	spamArmingPushes++;

	if (buf_insert_head_pos == 0 || spamArmingPushes >= TOTAL_RECORDS) {
		spamGateArming = false;
		spamGateActive = true;
	}
}

uint8_t CANLog_Init(bool activeMode) {

	// main.c lights the LEDs as a lamp test before this runs. Park the ones we
	// own in a known-off state, otherwise the first toggle writes the value
	// they already hold and the first flash is invisible.
	Led1_Set(false);
	Led2_Set(false);
	LedSpam_Set(false);
	led1CallCounter    = 0;
	led2DiscardCounter = 0;
	ledSpamCounter     = 0;

	uint32_t nowMs      = HAL_GetTick();
	lastRxActivityMs     = nowMs;
	led2LastEventMs     = nowMs;
	ledSpamLastEventMs  = nowMs;

	/*
	 * Apply the silent/active choice to the PERIPHERAL, not just to a flag.
	 * The .ioc sets CAN1.Mode to CAN_MODE_SILENT; storing a bool alone would
	 * leave the peripheral silent regardless of the switch.
	 *
	 * Silent vs active is the SILM bit in CAN_BTR, and that register is only
	 * writable while the peripheral is in initialisation mode. So it needs a
	 * re-init, not an assignment. Safe here because MX_CAN1_Init() has run but
	 * HAL_CAN_Start() has not, so the handle is READY rather than LISTENING,
	 * and HAL_CAN_Init() skips MspInit when the state isn't RESET — the GPIO
	 * and clock setup already done is left alone.
	 *
	 * Filters are configured immediately below, after this, so re-initialising
	 * here can't strand them.
	 */
	canActiveMode  = activeMode;
	hcan1.Init.Mode = activeMode ? CAN_MODE_NORMAL : CAN_MODE_SILENT;

	/*
	 * Two transmit settings that CubeMX left at values chosen for a
	 * receive-only logger. Set here rather than in the .ioc so they sit
	 * alongside the mode they belong with, and survive a regeneration.
	 *
	 * AutoRetransmission — DISABLE sets NART, which per RM0090 transmits once
	 * regardless of the outcome, INCLUDING arbitration lost. 0x7E0 is
	 * numerically higher than every broadcast ID on this bus (0x205-0x590), so
	 * it loses arbitration to all of them, and every node with something
	 * pending starts the instant the bus goes idle. Loss rate is inference
	 * rather than measurement — order 10-25% at ~1,071 f/s — but on a poll that
	 * is 10-25% of the samples gone. The hardware retry is free; the
	 * application-level abort at the FF gate is what keeps it bounded.
	 *
	 * TransmitFifoPriority — DISABLE services mailboxes in CAN-ID priority
	 * order, ties broken by mailbox number. Our request and our flow control
	 * are both 0x7E0, an identical ID, so an FC could jump ahead of a queued
	 * request. ENABLE makes it chronological.
	 *
	 * Note the bike's own ECUs almost certainly run NART, and correctly so: for
	 * a periodic broadcaster a frame that lost arbitration is stale and you
	 * want the fresh one instead. We are the opposite — a request that never
	 * arrives is a lost sample, and one that arrives 400 us late is worth just
	 * as much, because the desktop timestamps everything.
	 */
	hcan1.Init.AutoRetransmission   = ENABLE;
	hcan1.Init.TransmitFifoPriority = ENABLE;

	if (HAL_CAN_Init(&hcan1) != HAL_OK) {
		return HAL_ERROR;
	}

	// A logger wants every frame, so the filter is wide open: mask = 0
	// means "don't care about any ID bits", i.e. accept everything.
	CAN_FilterTypeDef filter = { 0 };
	filter.FilterBank = 0;
	filter.FilterMode = CAN_FILTERMODE_IDMASK;
	filter.FilterScale = CAN_FILTERSCALE_32BIT;
	filter.FilterIdHigh = 0x0000;
	filter.FilterIdLow = 0x0000;
	filter.FilterMaskIdHigh = 0x0000;
	filter.FilterMaskIdLow = 0x0000;
	filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
	filter.FilterActivation = ENABLE;
	filter.SlaveStartFilterBank = 14;

	HAL_CAN_ConfigFilter(&hcan1, &filter);

	/*
	 * Error notifications, and the SCE interrupt that delivers them.
	 *
	 * Every CAN frame must be acknowledged by another node — two nodes is the
	 * hard minimum, and a lone node can never successfully transmit anything.
	 * On a bus with nothing listening the ACK slot comes back recessive and the
	 * transmitter adds 8 to TEC on each attempt. That does NOT lead to bus-off.
	 *
	 * TEC climbs to 128 after 16 frames and the node goes error-passive. From
	 * there the CAN spec has an explicit exception: an error-passive
	 * TRANSMITTER that detects an acknowledgement error, and sees no dominant
	 * bit while sending its passive error flag, does NOT increment TEC. So it
	 * parks at error-passive and keeps transmitting indefinitely.
	 *
	 * Confirmed by observation, not just by reading: the bike's key-off 0x401
	 * flood has been watched running for a full MINUTE into a bus with nothing
	 * else on it and the logger genuinely silent. That is only possible because
	 * error-passive is a stable state.
	 *
	 * So the failure mode here is error-passive, which still receives. It does
	 * not cost logged frames. Wired up anyway, because a node quietly stuck in
	 * error-passive is worth knowing about and backing off from — but it is not
	 * an emergency.
	 */
	/* Return checked: a silently ignored HAL failure here would leave the
	   capture path dead with no symptom (see the TIM5 start in main.c). */
	if (HAL_CAN_ActivateNotification(&hcan1,
	        CAN_IT_RX_FIFO0_MSG_PENDING
	      | CAN_IT_ERROR
	      | CAN_IT_LAST_ERROR_CODE
	      | CAN_IT_BUSOFF) != HAL_OK) {
		Error_Handler();
	}

	/*
	 * NVIC, done here rather than in CubeMX because all three of these have to
	 * move together and the reason only makes sense in one place.
	 *
	 * CAN1_RX0 (flow control), TIM6 (the scheduled request) and CAN1_SCE (the
	 * error reaction) all touch the transmit mailboxes.
	 * HAL_CAN_AddTxMessage() reads TSR to pick a free mailbox and then writes
	 * it — a preemption between those two steps lets two contexts select the
	 * same mailbox. Equal preemption priority means they serialise instead,
	 * which costs nothing and needs no critical section.
	 *
	 * CAN1_RX0 is already at 1 from CubeMX. TIM6 comes up at 5 and CAN1_SCE
	 * is not configured at all, so both are set here.
	 *
	 * Consequence worth watching: TIM6 sits above SDIO (3) and its DMA (2).
	 * The tick is a state machine plus at most one AddTxMessage, a few
	 * microseconds at 4 kHz, so the added jitter should be immaterial — but
	 * that is NOT measured. If SD throughput drops, look here first.
	 */
	HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 1, 0);
	HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
	HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);

	/*
	 * main.c starts TIM5 with its update interrupt, exactly once. It must NOT
	 * be started again here — HAL refuses a second start on a non-READY
	 * handle (see the start in main.c). Assert instead: counter running AND
	 * update interrupt enabled, or the timestamps step back 2^32 us at 107.4
	 * minutes (6442.45 s) and every 71.6 min after.
	 */
	if (((htim5.Instance->CR1  & TIM_CR1_CEN) == 0u)
	 || ((htim5.Instance->DIER & TIM_DIER_UIE) == 0u)) {
		Error_Handler();
	}

	/*
	 * TIM6 drives the poll state machine. Prescaler 20 / period 999 off the
	 * 84 MHz APB1 timer clock gives 4 kHz, so the tick lands every 250 us.
	 *
	 * That rate is not load-bearing. It is a cadence source, not a metronome —
	 * the poll rate comes from transaction completion, and every deadline in
	 * canpoll.c is compared against CANLog_TimestampUs() rather than counted in
	 * ticks. Changing the timer only changes the resolution the deadlines are
	 * noticed at.
	 *
	 * Started here rather than in main.c to keep it with the subsystem that
	 * depends on it.
	 */
	/*
	 * Before TIM6 and before HAL_CAN_Start(), deliberately. Both of those can
	 * deliver an interrupt into canpoll.c the instant they run, and the tick
	 * would otherwise fire against uninitialised state while a frame arriving
	 * between Start() and Init() would have its presence stamp immediately
	 * wiped.
	 */
	CANPoll_Init(activeMode);

	/* Return checked. This is the only start of TIM6 on this path (kline.c
	   starts it on the other, never both) — the check is what catches a
	   second start if someone adds one. */
	if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
		Error_Handler();
	}

	/*
	 * CAN start is the exception: NOT a halt.
	 *
	 * HAL_CAN_Start() clears INRQ, then waits 10 ms for the peripheral to
	 * leave init — which needs 11 recessive bits on RX. A bus held dominant
	 * for those 10 ms (a fault, or wiring) makes HAL give up and set the
	 * handle to ERROR, even though INRQ is already cleared and the hardware
	 * WILL join the bus the moment it sees 11 recessive bits. With the handle
	 * in ERROR, HAL_CAN_GetRxMessage() refuses every frame — so ignoring the
	 * return would mean a logger that runs and logs nothing. Halting would
	 * lose the whole ride instead.
	 *
	 * Self-recovering: on the timeout, put the handle where it would have
	 * been and let the hardware finish joining on its own. Any OTHER failure
	 * (handle not READY) is a code bug and halts.
	 */
	if (HAL_CAN_Start(&hcan1) != HAL_OK) {
		if ((hcan1.ErrorCode & HAL_CAN_ERROR_TIMEOUT) != 0u) {
			hcan1.ErrorCode &= ~HAL_CAN_ERROR_TIMEOUT;
			hcan1.State      = HAL_CAN_STATE_LISTENING;
		} else {
			Error_Handler();
		}
	}

	return HAL_OK;
}

// HAL calls this automatically (it's a weak override) whenever a real
// CAN frame lands in RX FIFO0. This is the actual capture path.
void Process_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {

	CAN_RxHeaderTypeDef header;
	uint8_t data[8];

	// Bus-alive indicator. Counted per call rather than per frame, and before
	// anything can discard, so it reports the peripheral delivering and nothing
	// else. If this is flashing but nothing reaches the card, the fault is
	// downstream of here.
	lastRxActivityMs = HAL_GetTick();

	if (++led1CallCounter >= LED1_CALLS_PER_TOGGLE) {
		led1CallCounter = 0;
		Led1_Set(!led1On);
	}

	while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0) {

		// Pull message from the FIFO (bxCAN RX FIFOs are 3 messages deep).
		if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK) {
			break; // shouldn't happen if fill level > 0, but don't spin forever if it does
		}

		// 1. Capture absolute continuous microseconds instantly
		uint64_t current_us = CANLog_GetUs();

		uint32_t frameId = (header.IDE == CAN_ID_EXT) ? header.ExtId : header.StdId;

		/*
		 * The active poll sees every frame, ahead of both the pause check and
		 * the spam gate. It sits above the pause discard deliberately.
		 *
		 * Pause is about CAPTURE, not about the bus. Two things still have to
		 * work while paused: a transaction already in flight needs its flow
		 * control or the ECU is left hanging mid-transfer, and presence
		 * tracking has to keep reflecting the bike rather than our logging
		 * state. canpoll.c decides for itself not to START new requests while
		 * paused, which is the part that actually belongs to pause.
		 *
		 * Costs a timestamp read on discarded frames. A couple of hundred
		 * nanoseconds at 168 MHz.
		 */
		//
		// Returns any frame we transmitted in response — a flow control, in
		// practice. It is NOT logged in there: this call sits above the record
		// push below, so logging it at source would put our reply one row ahead
		// of the frame that caused it. Pushed after that record instead, at the
		// bottom of this loop.
		const bool frameExt = (header.IDE == CAN_ID_EXT);

		const CANPollTxEcho_t *txEcho =
			CANPoll_OnRxFrame(frameId, frameExt, (uint8_t)header.DLC,
			                  data, current_us);

		/*
		 * The scan gets the frame too. Only one of the two can be transmitting
		 * at any moment — a scan is reached from the menu and the menu pauses,
		 * while the poll refuses to issue requests while paused — but the code
		 * does not rely on that. Whichever one answers, its reply is logged the
		 * same way.
		 */
		if (txEcho == NULL) {
			txEcho = CANDiag_OnRxFrame(frameId, frameExt, (uint8_t)header.DLC,
			                           data, current_us);
		}

		/*
		 * A RUNNING SCAN OVERRIDES THE PAUSE.
		 *
		 * The menu pauses capture on entry, and a scan is reached from the menu
		 * — so without this the scan's own responses hit the discard below and
		 * the entire result is thrown away. Our requests would still be logged,
		 * because they go through CANLog_EmitRecord() directly, so the file
		 * would show a perfect stream of questions and no answers at all: a
		 * working scan indistinguishable from an ECU that never replied.
		 *
		 * Pause means "I have enough". A scan is the user asking for more, so
		 * the two cannot both be in force. Everything on the bus is captured for
		 * the duration, not just the diagnostic pair — three seconds of
		 * surrounding broadcast traffic is context, and filtering it here would
		 * mean this ISR knowing which IDs the scan cares about.
		 */
		if (loggingPaused && !CANDiag_IsRunning()) {
			// Paused-loss indicator. Only here — the spam gate's discard below
			// must not drive this, since that suppression is deliberate.
			led2LastEventMs = HAL_GetTick();

			if (++led2DiscardCounter >= LED2_DISCARDS_PER_TOGGLE) {
				led2DiscardCounter = 0;
				Led2_Set(!led2On);
			}
			continue;// discard this one, check the FIFO again
		}

		// --- spam gate -------------------------------------------------
		// All 8 bytes are compared, not just the DLC-many. Observed padding on
		// this bike is deterministic — 0x00 behind these frames, 0x55 behind
		// others — so comparing the full payload is strictly the tighter test
		// and won't merge frames that differ past the declared length.
		//
		// The failure mode to watch for on a DIFFERENT bike: if trailing bytes
		// ever come back varying rather than constant, byte-identical frames
		// stop matching and the gate silently never arms. The only symptom is
		// the log files growing again. Drop back to comparing header.DLC bytes
		// if that turns up.
		bool identical = (frameId == spamLastId)
		              && (header.DLC == spamLastDlc)
		              && (memcmp(data, spamLastData, 8) == 0);

		if (!identical) {
			// Bus is doing something again — drop the gate and start a new run.
			// No marker: this frame gets logged a few lines below, and its
			// appearance is what tells the converter the gate cleared.
			CANLog_ResetSpamGate();

			spamLastId  = frameId;
			spamLastDlc = header.DLC;
			memcpy(spamLastData, data, 8);

			spamRunCount    = 1;
			spamRunStartUs  = current_us;
			spamLastFrameUs = current_us;
		}
		else {
			// A gap too long to belong to a burst restarts the count from here,
			// rather than letting one stale anchor poison the window forever.
			if ((current_us - spamLastFrameUs) > SPAM_MAX_GAP_US) {
				spamRunCount   = 1;
				spamRunStartUs = current_us;
			}
			else if (spamRunCount < UINT32_MAX) {
				spamRunCount++;
			}

			spamLastFrameUs = current_us;

			if (!spamGateActive && !spamGateArming
					&& spamRunCount >= SPAM_TRIGGER_COUNT
					&& (current_us - spamRunStartUs) < SPAM_WINDOW_US) {

				// Arm, but keep logging until the ring is aligned so that
				// everything already pending actually reaches the card.
				CANLog_EmitSpamMarker(frameId);
				spamGateArming   = true;
				spamArmingPushes = 0;
			}

			if (spamGateActive) {
				// Suppression indicator on PA1. Separate counter and a much
				// coarser divisor than LED_2, because the flood arrives far
				// faster than ordinary traffic.
				ledSpamLastEventMs = HAL_GetTick();

				if (++ledSpamCounter >= LED_SPAM_DISCARDS_PER_TOGGLE) {
					ledSpamCounter = 0;
					LedSpam_Set(!ledSpamOn);
				}
				continue;   // discard, check the FIFO again
			}
		}
		// ---------------------------------------------------------------

		/*
		 * FRAME FILTER (filter.c), active mode only. AFTER the spam gate, so
		 * the gate always sees the unfiltered stream and its behaviour does not
		 * depend on the filter. Returns false for a frame it dropped or
		 * latched for later emission.
		 *
		 * A frame that produced a reply of ours is never filtered: the reply's
		 * record rides on this frame below, and filtering would lose it. The
		 * loader already refuses diagnostic IDs; this is the second guard.
		 */
		if (txEcho == NULL
		 && !Filter_OnRxFrame(frameId, frameExt, (uint8_t)header.DLC, data, current_us)) {
			continue;
		}

		// Statically allocated in global RAM (not on the stack)
		static CanLogRecord_t static_rec;
		CanLogRecord_t *rec = &static_rec;

		// Clear the whole record first
		memset(rec, 0, sizeof(CanLogRecord_t));

		rec->timestamp_us = current_us;
		rec->id = frameId;
		rec->ext = (header.IDE == CAN_ID_EXT) ? 1 : 0;

		rec->dlc = header.DLC;
		memcpy(rec->data, data, 8);

		rec->write_error = lastWriteResult;
		rec->written = lastWriteCount;

		rec->div1 = 0xFF;
		rec->overruns = overrunCount;
		rec->div2 = 0xFF;

		rec->sync_error = lastSyncError;
		rec->div3 = 0xFF;

		rec->water_mark              = waterMarkBytes;
		rec->high_water_mark         = highWaterMarkBytes;

		log_ring_buffer_push(rec);

		// After the push, since that's what moves the insert head. Shared with
		// CANLog_EmitRecord(), which is the other writer.
		CANLog_ServiceSpamArming();

		// Our reply, now that the frame that provoked it is safely in the ring.
		//
		// Deliberately below every `continue` above, not above them. A frame
		// dropped by the pause or by the spam gate takes our reply with it —
		// pause suppresses traffic in both directions, and logging a lone flow
		// control with no First Frame around it would be worse than silence.
		// The reply was still SENT either way; only the record is dropped.
		if (txEcho != NULL) {
			CANLog_EmitRecord(txEcho->id, txEcho->ext, txEcho->dlc, txEcho->data);
		}
	}

}

// Builds a synthetic marker record and pushes it into the same ring as real
// traffic. Called only from the RX ISR, so no guarding is needed around the
// push — it shares the caller's context.
static void CANLog_EmitSpamMarker(uint32_t offendingId) {

	static CanLogRecord_t marker_rec;
	CanLogRecord_t *rec = &marker_rec;

	memset(rec, 0, sizeof(CanLogRecord_t));

	rec->timestamp_us = CANLog_GetUs();
	rec->id  = SPAM_MARKER_ID;
	rec->ext = 0;   /* 0x7FF is a standard ID, and always will be */
	rec->dlc = 4;

	// Offending ID big-endian so it reads left-to-right in a raw hex dump.
	// 4 bytes rather than 2 that 0x401 would need, so a 29-bit extended ID
	// still fits if we ever meet a bus where the offender is one.
	rec->data[0] = (uint8_t)(offendingId >> 24);
	rec->data[1] = (uint8_t)(offendingId >> 16);
	rec->data[2] = (uint8_t)(offendingId >> 8);
	rec->data[3] = (uint8_t)(offendingId);

	rec->write_error = lastWriteResult;
	rec->written     = lastWriteCount;

	rec->div1 = 0xFF;
	rec->overruns = overrunCount;
	rec->div2 = 0xFF;

	rec->sync_error = lastSyncError;
	rec->div3 = 0xFF;

	rec->water_mark      = waterMarkBytes;
	rec->high_water_mark = highWaterMarkBytes;

	log_ring_buffer_push(rec);

	// Currently a no-op: the caller sets spamGateArming immediately AFTER this
	// returns, so the window isn't open yet. Called anyway so that "every
	// writer to the ring services the arming window" holds without exception —
	// a rule with an exception in it is one that someone reorders later.
	CANLog_ServiceSpamArming();
}

uint64_t CANLog_TimestampUs(void) {
	return CANLog_GetUs();
}

void CANLog_EmitRecord(uint32_t id, bool ext, uint8_t dlc, const uint8_t *data) {
	CANLog_EmitRecordAt(0u, id, ext, dlc, data, NULL);
}

void CANLog_EmitRecordAt(uint64_t timestampUs, uint32_t id, bool ext,
                         uint8_t dlc, const uint8_t *data,
                         const uint8_t *reserved12) {

	static CanLogRecord_t emit_rec;
	CanLogRecord_t *rec = &emit_rec;

	/*
	 * The whole function is the critical section, not just the push.
	 *
	 * emit_rec is shared, and this is the one record builder that can be called
	 * from thread context — the per-file header, from EnsureLogFile() in the
	 * main loop. An RX or TIM6 interrupt preempting a half-filled emit_rec
	 * would overwrite it, and the thread would then push the interrupt's frame
	 * a second time under the header's identity.
	 *
	 * PRIMASK save/restore rather than a bare enable, so it nests harmlessly
	 * when the caller is already an ISR. Cost is a memset and two memcpys over
	 * 48 bytes — well under a microsecond at 168 MHz, against the ~230 us a
	 * frame occupies on the wire at 500 kbit/s. Free.
	 */
	uint32_t primask = __get_PRIMASK();
	__disable_irq();

	memset(rec, 0, sizeof(CanLogRecord_t));

	rec->timestamp_us = (timestampUs != 0u) ? timestampUs : CANLog_GetUs();
	rec->id  = id;
	rec->ext = ext ? 1u : 0u;
	rec->dlc = (dlc > 8u) ? 8u : dlc;

	if (data != NULL) {
		memcpy(rec->data, data, 8);
	}

	if (reserved12 != NULL) {
		memcpy(rec->reserved, reserved12, sizeof(rec->reserved));
	}

	rec->write_error = lastWriteResult;
	rec->written     = lastWriteCount;

	rec->div1 = 0xFF;
	rec->overruns = overrunCount;
	rec->div2 = 0xFF;

	rec->sync_error = lastSyncError;
	rec->div3 = 0xFF;

	rec->water_mark      = waterMarkBytes;
	rec->high_water_mark = highWaterMarkBytes;

	log_ring_buffer_push(rec);

	// Same obligation as the RX ISR. This is a second writer to the ring, so it
	// owes the arming window the same service — otherwise a synthetic record
	// can be the push that wraps the head to 0 and the ISR never sees it.
	CANLog_ServiceSpamArming();

	__set_PRIMASK(primask);
}

static void CANLog_ResetSpamGate(void) {
	spamGateActive   = false;
	spamGateArming   = false;
	spamArmingPushes = 0;
	spamRunCount     = 0;
	spamLastId       = 0xFFFFFFFFu;
	spamLastDlc      = 0xFF;

	// Gate is down, so the suppression light goes out. Guarded because this
	// runs on every non-identical frame — no point writing the register a
	// couple of thousand times a second to set a value it already holds.
	ledSpamCounter = 0;
	if (ledSpamOn) LedSpam_Set(false);
}

bool CANLog_IsActiveMode(void) {
	return canActiveMode;
}

bool CANLog_IsSpamGateActive(void) {
	return spamGateActive;
}

uint32_t CANLog_MsSinceLastFrame(void) {
	/*
	 * READ THE ISR-WRITTEN STAMP FIRST, THEN THE TICK. The order matters.
	 *
	 * Reading the tick first (`HAL_GetTick() - lastRxActivityMs`) is wrong. If
	 * SysTick advances and a CAN frame lands between the two reads, the stamp
	 * comes out ONE MILLISECOND AHEAD of the tick just read, and the unsigned
	 * subtraction gives 0xFFFFFFFF — 49 days of "bus quiet". That is past
	 * LOG_IDLE_MS, so ServiceIdle() would close the log and open a new one on
	 * the very next pass, splitting a single transfer across files.
	 *
	 * The window is a few instructions wide, so it takes thousands of
	 * interrupts a second to hit — a bulk diagnostic transfer, not normal
	 * logging. No data would be lost (the idle close flushes and the reopen
	 * keeps the ring), but the files would be split for no reason.
	 *
	 * With the stamp read first, the ISR can only ever have stored a tick that
	 * is <= the one read afterwards, so the difference is never negative — and
	 * plain subtraction stays correct across the 49.7-day HAL_GetTick() wrap,
	 * which a `now >= last` guard would have broken. Order is guaranteed: both
	 * are volatile accesses in separate statements.
	 */
	const uint32_t last = lastRxActivityMs;
	const uint32_t now  = HAL_GetTick();
	return now - last;
}

void CANLog_RequestPause(void) {
	// Stop accepting immediately. Process_RxFifo0MsgPendingCallback() keeps
	// draining the FIFO so the peripheral stays healthy, it just discards.
	//
	// No sync is forced and nothing is marked pending. Pausing means "I have
	// enough" — whatever is stranded below the flush threshold is expendable,
	// and losing it to a power-off during the pause is accepted.
	/*
	 * Marked in the log BEFORE the flag goes up, so the record is the last
	 * thing in the stream before capture stops rather than the first thing
	 * after it. Ordering is free here and it reads correctly at a desk.
	 *
	 * Without it, a deliberate pause leaves a hole in the log that looks
	 * identical to a bus going quiet, a card stall or a firmware fault, and
	 * telling them apart takes the overrun count, the water mark and the phase
	 * of the counter snapshots. One record replaces all of that.
	 */
	CANPoll_EmitEvent(CANPOLL_EV_PAUSED, NULL, 0);

	loggingPaused = true;

	// Detection state goes stale across a pause — spamRunStartUs would be old
	// and spamLastId would refer to a frame from before the gap.
	CANLog_ResetSpamGate();

	// Known state for the paused-loss light. The ISR takes it from here and
	// only flashes it if frames are actually being discarded.
	led2DiscardCounter = 0;
	Led2_Set(false);
}

void CANLog_Resume(void) {
	CANLog_ResetSpamGate();
	loggingPaused = false;

	/* After the flag drops, mirroring the pause above — so the pair brackets
	   the gap rather than sitting inside it. Only reached on an actual resume;
	   TryResume() refuses on a card lockout without calling this. */
	CANPoll_EmitEvent(CANPOLL_EV_RESUMED, NULL, 0);

	// Nothing is discarding any more, so the light would otherwise freeze
	// wherever the last toggle left it.
	led2DiscardCounter = 0;
	Led2_Set(false);
}

bool CANLog_IsPaused(void) {
	return loggingPaused;
}

void CANLog_DiscardPending(void) {
	// Guarded. Although this is only called while paused, the insert head is
	// NOT stationary then: CANPoll_Tick() still emits presence-lost records
	// while paused, and CANPoll_OnCanError() can fire at any moment, so the
	// insert head CAN move between the two assignments below. Pause stops
	// capture; it does not stop the logger describing what the bus is doing.
	//
	// Working through the interleavings, the unguarded outcome is actually
	// benign — buf_read_head_pos is set to 0 unconditionally so it stays
	// 4096-aligned, and the insert head lands on either 0 or 48, both valid.
	// Worst case is a synthetic record rejected by an overrun check that
	// briefly saw an inconsistent head pair.
	//
	// Guarded anyway, so correctness does not rest on that analysis staying
	// true as callers change. Two stores inside a PRIMASK section costs
	// nothing measurable.
	uint32_t primask = __get_PRIMASK();
	__disable_irq();

	// BOTH heads go to zero. Do NOT set read = insert.
	//
	// buf_read_head_pos must stay a whole multiple of BUFFER_SIZE, because the
	// SD writer only ever emits whole chunks:
	//
	//     chunk -= (chunk % BUFFER_SIZE);
	//     if (chunk == 0) break;
	//
	// buf_insert_head_pos is a multiple of RECORD_SIZE (48), and 48 only lines
	// up with 4096 every 12288 bytes — so copying it across misaligns the read
	// head virtually every time.
	//
	// Once misaligned, the contiguous run to the end of the pool is no longer a
	// whole number of chunks. The SD writer flushes what it can, then hits a
	// tail remainder under BUFFER_SIZE, computes chunk == 0, and breaks — on
	// every call, permanently. The ring then fills, every push is rejected as
	// an overrun, and logging stops dead with no error surfaced anywhere: the
	// symptom is a short log of a few whole chunks followed by empty files.
	//
	// Zeroing both heads restores an empty, aligned ring, which is what a
	// rotation means anyway.
	buf_insert_head_pos = 0;
	buf_read_head_pos   = 0;

	__set_PRIMASK(primask);
}

void CANLog_InsertMarker(void) {
	// Stub. Intended to push a synthetic record with a reserved id so the
	// converter can mark the point the user pressed S3. Structure first —
	// wiring the record contents comes later.
}



void CANLog_SetSDWriteResult(uint16_t error, uint16_t count) {
	lastWriteResult = error;
	lastWriteCount = count;
}
void CANLog_SetSyncError(uint16_t error) {
	lastSyncError = error;
}

bool CANLog_SyncRequested(void) {
	if (syncRequested) {
		syncRequested = false;
		return true;
	}
	return false;
}


// Construct a monotonic 64-bit microsecond timestamp from the 32-bit TIM5
// counter plus a software wrap count. Subtle; change with care.
static inline uint64_t CANLog_GetUs(void) {
	uint32_t overflows, ticks, verify_overflows;
	bool     wrapPending;

	// Double-sample ensures we don't catch a rollover intermediate state
	do {
		overflows = tim5_overflow_count;
		ticks = __HAL_TIM_GET_COUNTER(&htim5);
		wrapPending = (__HAL_TIM_GET_FLAG(&htim5, TIM_FLAG_UPDATE) != RESET);

		verify_overflows = tim5_overflow_count;
	} while (overflows != verify_overflows);

	/*
	 * THE WRAP THE DOUBLE-SAMPLE CANNOT SEE.
	 *
	 * The double-sample only works if TIM5's overflow ISR can run between the
	 * two reads. It cannot when this is called from an ISR at the same or
	 * higher priority than TIM5 (5) — and it is: the CAN RX ISR (priority 1)
	 * stamps every frame, and the TIM6 tick (raised to priority 1 in
	 * CANLog_Init) stamps every deadline. If the counter wraps while one of those is running, the
	 * overflow ISR sits pending, both samples agree on the OLD count, and the
	 * counter has already gone back to ~0 — a timestamp 2^32 us (71.6 minutes)
	 * in the past.
	 *
	 * The hardware tells us: the update flag is set the instant the counter
	 * wraps and stays set until the TIM5 ISR clears it. Flag set with the
	 * counter low means "wrapped, not yet counted", so count it here.
	 *
	 * The `ticks < 0x80000000` half matters. If the flag went up just AFTER the
	 * counter was read, ticks is still near the top and the old count is
	 * correct — adding one there would jump 71.6 minutes into the future.
	 *
	 * Rare — it needs a wrap landing inside a priority-1 ISR — but one
	 * backwards record can wreck a desktop time axis, and in the poll it turns
	 * `now - sentUs` into a huge number.
	 *
	 * This branch only covers wraps that are pending at the moment of reading;
	 * it can only do so while ticks < 2^31. Normal wraps are counted by the
	 * TIM5 interrupt, which must therefore be running (see the start in main.c
	 * and CANLog_ServiceClock).
	 *
	 * HAL's own TIM handler clears the flag and then calls back to count,
	 * leaving a window where a preempting reader sees (flag clear, old count).
	 * CANLog_Tim5ServiceWrap() closes that window without raising TIM5 above
	 * CAN RX: it clears UIF and counts in one PRIMASK section, so a reader sees
	 * either (flag set, old count) or (flag clear, new count) — both of which
	 * this function gets right. Costs CAN RX ~50 ns once per 71.6 min.
	 */
	if (wrapPending && ticks < 0x80000000u) {
		overflows++;
	}

	return ((uint64_t) overflows << 32) | ticks;
}

// Return the ring buffer overrun count.
uint32_t CANLog_GetOverrunCount(void) {
	return overrunCount;
}

/*
 * HAL's PeriodElapsed callback route. Normally UNREACHED:
 * CANLog_Tim5ServiceWrap() runs first in TIM5_IRQHandler and clears UIF, so
 * HAL finds nothing. Kept counting rather than emptied because if it IS
 * reached, HAL has already cleared a UIF nobody counted — and counting it
 * is the only right answer. Each UIF is cleared exactly once, by one path or
 * the other, so the two cannot double-count.
 */
void Update_Tim5_CAN_MicroSeconds_Count(void){
	tim5_overflow_count++;
}

/*
 * The one place a TIM5 wrap is counted. Clear-and-count is indivisible: with
 * PRIMASK set, no reader of any priority can see the flag cleared and the
 * count not yet bumped — the gap HAL's own handler leaves open.
 *
 * Re-checks UIF inside the section, so a second caller (the main-loop
 * recovery below) racing the ISR just finds nothing to do.
 *
 * Cost, for anyone calibrated on 8-bit parts: about eight
 * instructions with interrupts off, ~50 ns at 168 MHz, once per 71.6 min.
 * Less latency than any single bxCAN FIFO read.
 */
void CANLog_Tim5ServiceWrap(void) {
	const uint32_t pm = __get_PRIMASK();
	__disable_irq();

	if ((TIM5->SR & TIM_SR_UIF) != 0u) {
		/* rc_w0: writing 0 clears UIF, writing 1 leaves the others alone. */
		TIM5->SR = ~TIM_SR_UIF;
		tim5_overflow_count++;
	}

	__set_PRIMASK(pm);
}

/*
 * SELF-RECOVERY for the 64-bit clock. Main loop, every pass.
 *
 * Exists because a clock fault is otherwise silent: if the wrap interrupt is
 * not enabled, nothing else notices, and timestamps are wrong in every log
 * past 107.4 minutes. Boot asserts catch a bad start; this catches anything
 * that breaks it LATER, repairs it, and says so in the log.
 *
 * Checks, in order, each one cheap:
 *   - counter running (CEN)                  else restart it
 *   - update interrupt enabled (UIE)         else re-enable it
 *   - TIM5 line enabled in the NVIC          else re-enable it
 *   - wrap flag stuck: UIF set with the counter already past 1 s. The ISR
 *     clears UIF within microseconds of the wrap, so a full second means
 *     it is not running. Fold the wrap in through the same atomic path.
 *
 * The stuck test and the fold happen with interrupts off, so a wrap the ISR
 * is about to service cannot be mistaken for a stuck one. A fold here never
 * double-counts: CANLog_Tim5ServiceWrap() re-tests UIF under PRIMASK.
 *
 * NOT caught: a wrap lost entirely, with UIF cleared and nothing counted.
 * Nothing in the firmware clears UIF except the two counting paths, so that
 * cannot happen short of a new bug — but it would not be detected.
 */
#define CLOCK_STUCK_TICKS   1000000u   /* 1 s past the wrap */
#define CLOCK_EVENT_GAP_MS  1000u

void CANLog_ServiceClock(bool emitEvents) {

	static uint16_t recoveries   = 0;
	static uint8_t  pendingWhat  = 0;
	static uint32_t lastEventMs  = 0;
	static bool     eventEver    = false;

	uint8_t what = 0;

	if ((TIM5->CR1 & TIM_CR1_CEN) == 0u) {
		what |= 0x04u;
		TIM5->CR1 |= TIM_CR1_CEN;
	}
	if ((TIM5->DIER & TIM_DIER_UIE) == 0u) {
		what |= 0x01u;
		TIM5->DIER |= TIM_DIER_UIE;
	}
	if (NVIC_GetEnableIRQ(TIM5_IRQn) == 0u) {
		what |= 0x02u;
		HAL_NVIC_EnableIRQ(TIM5_IRQn);
	}

	{
		const uint32_t pm = __get_PRIMASK();
		__disable_irq();
		if (((TIM5->SR & TIM_SR_UIF) != 0u) && (TIM5->CNT >= CLOCK_STUCK_TICKS)) {
			what |= 0x08u;
			CANLog_Tim5ServiceWrap();   /* nests: restores PRIMASK = 1 */
		}
		__set_PRIMASK(pm);
	}

	if (what != 0u) {
		if (recoveries < 0xFFFFu) {
			recoveries++;
		}
		pendingWhat |= what;
	}

	/* Rate-limited, and accumulated across the gap, so a fault that repeats
	   every pass shows as one event per second with every bit it set. */
	if (emitEvents && (pendingWhat != 0u)) {
		const uint32_t now = HAL_GetTick();
		if (!eventEver || ((now - lastEventMs) >= CLOCK_EVENT_GAP_MS)) {
			const uint8_t p[3] = {
				pendingWhat,
				(uint8_t)(recoveries >> 8),
				(uint8_t)(recoveries)
			};
			CANPoll_EmitEvent(CANPOLL_EV_CLOCK_RECOVERED, p, 3);
			pendingWhat = 0;
			lastEventMs = now;
			eventEver   = true;
		}
	}
}

void Update_Tim6_CAN_FakeData_Tick(void){

	/*
	 * Historical name, kept so the dispatch in interrupts_and_callbacks.c
	 * matches. TIM6 drives the active poll state machine at 4 kHz.
	 *
	 * NOT PREEMPTIBLE BY CAN RX, and that is load-bearing. The poll and the
	 * scan are each one state machine driven from two interrupts: this tick
	 * and the CAN RX ISR (CANPoll_OnRxFrame / CANDiag_OnRxFrame). CANLog_Init()
	 * raises TIM6 to priority 1 — the same as CAN1 RX0/RX1 — overriding the
	 * CubeMX value of 5 in tim.c, and equal priorities cannot preempt each
	 * other. Do not lower this priority without masking CAN RX here instead.
	 *
	 * K-LINE MODE OWNS THE TICK INSTEAD. CAN is never initialised there, so
	 * the poll and scan state machines are not set up and must not run.
	 */
	if (KLine_IsActive()) {
		KLine_Tick();
		return;
	}

	CANPoll_Tick();

	/* The scan shares the tick. Its deadlines are microseconds against the
	   same clock, so an f_sync() stall delays detection without corrupting
	   it — and nothing here touches the display. */
	CANDiag_Tick();

	/* Filter: closes event windows and emits each rate-limit period. Same
	   priority as CAN RX, which is what lets it share the latch unlocked. */
	Filter_Tick();
}

void CANLog_SetHighWaterMark(uint32_t bytes) {
    if (bytes > highWaterMarkBytes) {
    	highWaterMarkBytes = bytes;
    }
    waterMarkBytes = bytes;
}
uint32_t CANLog_GetHighWaterMark(void) { return highWaterMarkBytes; }

void compileTimeCheck(void) {
	_Static_assert(TOTAL_POOL_SIZE % BUFFER_SIZE == 0,
			"TOTAL_POOL_SIZE must be a whole multiple of BUFFER_SIZE");
	_Static_assert(TOTAL_POOL_SIZE % RECORD_SIZE == 0,
			"TOTAL_POOL_SIZE must be a whole multiple of RECORD_SIZE");
	_Static_assert(BUFFER_SIZE % 4096 == 0,
			"BUFFER_SIZE must be a whole multiple of 4096 for erase-block alignment");

	// The two asserts above are also what makes the spam gate's flush boundary
	// safe: the insert head wrapping to 0 is guaranteed both record-aligned and
	// chunk-aligned because TOTAL_POOL_SIZE divides evenly by both. No separate
	// constant to keep in step.
}


void CANLog_EmitPadRecord(void) {
	/*
	 * Deliberately goes through the same emitter as everything else, so it
	 * inherits the critical section and the spam-gate service. A padding record
	 * is a real record in every respect except that it means nothing.
	 */
	uint8_t data[8] = { CANPOLL_EV_PAD, 0, 0, 0, 0, 0, 0, 0 };
	CANLog_EmitRecord(CANPOLL_EVENT_ID, false, 1, data);
}
