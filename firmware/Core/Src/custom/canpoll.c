#include "canpoll.h"
#include "canlog.h"
#include "can.h"
#include "bikeconfig.h"
#include "candiag.h"    /* CANDiag_IsRunning — the poll yields to a scan */
#include <string.h>

/*
 * See canpoll.h for the protocol and the measured evidence behind every
 * constant.
 *
 * CONTEXT: everything in this file except CANPoll_Init() and
 * CANPoll_EmitFileHeader() runs in interrupt context — CANPoll_OnRxFrame()
 * from CAN1_RX0, CANPoll_Tick() from TIM6, CANPoll_OnCanError() from CAN1_SCE.
 *
 * All three of those interrupts are deliberately set to the SAME NVIC
 * preemption priority (1) in CANLog_Init(). Two of them transmit, and
 * HAL_CAN_AddTxMessage() reads TSR to pick a free mailbox and then writes it —
 * a preemption between those two steps lets both contexts select the same
 * mailbox. Equal priority means they serialise instead, which costs nothing
 * and needs no critical section. Do not raise one of them without raising all
 * three.
 */

/* The two frames we ever send. Byte-identical to requests already seen on
   the bus, deliberately, so nothing downstream has to distinguish them. Padding is 0x55 and the DLC is
   always 8 — the ECU appears not to care, but matching removes a variable.
   The request frame is per-bike and lives in the BikeDef_t table in
   bikeconfig.c; only flow control is fixed here. */
static const uint8_t FLOWCTRL_FRAME[8] = { 0x30, 0x00, 0x00, 0x55, 0x55, 0x55, 0x55, 0x55 };

/*
 * How long transmission stays inhibited after an ACK error or bus-off, on top
 * of having to re-establish presence.
 *
 * Presence alone is not enough. The trigger ID runs at 10 Hz, so a bus that is
 * broadcasting but not acknowledging us would re-arm within 100 ms and earn
 * another ACK error — 32 of those reaches bus-off. A flat hold breaks that
 * loop. One second of lost poll is nothing; bus-off costs reception.
 */
#define CANPOLL_INHIBIT_HOLD_US   1000000u

static volatile CANPollState_t state = CANPOLL_DISABLED;
static bool activeModeAllowed = false;

static volatile uint64_t lastPresenceUs = 0;
static volatile bool     presenceSeen   = false;

static uint64_t idleSinceUs   = 0;   /* when the gap started            */
static uint64_t requestSentUs = 0;   /* AWAIT_FF deadline base          */
static uint64_t flowCtrlSentUs = 0;  /* AWAIT_CF deadline base          */
static uint64_t inhibitUntilUs = 0;
static uint64_t lastCountersUs = 0;

static uint32_t cfRemaining = 0;

/*
 * The POLL's in-flight mailbox — what CANPoll_AbortPendingTx() cancels.
 *
 * Written only by CANPoll_Send(), never by CANPoll_SendTo(). SendTo is shared
 * with the identification scan; if it wrote these directly, a scan request
 * would overwrite the poll's record and the poll's next abort (ACK error,
 * presence loss, bike change) would cancel whatever mailbox the SCAN had last
 * used, silently dropping a queued scan request or flow control.
 */
static uint32_t txMailbox      = 0;
static bool     txMailboxValid = false;

/* Mailbox used by the most recent successful CANPoll_SendTo(), whoever the
   caller. CANPoll_Send() copies it into txMailbox; the scan ignores it. */
static uint32_t lastSendMailbox = 0;

/*
 * Report the ONSET of a fault run, not every instance.
 *
 * An ECU that is broadcasting but declining to answer 0x21 satisfies the
 * presence gate, so we poll, skip, and poll again roughly every 20 ms. Without
 * these latches that is 50 synthetic records a second — precisely the flooding
 * the spam gate exists to stop, and these records deliberately bypass it.
 *
 * Same philosophy as the spam gate: one marker when it starts. The counters
 * below keep the true totals, and a completed transaction clears the latch so
 * a later recurrence is reported again.
 */
static bool skipReported      = false;
static bool truncatedReported = false;
static bool txFailReported    = false;
static bool refusedReported   = false;

/*
 * How often the counter snapshot goes into the log while actively polling.
 *
 * Emitted only while polling — not while GATED — so a bike that is switched
 * off produces none. 60 records an hour at 48 bytes is under 3 kB against a
 * ~70 kB/s stream, which is free, but writing them into a log nobody is
 * filling would slowly push a file past "empty" and defeat the empty-file
 * reuse rule.
 */
#define CANPOLL_COUNTERS_PERIOD_US   60000000u

static uint32_t transactionCount = 0;
static uint32_t skipCount        = 0;
static uint32_t truncatedCount   = 0;
static uint32_t txFailCount      = 0;
static uint32_t ackErrorCount    = 0;
static uint32_t busOffCount      = 0;
static uint32_t refusedCount     = 0;

/* The definition the state machine is currently built around. Compared against
   BikeConfig_GetEffective() every tick, so a live bike change is noticed
   without any notification plumbing. */
static const BikeDef_t *activeDef = NULL;

/* Filled by CANPoll_Send() and handed back by CANPoll_OnRxFrame() for the
   caller to log. Static rather than returned by value so the caller gets a
   pointer it can null-check; only ever valid inside the one ISR call. */
static CANPollTxEcho_t txEcho;

static void CANPoll_Emit(uint8_t event, const uint8_t *payload, uint8_t payloadLen);
static void CANPoll_EmitCounters(void);
static void CANPoll_Inhibit(uint8_t reason, uint64_t nowUs);
static void CANPoll_AbortPendingTx(void);

/* The poll's own send, in terms of the public one. Everything the poll sends
   goes to the current profile's physical request ID, so it has no reason to
   name a target and the two callers here stay short. */
static inline bool CANPoll_Send(const BikeDef_t *bike, const uint8_t *payload) {
	if (CANPoll_SendTo(bike->diagRequestId, bike->diagExtended, payload) == NULL) {
		txMailboxValid = false;
		return false;
	}
	txMailbox      = lastSendMailbox;
	txMailboxValid = true;
	return true;
}

void CANPoll_Init(bool activeMode) {

	activeModeAllowed = activeMode;

	lastPresenceUs = 0;
	presenceSeen   = false;
	cfRemaining    = 0;
	txMailboxValid = false;
	inhibitUntilUs = 0;

	skipReported      = false;
	truncatedReported = false;
	txFailReported    = false;
	refusedReported   = false;
	lastCountersUs    = 0;

	transactionCount = 0;
	skipCount        = 0;
	truncatedCount   = 0;
	txFailCount      = 0;
	ackErrorCount    = 0;
	busOffCount      = 0;
	refusedCount     = 0;
	activeDef        = NULL;

	/*
	 * Silent mode is not "active mode with the transmits skipped".
	 *
	 * RM0090: a silent peripheral cannot start a transmission. The reading here
	 * is that a queued frame therefore never completes, the mailboxes fill, and
	 * every later AddTxMessage fails — a slow leak with no symptom until the
	 * poll silently stops. INFERRED from the manual, not measured, but the
	 * guard costs one branch so it is not worth proving.
	 */
	state = activeMode ? CANPOLL_GATED : CANPOLL_DISABLED;
}

/* ------------------------------------------------------------------ */
/* Transmit                                                            */
/* ------------------------------------------------------------------ */

/*
 * TRANSMIT WHITELIST. Nothing leaves this firmware whose service byte is not
 * named here, whatever a table says.
 *
 * This is the single transmit choke point, so the rule is enforceable in one
 * place — which matters because the identification scan's transmissions are
 * table-driven. A typo in a
 * DID table is harmless. A typo in a service byte is not, and the difference
 * between a safe session change and a dangerous one is one bit:
 *
 *     02 10 03    extendedDiagnosticSession    safe
 *     02 10 02    programmingSession           NEVER
 *
 * A whitelist makes the second unreachable by construction rather than by
 * everyone remembering. Refused for the same reason: 0x2E writes values, 0x2F
 * drives actuators, 0x31 runs calibrations, 0x11 resets the module, 0x27 locks
 * out after failed attempts, 0x87 can change the bus bitrate and take a module
 * off the bus until it is power cycled.
 *
 * Reads cannot modify anything. An unsupported identifier comes back as a
 * negative response, not a side effect.
 */
static bool CANPoll_ServicePermitted(const uint8_t *frame) {

	uint8_t pci = (uint8_t)(frame[0] & 0xF0u);

	/* Flow control is transport, not a service — it carries no service byte to
	   check and refusing it would break every multi-frame read. */
	if (pci == 0x30u) {
		return true;
	}

	/* Single frames only. We do not send first or consecutive frames yet, and
	   when we do they need their own handling rather than falling through here
	   unchecked. */
	if (pci != 0x00u) {
		return false;
	}

	switch (frame[1]) {

	case 0x01u:   /* OBD-II Mode 01, current data. Legislated, read-only, and
	                 PID 0x00 — supported-PID bitmap — is about as close to
	                 universally answered as anything on a vehicle bus gets.
	                 The generic 11-bit and 29-bit profiles have nothing else
	                 to ask. */
	case 0x09u:   /* OBD-II Mode 09, vehicle information. Read-only, same
	                 class. The UDS 0xF8xx identifier block mirrors
	                 it by another route. */
	case 0x21u:   /* readDataByLocalIdentifier — the existing Yamaha poll, and
	                 the ONLY non-standard service this firmware sends */
	case 0x19u:   /* ReadDTCInformation. A READ, despite living in the
	                 diagnostic-and-communication block — it enumerates stored
	                 fault codes and their status and changes nothing. Needed
	                 for the Honda, whose ECM carries a full ISO 14229 DTC
	                 subsystem; 0x14 clearDiagnosticInformation is the one in
	                 that area that DOES write, and it stays refused. */
	case 0x22u:   /* ReadDataByIdentifier                          */
	case 0x3Eu:   /* TesterPresent. 0x3E cannot REPLACE
	                 the 10 03 broadcast; it cannot open a session. It is still
	                 the right tool for state-free enumeration, and on the
	                 Honda it is the only thing in a real capture that finds
	                 the second module. Changes nothing on any ECU by
	                 definition. */
		return true;

	case 0x12u:   /* Yamaha saved-event read, PINNED to 12 nn 01 11 only.
	                 Service 0x12 as a whole is not opened up — only the
	                 event-read shape, whose trailing 01 11 the ECU handler
	                 itself requires. Any other 0x12 subfunction is refused.
	                 The event CLEAR paths in the image are a different service
	                 and are not reachable from here. Reading sets a
	                 capture-inhibit latch that candiag.c clears deliberately;
	                 the read itself writes nothing. nn = 00 is permitted — it
	                 is the deterministic latch-release the sweep ends with. */
		return (frame[3] == 0x01u) && (frame[4] == 0x11u);

	case 0x10u:   /* DiagnosticSessionControl — sub-function matters.
	                 0x02 programmingSession is refused here rather than merely
	                 avoided, and so is Honda's manufacturer session 0x60 —
	                 nothing this firmware does needs to be inside it. */
		return (frame[2] == 0x01u)    /* default  */
		    || (frame[2] == 0x03u);   /* extended */

	default:
		return false;
	}
}

const CANPollTxEcho_t *CANPoll_SendTo(uint32_t targetId, bool targetExt,
                                      const uint8_t *payload) {

	if (!CANPoll_ServicePermitted(payload)) {
		/* Logged and counted, never sent. Reaching here is a firmware bug, not
		   a bus condition, so it is worth being loud about in the log. */
		refusedCount++;

		/* Onset-latched like the other faults. A refusal means a firmware bug
		   rather than a bus condition, so it will repeat every cycle until
		   someone fixes it — 50 records a second saying the same thing. The
		   counter keeps the true total. */
		if (!refusedReported) {
			refusedReported = true;

			uint8_t detail[2] = { payload[0], payload[1] };
			CANPoll_Emit(CANPOLL_EV_TX_REFUSED, detail, 2);
		}
		return NULL;
	}

	CAN_TxHeaderTypeDef header;

	if (targetExt) {
		header.ExtId = targetId;
		header.StdId = 0;
		header.IDE   = CAN_ID_EXT;
	} else {
		header.StdId = targetId;
		header.ExtId = 0;
		header.IDE   = CAN_ID_STD;
	}

	header.RTR   = CAN_RTR_DATA;
	header.DLC   = 8;
	header.TransmitGlobalTime = DISABLE;

	/* Described for whoever logs it, carrying the ID and width used rather than
	   letting the caller assume 11-bit. */
	txEcho.id   = targetId;
	txEcho.ext  = targetExt;
	txEcho.dlc  = 8;
	txEcho.data = payload;

	if (HAL_CAN_AddTxMessage(&hcan1, &header, payload, &lastSendMailbox) != HAL_OK) {
		/* Every mailbox busy. Nothing to do but let the state machine time
		   out and try again — there is no queue to fall back on and no
		   value in spinning here, in an ISR, waiting for one to free. */
		txFailCount++;

		/*
		 * Logged, because this is the one failure that would otherwise
		 * leave nothing behind at all: the request record below is never
		 * reached either, so the stream just has a hole in it.
		 *
		 * Onset-latched like the other fault reports — a full mailbox is
		 * far more likely to be a persistent condition than a one-off, and
		 * at a 20 ms cycle that would be 50 records a second.
		 *
		 * Which frame failed is worth a byte. A failed flow control aborts
		 * a transaction the ECU has already committed to; a failed request
		 * only costs one sample.
		 */
		if (!txFailReported) {
			txFailReported = true;

			uint8_t which = (payload == FLOWCTRL_FRAME) ? 1u : 0u;
			CANPoll_Emit(CANPOLL_EV_TX_FAIL, &which, 1);
		}
		return NULL;
	}

	/*
	 * NOTHING IS LOGGED HERE. This function puts a frame on the wire and says
	 * nothing about it; each caller logs its own.
	 *
	 * That split exists because the two callers need the record in different
	 * places. CANPoll_Tick() can log a request the moment it is enqueued.
	 * CANPoll_OnRxFrame() cannot: it runs near the top of the RX ISR, ahead of
	 * where the received frame is pushed into the ring, so logging a flow
	 * control here would put it one row AHEAD of the First Frame that provoked
	 * it. Correct on the wire, wrong-looking in the file. It returns the frame
	 * to its caller instead, to be logged after the First Frame.
	 *
	 * It also makes pause fall out for free rather than needing a check here.
	 * A paused RX ISR discards the received frame and never reaches the echo,
	 * so our own transmission is dropped from the log too — but it was still
	 * SENT, which matters: a request issued just before a pause can have its
	 * First Frame arrive during it, and withholding flow control would leave
	 * the ECU hanging mid-transfer over a logging decision.
	 *
	 * Requests cannot be sent while paused at all; CANPOLL_IDLE returns early.
	 *
	 * Both callers timestamp at enqueue rather than transmit-complete. 0x7E0 is
	 * numerically higher than every broadcast ID on this bus so it loses
	 * arbitration to all of them, and the enqueue-to-wire delay is real but
	 * sub-millisecond — roughly 900 us measured. Against that, the few
	 * microseconds the flow control record is deferred by is noise.
	 */
	return &txEcho;
}

static void CANPoll_AbortPendingTx(void) {
	if (txMailboxValid) {
		/*
		 * A request. Abort is a REQUEST, not a guarantee: a frame already on
		 * the wire completes normally and only a queued one is pulled. That is
		 * exactly what we want — if it got out the ECU may still answer, and if
		 * it never made it, it cannot surprise us three cycles later.
		 *
		 * This is the other half of AutoRetransmission = ENABLE. The controller
		 * retries hard for the whole FF window, which at ~25% bus utilisation
		 * is many attempts, and this cancels whatever is left.
		 */
		HAL_CAN_AbortTxRequest(&hcan1, txMailbox);
		txMailboxValid = false;
	}
}

/* ------------------------------------------------------------------ */
/* Receive                                                             */
/* ------------------------------------------------------------------ */

const CANPollTxEcho_t *CANPoll_OnRxFrame(uint32_t id, bool ext, uint8_t dlc,
                                 const uint8_t *data, uint64_t timestampUs) {

	/*
	 * AUTO gets first look, because until the bus identifies itself there is no
	 * definition to gate anything against. A no-op for an explicit selection,
	 * and a no-op once resolved.
	 */
	BikeConfig_OnRxFrame(id, ext);

	const BikeDef_t *bike = BikeConfig_GetEffective();

	/*
	 * Two ways to have nothing to do here, and both mean the same thing: this
	 * function transmits nothing and tracks nothing.
	 *
	 *   bike == NULL          the bus has not identified itself
	 *   !bike->pollSupported  we have no definition for this one
	 *
	 * The second is Honda, for example. The state machine already refuses to
	 * leave CANPOLL_DISABLED for it, so this is belt and braces — but it is the
	 * RIGHT belt: this function is reached from the RX ISR on every single frame
	 * and does not consult `state` at all. Without the check, the only thing
	 * standing between an unsupported bike and a transmitted flow control would
	 * be that its response ID happens not to match. That is a coincidence, not
	 * a guarantee.
	 */
	if (bike == NULL || !bike->pollSupported) {
		return NULL;
	}

	/*
	 * Presence tracking runs even in CANPOLL_DISABLED. It costs one compare,
	 * and having the timestamp already warm means enabling transmission later
	 * does not start from cold.
	 *
	 * ID AND WIDTH, not just the number. Standard 0x23A and extended 0x23A are
	 * different frames on the wire that compare equal as integers, so matching
	 * on the value alone would let a 29-bit bike satisfy an 11-bit bike's gate.
	 * The consequence of that is transmitting one manufacturer's requests at
	 * another's ECU, which is the single worst thing this firmware could do.
	 *
	 * AND presenceId MUST NOT BE THE SENTINEL. 0 means "we do not know this
	 * bike's readiness signal", and CAN ID 0 is a perfectly legal frame — the
	 * highest priority one on an 11-bit bus — so comparing against the
	 * sentinel like any other value lets a real ID-0 frame arm a gate that was
	 * never characterised.
	 *
	 * In the current table every presenceId-0 profile also has pollSupported
	 * false, so the check above returns first — but that is incidental. A
	 * profile that gains a poll definition while its presenceId is still 0
	 * relies on this guard.
	 *
	 * bikeconfig.c guards the same sentinel in the AUTO matcher. One sentinel,
	 * two places that compare against it; both must check.
	 */
	if (bike->presenceId != 0u
	 && id == bike->presenceId && ext == bike->broadcastExtended) {
		lastPresenceUs = timestampUs;

		if (!presenceSeen) {
			presenceSeen = true;

			uint8_t payload[2];
			payload[0] = (uint8_t)(bike->presenceId >> 8);
			payload[1] = (uint8_t)(bike->presenceId);
			CANPoll_Emit(CANPOLL_EV_PRESENCE_GAINED, payload, 2);
		}
	}

	if (id != bike->diagResponseId || ext != bike->diagExtended || dlc < 2u) {
		return NULL;
	}

	uint8_t pci = (uint8_t)(data[0] & 0xF0u);

	/*
	 * SINGLE FRAME — the whole answer in one, no flow control owed.
	 *
	 * The PCI byte already tells us which shape arrived, so this needs no extra
	 * state: 0x0L is a complete response of L bytes, 0x1L is a First Frame with
	 * more to come. Deciding between them BEFORE issuing flow control is the
	 * whole trick.
	 *
	 * This is not only about the generic Mode 01 profiles that need it. A
	 * NEGATIVE RESPONSE is a single frame too — 03 7F 21 xx — so the Yamaha
	 * poll needs it as well, even though the ECU almost never refuses: across
	 * 178,688 captured records there is exactly one negative response in
	 * total, and it belongs to a 0x22 read. Without this path a refusal would
	 * fall through, time out at the 15 ms gate and be logged as a skip — the
	 * failure indistinguishable from silence, which is precisely the ambiguity
	 * the 0x7FE records exist to remove.
	 */
	if (state == CANPOLL_AWAIT_FF && pci == 0x00u) {

		/*
		 * NRC 0x78 is "response pending" and is NOT the answer. The ECU is
		 * asking for more time and the real block follows separately; several
		 * may arrive before it does. Completing the transaction here would turn
		 * a 35-byte read into a four-byte refusal.
		 *
		 * So restart the deadline rather than ending anything — the timeout
		 * should restart when one arrives rather than counting through it.
		 */
		if (dlc >= 4u && data[1] == 0x7Fu && data[3] == 0x78u) {
			requestSentUs = timestampUs;
			return NULL;
		}

		/*
		 * Anything else in one frame is a complete transaction — a positive
		 * response that fitted, or a real refusal. Both are answers, and a
		 * refusal is data rather than a failure.
		 */
		transactionCount++;

		skipReported      = false;
		truncatedReported = false;
		txFailReported    = false;
		refusedReported   = false;

		txMailboxValid = false;
		idleSinceUs    = timestampUs;
		state          = CANPOLL_IDLE;

		return NULL;    /* nothing transmitted — no flow control for a single frame */
	}

	if (state == CANPOLL_AWAIT_FF && pci == 0x10u) {

		/*
		 * First Frame. Its second byte completes the 12-bit total length, so
		 * the number of Consecutive Frames still to come is arithmetic rather
		 * than state:
		 *
		 *     10 23 61 01 xx xx xx xx
		 *        ^^ 0x23 = 35 bytes total, 6 of them carried here
		 *           29 remaining / 7 per CF = 5 frames
		 *
		 * This is the entire extent of our ISO-TP involvement. No payload is
		 * held anywhere — the frames go to the card raw like all other
		 * traffic, and the desktop decoder reassembles them.
		 */
		uint32_t total = ((uint32_t)(data[0] & 0x0Fu) << 8) | (uint32_t)data[1];

		if (total <= 6u) {
			/* Not a legal First Frame; a payload that small would have been a
			   single frame. Leave the state machine to time out rather than
			   act on a malformed header. */
			return NULL;
		}

		cfRemaining = ((total - 6u) + 6u) / 7u;

		/*
		 * Flow control goes out from here, in the RX ISR, and not because it
		 * buys sample rate.
		 *
		 * The main loop stalls for 90-120 ms on f_sync() as a matter of
		 * routine. Flow control sent from there would arrive somewhere inside
		 * that window — still within a typical N_Bs of ~1000 ms, so it would
		 * MOSTLY work, which is the worst kind of mostly: the failures would
		 * correlate with SD card activity and look like anything but what they
		 * are. From here it is ~200 us every time, whatever the card is doing.
		 */
		if (!CANPoll_Send(bike, FLOWCTRL_FRAME)) {
			/* Could not send flow control, so the ECU will send nothing more.
			   Treat it as a skipped poll rather than waiting out CF_TIMEOUT for
			   frames that are never coming. */
			skipCount++;
			if (!skipReported) {
				skipReported = true;
				CANPoll_Emit(CANPOLL_EV_POLL_SKIPPED, NULL, 0);
			}
			idleSinceUs = timestampUs;
			state = CANPOLL_IDLE;
			return NULL;
		}

		flowCtrlSentUs = timestampUs;
		state = CANPOLL_AWAIT_CF;

		/* Sent, not logged. The caller pushes this AFTER the First Frame's own
		   record, so the response lands after its cause. */
		return &txEcho;
	}

	if (state == CANPOLL_AWAIT_CF && pci == 0x20u) {

		if (cfRemaining > 0u) {
			cfRemaining--;
		}

		if (cfRemaining == 0u) {
			transactionCount++;

			/* A good transaction re-arms the fault reports, so a later
			   recurrence is marked in the log rather than swallowed by a
			   latch set minutes ago. */
			skipReported      = false;
			truncatedReported = false;
			txFailReported    = false;
			refusedReported   = false;

			txMailboxValid = false;
			idleSinceUs = timestampUs;
			state = CANPOLL_IDLE;
		}
		return NULL;
	}

	/*
	 * Known benign edge, deliberately not coded around: if a transaction was
	 * abandoned and a stale Consecutive Frame arrives after the NEXT First
	 * Frame, it decrements the new counter one early and the following request
	 * fires slightly ahead of schedule. Self-correcting within one cycle, and
	 * only reachable in the failure path.
	 */

	/*
	 * Fall-through: a 0x7E8 frame we had no reason to answer — a Consecutive
	 * Frame outside AWAIT_CF, or a First Frame we were not expecting.
	 *
	 * This return is load-bearing, not tidiness. Without it the function would
	 * hand back whatever was in r0, which the caller tests against NULL and
	 * then memcpys eight bytes from. -Wall catches a missing return, which is
	 * the reason that warning is worth keeping clean.
	 */
	return NULL;
}

/* ------------------------------------------------------------------ */
/* Tick                                                                */
/* ------------------------------------------------------------------ */

void CANPoll_Tick(void) {

	/*
	 * Bike changes are noticed HERE, ahead of the DISABLED early-return.
	 *
	 * Deliberately a pointer comparison against a cached definition rather than
	 * a notification from the menu. Nothing has to remember to tell us, it
	 * works for a live menu change and an AUTO resolution alike, and it
	 * self-heals if a third thing ever sets the selection.
	 *
	 * It has to be above the early return or a bike selected while the poll is
	 * disabled — which includes every AUTO resolution, since AUTO starts with
	 * no definition at all — would never take effect.
	 */
	const BikeDef_t *bike = BikeConfig_GetEffective();

	if (bike != activeDef) {

		/* Whatever was in flight belonged to the old definition and its
		   response ID. Abandon it rather than let it complete against the new
		   one. */
		CANPoll_AbortPendingTx();

		activeDef    = bike;
		presenceSeen = false;
		cfRemaining  = 0;

		/*
		 * Three separate reasons to refuse to transmit, all ending in the same
		 * place: DIP_1 says silent, no bike is identified, or this bike has no
		 * poll defined. An unidentified bus is exactly when requests should not
		 * be going out.
		 */
		bool canPoll = activeModeAllowed
		            && (activeDef != NULL)
		            && activeDef->pollSupported;

		state = canPoll ? CANPOLL_GATED : CANPOLL_DISABLED;

		uint8_t payload[1] = { (uint8_t)(activeDef ? activeDef->id : 0u) };
		CANPoll_Emit(CANPOLL_EV_BIKE_CHANGED, payload, 1);
	}

	if (state == CANPOLL_DISABLED) {
		return;
	}

	uint64_t now = CANLog_TimestampUs();

	/*
	 * Presence staleness is checked in every state, not just GATED. Losing the
	 * ECU mid-transaction has to abandon that transaction, or we would sit in
	 * AWAIT_CF waiting for frames from something that is no longer there.
	 */
	if (presenceSeen && (now - lastPresenceUs) > CANPOLL_PRESENCE_STALE_US) {

		uint32_t sinceMs = (uint32_t)((now - lastPresenceUs) / 1000u);

		uint8_t payload[4];
		payload[0] = (uint8_t)(activeDef->presenceId >> 8);
		payload[1] = (uint8_t)(activeDef->presenceId);
		payload[2] = (uint8_t)(sinceMs >> 8);
		payload[3] = (uint8_t)(sinceMs);
		CANPoll_Emit(CANPOLL_EV_PRESENCE_LOST, payload, 4);

		presenceSeen = false;
		CANPoll_AbortPendingTx();
		state = CANPOLL_GATED;

		/*
		 * NOTE: we stop transmitting and keep logging. The dropout itself is
		 * likely the most interesting thing in the file, and ABS and 0x401
		 * traffic carries on regardless. Never stop logging here.
		 */
		return;
	}

	/*
	 * Counter snapshot. Only while actually polling — GATED means the bike is
	 * away and there is nothing to report, and writing into a log nobody is
	 * filling would slowly push a file past "empty" and defeat the empty-file
	 * reuse rule.
	 *
	 * The clock is reset rather than free-running, so the first snapshot lands
	 * a full period after polling begins rather than immediately.
	 */
	if (state == CANPOLL_GATED) {
		lastCountersUs = now;
	}
	else if ((now - lastCountersUs) >= CANPOLL_COUNTERS_PERIOD_US) {
		lastCountersUs = now;
		CANPoll_EmitCounters();
	}

	switch (state) {

	case CANPOLL_GATED:
		/* Re-opened by CANPoll_OnRxFrame() seeing the trigger ID. Nothing
		   latches: no button press clears this, and it re-arms silently any
		   number of times per ride. */
		/* Plain comparison, no wrap arithmetic. This is the 64-bit microsecond
		   clock — it runs for 585,000 years. */
		if (presenceSeen && now >= inhibitUntilUs) {
			CANPoll_Emit(CANPOLL_EV_TX_RESUMED, NULL, 0);
			idleSinceUs = now;
			state = CANPOLL_IDLE;
		}
		break;

	case CANPOLL_IDLE:
		/*
		 * Paused means "I have enough", so there is no point generating bus
		 * traffic to fill a log that is being discarded. A transaction already
		 * in flight when the pause landed still completes — CANPoll_OnRxFrame()
		 * is called regardless of pause, so its flow control still goes out and
		 * the ECU is not left hanging.
		 */
		/*
		 * ...and never while the identification scan is running. Leaving the
		 * menu mid-scan resumes logging, which would otherwise restart this
		 * poll alongside the scan. Both talk to the same ECU
		 * and both watch its response ID, so each would accept the other's
		 * answers and send its own flow control on them, and 21 01 would
		 * land inside the scan's extended session. The scan owns the bus
		 * until it finishes.
		 */
		if (CANLog_IsPaused() || CANDiag_IsRunning()) {
			idleSinceUs = now;
			break;
		}

		if ((now - idleSinceUs) >= CANPOLL_GAP_US) {
			if (CANPoll_Send(activeDef, activeDef->pollRequest)) {
				/* Logged here rather than inside CANPoll_Send(). Nothing
				   precedes a request — it is the start of a transaction, not a
				   response to anything — so there is no ordering to respect and
				   it goes in immediately. The flow control is the case that
				   cannot do this; see CANPoll_OnRxFrame(). */
				CANLog_EmitRecord(activeDef->diagRequestId, activeDef->diagExtended, 8,
				                  activeDef->pollRequest);

				requestSentUs = now;
				state = CANPOLL_AWAIT_FF;
			} else {
				/* No free mailbox. Wait out another gap rather than hammering
				   AddTxMessage from a 4 kHz tick. */
				idleSinceUs = now;
			}
		}
		break;

	case CANPOLL_AWAIT_FF:
		if ((now - requestSentUs) >= CANPOLL_FF_TIMEOUT_US) {
			/*
			 * WITHHOLDING FLOW CONTROL IS THE ABORT MECHANISM.
			 *
			 * The flow control frame is our consent. By never sending it, the
			 * ECU sends no Consecutive Frames at all — the transaction is
			 * truncated on the wire, not merely abandoned locally, so there is
			 * nothing left to collide with the next request.
			 *
			 * In the log a skipped poll therefore appears as a First Frame
			 * followed by nothing, rather than a half-finished transfer.
			 */
			CANPoll_AbortPendingTx();
			skipCount++;
			if (!skipReported) {
				skipReported = true;
				CANPoll_Emit(CANPOLL_EV_POLL_SKIPPED, NULL, 0);
			}
			idleSinceUs = now;
			state = CANPOLL_IDLE;
		}
		break;

	case CANPOLL_AWAIT_CF:
		if ((now - flowCtrlSentUs) >= CANPOLL_CF_TIMEOUT_US) {
			/* Committed by having sent flow control, so this only catches a
			   response that stopped mid-stream. The partial response is in the
			   log either way. */
			truncatedCount++;
			txMailboxValid = false;
			if (!truncatedReported) {
				truncatedReported = true;
				CANPoll_Emit(CANPOLL_EV_RESPONSE_TRUNCATED, NULL, 0);
			}
			idleSinceUs = now;
			state = CANPOLL_IDLE;
		}
		break;

	case CANPOLL_DISABLED:
	default:
		break;
	}
}

/* ------------------------------------------------------------------ */
/* Errors                                                              */
/* ------------------------------------------------------------------ */

void CANPoll_OnCanError(uint32_t errorCode) {

	uint64_t now = CANLog_TimestampUs();

	if (errorCode & HAL_CAN_ERROR_BOF) {
		/*
		 * Bus-off stops RECEPTION as well as transmission, which is the only
		 * failure mode in this whole design where a transmit problem costs us
		 * logged frames. AutoBusOff is enabled so the peripheral recovers by
		 * itself — and silent healing is exactly how you never find out it
		 * happened, hence the record.
		 */
		busOffCount++;
		CANPoll_Emit(CANPOLL_EV_BUSOFF_ENTERED, NULL, 0);
		CANPoll_Inhibit(CANPOLL_INHIBIT_BUSOFF, now);
	}
	else if (errorCode & HAL_CAN_ERROR_ACK) {
		/*
		 * Nobody acknowledged us. Every CAN frame must be acknowledged by
		 * another node — two nodes is the hard minimum and a lone node can
		 * never successfully transmit.
		 *
		 * React on the FIRST one, because there is nothing useful to be gained
		 * by continuing to shout at a bus that is not answering.
		 *
		 * An unacknowledged node does NOT reach bus-off quickly. TEC reaches
		 * 128 after 16 frames and the node goes error-passive; the CAN spec
		 * then exempts an error-passive transmitter's acknowledgement errors
		 * from incrementing TEC any further, so it parks there and transmits
		 * indefinitely. Observed on the bike — the key-off 0x401 flood runs for
		 * a full minute into a dead bus.
		 *
		 * Error-passive still receives, so this does not cost logged frames and
		 * is not an emergency. Reacting on the first one is right for the
		 * plain reason above, not because bus-off is imminent.
		 *
		 * An ACK error means the presence gate was wrong. Same destination,
		 * entered reactively rather than preventively.
		 */
		ackErrorCount++;

		uint8_t tec = (uint8_t)((CAN1->ESR >> 16) & 0xFFu);
		CANPoll_Emit(CANPOLL_EV_ACK_ERROR, &tec, 1);
		CANPoll_Inhibit(CANPOLL_INHIBIT_ACK_ERROR, now);
	}

	/* Clear the accumulated code so the next error is seen distinctly rather
	   than re-triggering on a bit set minutes ago. */
	HAL_CAN_ResetError(&hcan1);
}

static void CANPoll_Inhibit(uint8_t reason, uint64_t nowUs) {

	if (state == CANPOLL_DISABLED) {
		return;
	}

	CANPoll_AbortPendingTx();

	CANPoll_Emit(CANPOLL_EV_TX_INHIBITED, &reason, 1);

	/* Both conditions must clear before we transmit again: fresh presence
	   evidence, and the hold expiring. Neither latches. */
	presenceSeen   = false;
	inhibitUntilUs = nowUs + CANPOLL_INHIBIT_HOLD_US;
	state = CANPOLL_GATED;
}

/* ------------------------------------------------------------------ */
/* Synthetic records                                                   */
/* ------------------------------------------------------------------ */

/* Internal shorthand. The public entry point is CANPoll_EmitEvent(); this name
   is kept because it reads better at the twenty-odd call sites above. */
static void CANPoll_Emit(uint8_t event, const uint8_t *payload, uint8_t payloadLen) {
	CANPoll_EmitEvent(event, payload, payloadLen);
}

void CANPoll_EmitEvent(uint8_t event, const uint8_t *payload, uint8_t payloadLen) {

	uint8_t data[8] = { 0 };

	data[0] = event;

	if (payload != NULL && payloadLen > 0u) {
		if (payloadLen > 7u) {
			payloadLen = 7u;
		}
		memcpy(&data[1], payload, payloadLen);
	}

	CANLog_EmitRecord(CANPOLL_EVENT_ID, false, (uint8_t)(payloadLen + 1u), data);
}

/* Clamp rather than wrap. A wrapped total reads as a small number and quietly
   understates a problem; a pegged 0xFFFF reads as "at least this many", which
   is the honest answer. */
static uint16_t Sat16(uint32_t v) {
	return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

static void CANPoll_EmitCounters(void) {

	uint16_t s = Sat16(skipCount);
	uint16_t t = Sat16(truncatedCount);
	uint16_t f = Sat16(txFailCount);

	uint8_t payload[6];

	/* Big-endian throughout, matching 0x7FF and the rest of 0x7FE. */
	payload[0] = (uint8_t)(s >> 8);
	payload[1] = (uint8_t)(s);
	payload[2] = (uint8_t)(t >> 8);
	payload[3] = (uint8_t)(t);
	payload[4] = (uint8_t)(f >> 8);
	payload[5] = (uint8_t)(f);

	CANPoll_Emit(CANPOLL_EV_COUNTERS, payload, 6);
}

void CANPoll_EmitFileHeader(uint32_t logIndex, uint8_t dipBits) {

	/*
	 * One record at the top of every log file, so each file explains itself
	 * with no external notes. That matters once rotation has produced eighty of
	 * them and two rides are being compared weeks apart — same argument as the
	 * FAT timestamps.
	 *
	 * Unlike every other emitter here this runs in THREAD context, from
	 * EnsureLogFile(). CANLog_EmitRecord() guards the ring push for exactly
	 * that reason.
	 */
	uint8_t payload[7] = { 0 };

	payload[0] = FW_VERSION_MAJOR;
	payload[1] = FW_VERSION_MINOR;
	payload[2] = dipBits;
	payload[3] = (uint8_t)(logIndex >> 8);
	payload[4] = (uint8_t)(logIndex);
	payload[5] = 0;   /* reserved */
	payload[6] = 0;   /* reserved */

	CANPoll_Emit(CANPOLL_EV_FILE_HEADER, payload, 7);
}

/* ------------------------------------------------------------------ */
/* Diagnostics                                                         */
/* ------------------------------------------------------------------ */

CANPollState_t CANPoll_GetState(void)          { return state; }
uint32_t CANPoll_GetTransactionCount(void)     { return transactionCount; }
uint32_t CANPoll_GetSkipCount(void)            { return skipCount; }
uint32_t CANPoll_GetTruncatedCount(void)       { return truncatedCount; }
uint32_t CANPoll_GetTxFailCount(void)          { return txFailCount; }
uint32_t CANPoll_GetAckErrorCount(void)        { return ackErrorCount; }
uint32_t CANPoll_GetBusOffCount(void)          { return busOffCount; }
uint32_t CANPoll_GetRefusedCount(void)         { return refusedCount; }
