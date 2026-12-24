#include "kline.h"
#include "canlog.h"
#include "canpoll.h"      /* event codes, KLINE_DATA_ID, CANPoll_EmitEvent */
#include "buttons.h"
#include "appmode.h"
#include "sdwriter.h"
#include "logindex.h"
#include "display.h"
#include "st7735.h"
#include "fonts.h"
#include "usart.h"
#include "tim.h"
#include <string.h>
#include <stdio.h>

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

static bool active = false;
static const SystemMode_t *sysMode = NULL;

/* HAL's one-byte RX landing spot. Global because interrupts_and_callbacks.c
   re-arms with it from the error path. */
uint8_t kline_rx_byte = 0;

/*
 * The group being assembled. Touched ONLY from interrupt context — the USART1
 * RX/error ISR appends and the TIM6 tick closes — and both run at the same
 * NVIC priority, so neither can preempt the other mid-update. That equality is
 * set in KLine_Init() and is the whole concurrency story; there is no lock.
 */
static uint8_t  grpData[8];
static uint8_t  grpGaps[8];        /* [i] = gap before data[i], 0.1 ms, sat */
static uint8_t  grpCount      = 0;
static uint64_t grpFirstUs    = 0;
static uint16_t grpFirstGapMs = 0xFFFFu;   /* gap before data[0], ms, sat  */
static uint8_t  grpFlagsPending = 0;       /* stamped on the NEXT group    */
static uint8_t  seq = 0;

static uint64_t lastByteUs   = 0;   /* previous byte on the wire, any group */
static uint64_t lastGapUs    = UINT64_MAX;   /* what NoteGap() last returned */
static bool     haveLastByte = false;

/* Set by the RX callback, cleared by the error callback and the tick. Lets
   the error callback pull a byte that HAL delivered AND flagged in the same
   interrupt back out of the group, so it lives only in the error event. */
static bool     byteAppendedThisIrq = false;

/* Capture gate. When paused, bytes are still counted and timed but nothing
   is pushed. Local rather than CANLog_RequestPause(), which gates the CAN RX
   path that is not running here. */
static volatile bool paused = false;

/* ---- counters: ISR-written, main-loop read ---- */

static volatile uint32_t cntBytes    = 0;
static volatile uint32_t cntGroups   = 0;
static volatile uint16_t cntFraming  = 0;   /* FE: breaks and 5-baud bits   */
static volatile uint16_t cntNoise    = 0;
static volatile uint16_t cntOverrun  = 0;   /* UART ORE, not the ring       */
static volatile uint16_t cntParity   = 0;
static volatile uint16_t cntOtherErr = 0;
static volatile uint16_t cntRearms   = 0;
static volatile uint16_t cntLEdges   = 0;
static volatile uint16_t cntBreaks   = 0;   /* hardware LBD                 */
static volatile uint32_t maxGapUs    = 0;   /* longest inter-byte gap seen  */
static volatile uint32_t minGapUs    = 0xFFFFFFFFu;
static volatile uint8_t  lastByte    = 0;
static volatile uint32_t lastRxMs    = 0;   /* HAL_GetTick() at last byte   */

/* ---- main-loop only ---- */

static uint32_t lastCountersMs = 0;
static bool     led3On         = false;
static uint8_t  page           = 0;

/* Hold-to-rotate fires at the threshold while the button is still down.
   The release that follows would otherwise read as a tap and toggle pause;
   this swallows it. */
static bool     rotateFired    = false;

/* One line under the page title saying what the last action did, so a
   flush or rotate is confirmed on screen rather than taken on trust. */
static char     statusMsg[20]  = "";
static uint16_t statusColour   = ST7735_WHITE;

#define KLINE_COUNTERS_PERIOD_MS   1000u
#define KLINE_LED_HOLD_MS           100u
#define KLINE_ROTATE_HOLD_MS       2000u
#define KLINE_PAGE_COUNT              4u

/* ------------------------------------------------------------------ */
/* ISR-side helpers                                                     */
/* ------------------------------------------------------------------ */

static inline uint8_t GapTenths(uint64_t deltaUs) {
	uint64_t t = deltaUs / 100u;
	return (t > 255u) ? 255u : (uint8_t)t;
}

static inline uint16_t GapMs(uint64_t deltaUs) {
	uint64_t m = deltaUs / 1000u;
	return (m > 0xFFFEu) ? 0xFFFEu : (uint16_t)m;
}

static void Led3(uint16_t level) {
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, level);
}

/* USART_SR error bits for the interrupt in progress, captured in the IRQ
   handler before HAL consumes them. Consumed (zeroed) by OnUartError. */
static volatile uint32_t srErrorSnapshot = 0;

void KLine_NoteErrorFlags(uint32_t srErrorBits) {
	srErrorSnapshot = srErrorBits;
}

/*
 * Counted ONLY when it actually re-arms. HAL aborts reception on overrun
 * (ORE) alone; a framing or noise error leaves it running, so the call then
 * returns HAL_BUSY and nothing was recovered. Without the check every
 * framing error would count as a re-arm on a line that never dropped
 * reception once.
 */
static void RearmRx(void) {
	if (HAL_UART_Receive_IT(&huart1, &kline_rx_byte, 1) == HAL_OK) {
		cntRearms++;
	}
}

/* Push the open group as one record and reset it. ISR context. */
static void CloseGroup(uint8_t why) {

	if (grpCount == 0u) {
		return;
	}

	uint8_t reserved[12] = { 0 };

	reserved[0] = (uint8_t)(why | grpFlagsPending);
	grpFlagsPending = 0;

	for (uint8_t i = 1; i < grpCount; i++) {
		reserved[i] = grpGaps[i];
	}

	reserved[8]  = (uint8_t)(grpFirstGapMs);
	reserved[9]  = (uint8_t)(grpFirstGapMs >> 8);
	reserved[10] = seq++;

	cntGroups++;

	if (!paused) {
		CANLog_EmitRecordAt(grpFirstUs, KLINE_DATA_ID, true, grpCount,
		                    grpData, reserved);
	}

	/* Cleared, not just reset. EmitRecordAt copies all 8 data bytes, so
	   without this a 5-byte group would carry bytes 5-7 of the previous
	   group — stale, and a trap for anyone reading past dlc. */
	memset(grpData, 0, sizeof(grpData));
	grpCount = 0;
}

/* Note a byte's arrival time against the previous one, for the gap stats and
   the group's gap bytes. Returns the gap in microseconds, or UINT64_MAX for
   the very first byte. */
static uint64_t NoteGap(uint64_t nowUs) {

	if (!haveLastByte) {
		haveLastByte = true;
		lastByteUs   = nowUs;
		lastGapUs    = UINT64_MAX;
		return UINT64_MAX;
	}

	uint64_t gap = nowUs - lastByteUs;
	lastByteUs   = nowUs;
	lastGapUs    = gap;

	if (gap > maxGapUs) { maxGapUs = (gap > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)gap; }
	if (gap < minGapUs) { minGapUs = (uint32_t)gap; }

	return gap;
}

/* ------------------------------------------------------------------ */
/* ISR entry points                                                     */
/* ------------------------------------------------------------------ */

void KLine_OnRxByte(uint8_t byte) {

	const uint64_t now = CANLog_TimestampUs();

	cntBytes++;
	lastByte = byte;
	lastRxMs = HAL_GetTick();

	const uint64_t gap = NoteGap(now);

	/*
	 * A gap long enough to have closed the group should already have been
	 * acted on by the tick, but the tick is 250 us coarse and this byte may
	 * have beaten it. Close here too so a group never spans a silence.
	 */
	if (grpCount > 0u && gap >= KLINE_GROUP_GAP_US) {
		CloseGroup(KLINE_GF_CLOSED_GAP);
	}

	if (grpCount == 0u) {
		grpFirstUs    = now;
		grpFirstGapMs = (gap == UINT64_MAX) ? 0xFFFFu : GapMs(gap);
		grpGaps[0]    = 0;
	} else {
		grpGaps[grpCount] = GapTenths(gap);
	}

	grpData[grpCount++] = byte;
	byteAppendedThisIrq = true;

	if (grpCount >= 8u) {
		CloseGroup(KLINE_GF_CLOSED_FULL);
	}

	/* Re-arm for the next byte. The count is deliberately NOT bumped here —
	   cntRearms is for recoveries after an error, which is the signal that
	   distinguishes a talking line from a floating one.

	   Return deliberately unchecked HERE (ISR — no halting, no retry loop).
	   HAL has set RxState READY before this callback, so it should not fail;
	   if it ever does, reception stops, and KLine_Service()'s watchdog
	   re-arms it within one main-loop pass. */
	HAL_UART_Receive_IT(&huart1, &kline_rx_byte, 1);
}

void KLine_OnUartError(uint32_t errorCode, uint8_t raw) {

	const uint64_t now = CANLog_TimestampUs();

	/*
	 * The SR snapshot is authoritative; huart->ErrorCode is usually 0 here
	 * (see KLine_NoteErrorFlags). Mapped onto HAL's bit names so the rest of
	 * this function reads the same either way. SR bit positions: PE 0, FE 1,
	 * NE 2, ORE 3 — HAL_UART_ERROR_* happen to use the same values.
	 */
	const uint32_t sr = srErrorSnapshot;
	srErrorSnapshot = 0;
	if (sr != 0u) {
		errorCode = sr;
	}

	/*
	 * HAL may have delivered the offending byte to RxCplt in this same
	 * interrupt before calling us — a framing error still has a data byte.
	 * If so, take it back out of the group: the error event below carries it
	 * with its exact time, and a 0x00 from a break is not stream data.
	 */
	const bool byteWasAppended = byteAppendedThisIrq;
	if (byteWasAppended && grpCount > 0u) {
		grpCount--;
		cntBytes--;
	}
	byteAppendedThisIrq = false;

	/* Whatever was in flight ends here; the error splits the stream. */
	CloseGroup(KLINE_GF_CLOSED_ERROR);
	grpFlagsPending |= KLINE_GF_AFTER_ERROR;

	uint8_t ev;
	if (errorCode & HAL_UART_ERROR_FE) {
		cntFraming++;
		ev = KLINE_EV_FRAMING;
	} else if (errorCode & HAL_UART_ERROR_NE) {
		cntNoise++;
		ev = KLINE_EV_NOISE;
	} else if (errorCode & HAL_UART_ERROR_ORE) {
		cntOverrun++;
		ev = KLINE_EV_OVERRUN;
	} else if (errorCode & HAL_UART_ERROR_PE) {
		cntParity++;
		ev = KLINE_EV_PARITY;
	} else {
		cntOtherErr++;
		ev = KLINE_EV_UART_OTHER;
	}

	/*
	 * Timed like a byte, because for the init sequences it IS the data: one
	 * framing error per 200 ms low of a 5-baud address, one per 25 ms fast
	 * init break. The gap since the previous byte-or-error is what lets the
	 * desktop tell those apart and reconstruct the 5-baud address.
	 *
	 * NOT re-stamped if the byte already was: OnRxByte called NoteGap() for
	 * this same instant a moment ago, and a second call would record a
	 * zero-length gap and pollute min-gap to 0. Reuse its gap instead.
	 */
	uint64_t gap;
	if (byteWasAppended) {
		gap = lastGapUs;
	} else {
		gap = NoteGap(now);
	}
	const uint16_t gapMs = (gap == UINT64_MAX) ? 0xFFFFu : GapMs(gap);

	if (!paused) {
		uint8_t p[6];
		p[0] = raw;
		p[1] = (uint8_t)(errorCode & 0xFFu);
		p[2] = (uint8_t)(gapMs);
		p[3] = (uint8_t)(gapMs >> 8);
		p[4] = (uint8_t)(cntRearms);
		p[5] = (uint8_t)(cntRearms >> 8);
		CANPoll_EmitEvent(ev, p, 6);
	}

	/*
	 * HAL has aborted reception. This is the only thing that restarts it —
	 * without the re-arm one glitch kills capture silently and forever.
	 */
	RearmRx();
}

void KLine_OnLLineEdge(void) {

	cntLEdges++;

	if (paused) {
		return;
	}

	/* Level AFTER the edge, read now. Both edges interrupt, so a rising edge
	   reads 1 and a falling edge 0 — unless a second edge beat us here, in
	   which case the count still says two edges happened. */
	uint8_t p[1];
	p[0] = (HAL_GPIO_ReadPin(L_LINE_GPIO_Port, L_LINE_Pin) == GPIO_PIN_SET) ? 1u : 0u;
	CANPoll_EmitEvent(KLINE_EV_L_EDGE, p, 1);
}

void KLine_OnBreak(void) {

	const uint64_t now = CANLog_TimestampUs();

	cntBreaks++;
	lastRxMs = HAL_GetTick();   /* a break is activity — light LED_3 */

	/* A break ends whatever was being assembled; it is a line event, not a
	   byte, and the fast init that follows it starts a new conversation. */
	CloseGroup(KLINE_GF_CLOSED_ERROR);
	grpFlagsPending |= KLINE_GF_AFTER_ERROR;

	const uint64_t gap = NoteGap(now);
	const uint16_t gapMs = (gap == UINT64_MAX) ? 0xFFFFu : GapMs(gap);

	if (!paused) {
		uint8_t p[2] = { (uint8_t)gapMs, (uint8_t)(gapMs >> 8) };
		CANPoll_EmitEvent(KLINE_EV_BREAK, p, 2);
	}
}

void KLine_Tick(void) {

	byteAppendedThisIrq = false;

	if (grpCount == 0u) {
		return;
	}

	const uint64_t now = CANLog_TimestampUs();

	if ((now - lastByteUs) >= KLINE_GROUP_GAP_US) {
		CloseGroup(KLINE_GF_CLOSED_GAP);
	}
}

/* ------------------------------------------------------------------ */
/* Counters out, as records                                             */
/* ------------------------------------------------------------------ */

static void EmitCountersA(void) {
	uint8_t p[7];
	uint32_t b = cntBytes, g = cntGroups;
	uint16_t r = cntRearms;
	p[0] = (uint8_t)(b);      p[1] = (uint8_t)(b >> 8);  p[2] = (uint8_t)(b >> 16);
	p[3] = (uint8_t)(g);      p[4] = (uint8_t)(g >> 8);
	p[5] = (uint8_t)(r);      p[6] = (uint8_t)(r >> 8);
	CANPoll_EmitEvent(KLINE_EV_COUNTERS_A, p, 7);
}

static void EmitCountersB(void) {
	uint8_t p[7];
	uint16_t fe = cntFraming, ne = cntNoise, ore = cntOverrun;
	p[0] = (uint8_t)(fe);     p[1] = (uint8_t)(fe >> 8);
	p[2] = (uint8_t)(ne);     p[3] = (uint8_t)(ne >> 8);
	p[4] = (uint8_t)(ore);    p[5] = (uint8_t)(ore >> 8);
	p[6] = (uint8_t)(cntParity + cntOtherErr);
	CANPoll_EmitEvent(KLINE_EV_COUNTERS_B, p, 7);
}

static void EmitTiming(void) {
	uint8_t p[7];
	uint32_t mx = maxGapUs / 1000u;                 /* ms */
	uint32_t mn = (minGapUs == 0xFFFFFFFFu) ? 0xFFFFu : (minGapUs / 100u);  /* 0.1 ms */
	if (mx > 0xFFFFu) mx = 0xFFFFu;
	if (mn > 0xFFFFu) mn = 0xFFFFu;
	uint16_t le = cntLEdges;
	p[0] = (uint8_t)(mx);     p[1] = (uint8_t)(mx >> 8);
	p[2] = (uint8_t)(mn);     p[3] = (uint8_t)(mn >> 8);
	p[4] = (uint8_t)(le);     p[5] = (uint8_t)(le >> 8);
	p[6] = lastByte;
	CANPoll_EmitEvent(KLINE_EV_TIMING, p, 7);
}

/* ------------------------------------------------------------------ */
/* Screen — static once, pages only while paused                        */
/* ------------------------------------------------------------------ */

static void PaintStatic(void) {
	char line[24];

	/*
	 * Painted at boot and on every resume, never during capture. The counts
	 * are a SNAPSHOT at paint time — zero at boot, "what you had so far" on
	 * resume — so a glance tells you whether anything was captured without
	 * the screen ever being touched while it is.
	 */
	ST7735_FillScreen(ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(0), "K-LINE 10400 RX", Font_7x10, ST7735_CYAN, ST7735_BLACK);

	snprintf(line, sizeof(line), "%s", AppMode_CurrentFilename());
	ST7735_WriteString(5, GetDisplayLine(2), line, Font_7x10, ST7735_WHITE, ST7735_BLACK);

	snprintf(line, sizeof(line), "so far: %lu msg", (unsigned long)cntGroups);
	ST7735_WriteString(5, GetDisplayLine(3), line, Font_7x10, ST7735_WHITE, ST7735_BLACK);

	ST7735_WriteString(5, GetDisplayLine(5), "LED3 = activity", Font_7x10, ST7735_WHITE, ST7735_BLACK);

	ST7735_WriteString(5, GetDisplayLine(7), "S2 tap  save", Font_7x10, ST7735_WHITE, ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(8), "S2 hold rotate", Font_7x10, ST7735_WHITE, ST7735_BLACK);

	ST7735_WriteString(5, GetDisplayLine(10), "CAPTURING", Font_7x10, ST7735_GREEN, ST7735_BLACK);
}

static void PaintPage(uint8_t pg) {
	char line[24];
	uint8_t row = 2;

	static const char *pageName[KLINE_PAGE_COUNT] = { "COUNTS", "ERRORS", "TIMING", "FILE" };

	ST7735_FillScreen(ST7735_BLACK);
	snprintf(line, sizeof(line), "PAUSED %u/%u %s", (unsigned)(pg + 1u), (unsigned)KLINE_PAGE_COUNT, pageName[pg]);
	ST7735_WriteString(5, GetDisplayLine(0), line, Font_7x10, ST7735_YELLOW, ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(1), statusMsg, Font_7x10, statusColour, ST7735_BLACK);

#define ROW(fmt, ...) do { snprintf(line, sizeof(line), fmt, __VA_ARGS__); \
	ST7735_WriteString(5, GetDisplayLine(row++), line, Font_7x10, ST7735_WHITE, ST7735_BLACK); } while (0)

	switch (pg) {
	case 0:
		ROW("Bytes  %lu",  (unsigned long)cntBytes);
		ROW("Groups %lu",  (unsigned long)cntGroups);
		ROW("Rearms %u",   (unsigned)cntRearms);
		ROW("Last   %02X", (unsigned)lastByte);
		EmitCountersA();
		break;
	case 1:
		ROW("Frame  %u", (unsigned)cntFraming);
		ROW("Noise  %u", (unsigned)cntNoise);
		ROW("Ovrrun %u", (unsigned)cntOverrun);
		ROW("Parity %u", (unsigned)cntParity);
		ROW("Other  %u", (unsigned)cntOtherErr);
		EmitCountersB();
		break;
	case 2:
		ROW("MaxGap %lums", (unsigned long)(maxGapUs / 1000u));
		if (minGapUs == 0xFFFFFFFFu) {
			ROW("MinGap %s", "-");
		} else {
			ROW("MinGap %luus", (unsigned long)minGapUs);
		}
		ROW("L edge %u", (unsigned)cntLEdges);
		ROW("Breaks %u", (unsigned)cntBreaks);
		EmitTiming();
		break;
	default:
		ROW("Ring ov %lu", (unsigned long)CANLog_GetOverrunCount());
		ROW("HWM    %lu", (unsigned long)CANLog_GetHighWaterMark());
		ROW("File   %luK", (unsigned long)(SDWriter_CurrentSize() / 1024u));
		ROW("%s", AppMode_CurrentFilename());
		break;
	}
#undef ROW

	ST7735_WriteString(5, GetDisplayLine(9),  "S3 next page", Font_7x10, ST7735_WHITE, ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(10), "S2 tap  resume", Font_7x10, ST7735_GREEN, ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(11), "S2 hold rotate", Font_7x10, ST7735_WHITE, ST7735_BLACK);
}

/* ------------------------------------------------------------------ */
/* Init / service                                                       */
/* ------------------------------------------------------------------ */

void KLine_Init(const SystemMode_t *mode) {

	sysMode = mode;

	/*
	 * PRIORITIES ARE SET IN CUBEMX, NOT HERE. USART1 and TIM6 are both at
	 * preemption priority 1 in the .ioc — EQUAL — so the RX/error/break ISR
	 * and the gap-close tick cannot preempt each other, which is what makes
	 * the shared group state safe with no lock. Capture (USART1) sits above
	 * SDIO (3) and its DMA (2): a byte is never delayed by the card.
	 *
	 * Hardware configuration belongs in the hardware configurator. The
	 * assert below is the only runtime trace of it: a regeneration that lost
	 * the setting fails loudly at boot rather than racing quietly.
	 */
	{
		uint32_t pp, sp;
		HAL_NVIC_GetPriority(USART1_IRQn,   HAL_NVIC_GetPriorityGrouping(), &pp, &sp);
		uint32_t ppTim;
		HAL_NVIC_GetPriority(TIM6_DAC_IRQn, HAL_NVIC_GetPriorityGrouping(), &ppTim, &sp);
		if (pp != ppTim) {
			Error_Handler();   /* .ioc regenerated without the NVIC change */
		}
	}

	/* TIM5 is the timestamp clock. main.c starts it with its update interrupt
	   in every mode; starting it again here would fail with HAL_ERROR (handle
	   not READY), so assert it is running instead (see main.c). */
	if (((htim5.Instance->CR1  & TIM_CR1_CEN) == 0u)
	 || ((htim5.Instance->DIER & TIM_DIER_UIE) == 0u)) {
		Error_Handler();
	}

	/* LIN break detect interrupt. LIN mode itself is CubeMX; HAL_LIN_Init()
	   has run from MX_USART1_UART_Init(). This just enables the flag's IRQ —
	   the hook is in USART1_IRQHandler(), stm32f4xx_it.c. */
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_LBD);

	Led3(0);
	led3On         = false;
	lastCountersMs = HAL_GetTick();

	PaintStatic();

	/* Mode marker at the top of the stream, after the file header. */
	{
		uint8_t p[2] = { 10400u / 100u, 0x01u };   /* baud/100, 1 = RX only */
		CANPoll_EmitEvent(KLINE_EV_MODE_START, p, 2);
	}

	active = true;

	/* Gap-close tick, then arm reception LAST so no byte can arrive before
	   the state that receives it exists.

	   Return values are checked because an unchecked start fails silently.
	   Both can only fail on a code bug at boot — handle not READY — so halt.
	   Reception failing LATER is handled differently: see the re-arm watchdog
	   in KLine_Service(). */
	if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_UART_Receive_IT(&huart1, &kline_rx_byte, 1) != HAL_OK) {
		Error_Handler();
	}
}

bool KLine_IsActive(void) {
	return active;
}


void KLine_Service(void) {

	const uint32_t now = HAL_GetTick();

	/*
	 * ---- reception watchdog ----
	 *
	 * Byte reception is one-shot HAL_UART_Receive_IT, re-armed from the ISR
	 * after every byte and after an overrun abort. Both re-arms are in ISR
	 * context where a failure can only be ignored — and a failed re-arm means
	 * the capture silently stops for good.
	 *
	 * RxState READY outside the ISR means nothing is armed. Interrupts off so
	 * the RX ISR cannot be mid-re-arm while this looks. Counted in cntRearms:
	 * it is a recovery, and should never happen.
	 */
	{
		const uint32_t pm = __get_PRIMASK();
		__disable_irq();
		if (huart1.RxState == HAL_UART_STATE_READY) {
			RearmRx();
		}
		__set_PRIMASK(pm);
	}

	/* ---- LED_3: retriggerable one-shot, any byte lights it ---- */

	/* Stamp first, tick second. Reading `now` before the stamp lets an ISR
	   write a newer stamp in between, and the unsigned subtraction then wraps
	   to a huge "time since". See CANLog_MsSinceLastFrame(). */
	const uint32_t lastRx = lastRxMs;
	const bool recent = (lastRx != 0u) && ((now - lastRx) < KLINE_LED_HOLD_MS);

	if (recent != led3On) {
		led3On = recent;
		Led3(recent ? 999u : 0u);
	}

	/* ---- periodic counters into the stream ---- */

	if (!paused && (now - lastCountersMs) >= KLINE_COUNTERS_PERIOD_MS) {
		lastCountersMs = now;
		EmitCountersA();
	}

	/* ---- buttons ---- */

	/*
	 * HOLD-TO-ROTATE FIRES WHILE THE BUTTON IS STILL DOWN, at 2 s, and the
	 * screen says so — that is the cue to let go. Firing on release would
	 * mean holding, releasing, and only then finding out whether anything
	 * happened. The release is then swallowed below so it cannot double as a
	 * pause/resume tap.
	 */
	if (!rotateFired && Buttons_HeldMs(BTN_PB2) >= KLINE_ROTATE_HOLD_MS) {

		rotateFired = true;

		/* Say it is happening before doing it: the flush and rotate take
		   long enough to see, and this is the "release now" signal. */
		ST7735_FillScreen(ST7735_BLACK);
		ST7735_WriteString(5, GetDisplayLine(0), "ROTATING...", Font_7x10, ST7735_YELLOW, ST7735_BLACK);
		ST7735_WriteString(5, GetDisplayLine(2), "release S2", Font_7x10, ST7735_WHITE, ST7735_BLACK);

		/*
		 * Pause first if not already, then FLUSH, then rotate.
		 *
		 * The flush is load-bearing. AppMode_RotateFile() refuses an empty
		 * file — via a menu confirm that is a silent no-op here — and
		 * "empty" is measured ON DISK. Until something flushes, the file is
		 * 0 bytes however much the ring holds, so without this every rotate
		 * would be refused.
		 *
		 * A genuinely empty session is still refused, correctly: nothing
		 * captured means no junk file — and the status line says so.
		 */
		if (!paused) {
			paused = true;
			CloseGroup(KLINE_GF_CLOSED_PAUSE);
			CANPoll_EmitEvent(KLINE_EV_PAUSED, NULL, 0);
		}
		SDWriter_FlushRemainder();

		char before[LOGINDEX_MAX_LEN];
		strncpy(before, AppMode_CurrentFilename(), sizeof(before) - 1u);
		before[sizeof(before) - 1u] = '\0';

		AppMode_RotateFile();

		if (strcmp(before, AppMode_CurrentFilename()) != 0) {
			snprintf(statusMsg, sizeof(statusMsg), "New %s", AppMode_CurrentFilename());
			statusColour = ST7735_GREEN;
			CANPoll_EmitEvent(KLINE_EV_MODE_START, NULL, 0);
		} else {
			/* Same file: refused. Empty on disk is the only cause here. */
			snprintf(statusMsg, sizeof(statusMsg), "Not rotated:empty");
			statusColour = ST7735_RED;
		}

		/* Result onto the ROTATING screen, which stays up until release —
		   the page paint is in the release handler below. Painting the page
		   here would flash the confirmation past under the finger. */
		ST7735_WriteString(5, GetDisplayLine(4), statusMsg, Font_7x10, statusColour, ST7735_BLACK);
		page = 0;
	}

	uint32_t held = 0;

	if (Buttons_TakeEvent(BTN_PB2, &held)) {

		if (rotateFired) {
			/* The release after a hold-rotate. Already acted on; now show
			   the page the user was waiting for. */
			rotateFired = false;
			PaintPage(page);
		}
		else if (!paused) {
			/*
			 * Pause MAKES THE DATA SAFE. The ring is drained to the card here,
			 * same as the CAN scan does the moment it finishes and for the
			 * same reason: on a bus that is not broadcasting, nothing follows
			 * to push the last chunk out, and a short session then power-off
			 * would lose everything. Costs up to ~255 pad records to reach
			 * the 12 KB alignment — see DrainRing().
			 */
			paused = true;
			CloseGroup(KLINE_GF_CLOSED_PAUSE);
			CANPoll_EmitEvent(KLINE_EV_PAUSED, NULL, 0);
			SDWriter_FlushRemainder();

			snprintf(statusMsg, sizeof(statusMsg), "Saved to card");
			statusColour = ST7735_GREEN;

			page = 0;
			PaintPage(page);
		}
		else {
			paused = false;
			statusMsg[0] = '\0';
			CANPoll_EmitEvent(KLINE_EV_RESUMED, NULL, 0);
			PaintStatic();
		}
	}

	if (Buttons_TakeEvent(BTN_PB3, &held)) {
		if (paused) {
			page = (uint8_t)((page + 1u) % KLINE_PAGE_COUNT);
			PaintPage(page);
		}
		/* Not paused: ignored. The screen is not touched while capturing. */
	}
}
