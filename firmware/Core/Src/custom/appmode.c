// appmode.c — what a button press means. Debounce lives in buttons.c.
#include "appmode.h"
#include "buttons.h"
#include "canlog.h"
#include "canpoll.h"
#include "candiag.h"
#include "bikeconfig.h"
#include "display.h"
#include "logindex.h"
#include "sdwriter.h"
#include "st7735.h"
#include "fonts.h"
#include "tim.h"
#include "menu.h"
#include "filter.h"
#include "fatfs.h"      /* f_getfree for the card stats screen */
#include <string.h>
#include <stdio.h>

/*
 * LED_1 and LED_2 are not driven from here. canlog.c owns them outright, so
 * each compare register has exactly one writer. LED_2 is not a passive "you
 * are paused" blink — the screen already says that. It flashes only when
 * frames are actually being discarded because of the pause, which makes it
 * say something the display can't: the bus is still live and data is being
 * thrown away.
 */

/*
 * Display lines. 9 is the permanent logging state; 10 and 11 are transient
 * feedback and deliberately overwrite the startup cluster-size warning,
 * which has already been seen by then.
 */
#define LINE_STATE        9
#define LINE_ROTATE       10
#define LINE_WARN         11
/* Bottom line. GetDisplayLine() caps at 144, so 12 is as low as it goes. */
#define LINE_PROMPT       12

/* At boot the scan starts from the name held in flash, which is the file that
   was in use last time. Stepping past it exactly once is the healthy case, so
   only more than that means the card is carrying files we didn't put there. */
#define BOOT_EXPECTED_INCREMENTS 1

static AppState_t          state            = APP_SILENT_LOGGING;
static const SystemMode_t *sysMode          = NULL;

/* Unclean card. Blocks resuming — the logger stays parked in paused. */
static bool                cardLockout      = false;
/* Index of the file currently open. */
static uint32_t            currentIndex     = 0;
/* Where a retry resumes after an aborted scan. 0 means "start from flash". */
static uint32_t            retryIndex       = 0;
/* Kept so the logging screen can be redrawn after the menu has repurposed the
   panel — the menu occupies the lines the filename normally lives on. */
static char                currentFilename[LOGINDEX_MAX_LEN] = {0};

/*
 * Idle power-down.
 *
 * The logger sits on a permanently powered bus, so an hour's ride to a meeting
 * point followed by half an hour parked leaves it fully awake on a dead bus,
 * draining the bike. A flat battery is bump-startable but not something to
 * design in. The 5V-to-3.3V regulator on v1 is linear, so input current tracks
 * output — every milliamp saved is saved off the 5V rail, not the 3.3V one.
 *
 * Deliberately shallow — backlight and file handle, not STOP mode. No clock
 * reconfiguration, nothing to restore, no wake frame lost.
 *
 * Screen and log file are SEPARATE concerns with separate timeouts. The screen
 * is presentation and answers to buttons as well as the bus; the log file is
 * data and answers only to the bus — pressing buttons on a dead bus doesn't
 * mean there's anything to record.
 *
 * All three are destined to be settings.
 */
#define SCREEN_IDLE_MS        (2u * 60u * 1000u)
#define LOG_IDLE_MS           (3u * 60u * 1000u)

/* PWM compare for the idle backlight. 0 is off; ~200 is dim but still readable
   at a glance, which under a seat is arguably the better default. */
#define BACKLIGHT_IDLE        0
#define BACKLIGHT_ON          999

/*
 * LED_3 reports the LOGGING state, not the screen.
 *
 *   solid       - logging, file open
 *   slow blip   - logging sleep: bus quiet, file closed
 *
 * Deliberately NOT tied to screen sleep. The two phases happen at different
 * timeouts and mean different things — the backlight going off says nothing
 * about whether capture has stopped, and from three feet away this is the only
 * thing that tells you which state you're actually in.
 *
 * The blip is brief and dim: 50 ms in 3000 is under 2% duty, so it reads as
 * alive in the dark under a seat while costing next to nothing.
 *
 * Costs no extra timer. __WFI() is not a deep sleep — SysTick still runs at
 * 1 kHz, so the main loop already executes every millisecond.
 */
#define LED3_LOGGING_LEVEL    999
#define SLEEP_BLINK_PERIOD_MS 3000u
#define SLEEP_BLINK_ON_MS     50u
#define SLEEP_BLINK_LEVEL     120

static bool                screenAsleep     = false;
static uint16_t            led3Level        = LED3_LOGGING_LEVEL;
static bool                logIdleClosed    = false;
static uint32_t            lastButtonMs     = 0;

/* Defined further down with the rest of the idle handling, but AppMode_Init()
   needs it to set the initial state. */
static void Led3(uint16_t level);

// Writes a line, blanking it first so a shorter message fully overwrites a
// longer one. Pass NULL or "" to just clear.
static void Line(uint8_t line, const char *msg, uint16_t colour) {
	// 17 blanks. Panel is 128px wide, Font_7x10 starting at x=2 gives 17
	// clean columns — enough to wipe the longest string used here.
	ST7735_WriteString(2, GetDisplayLine(line), "                 ",
			Font_7x10, ST7735_BLACK, ST7735_BLACK);

	if (msg && msg[0]) {
		ST7735_WriteString(2, GetDisplayLine(line), msg,
				Font_7x10, colour, ST7735_BLACK);
	}
}

/*
 * The running state line, which says WHICH kind of logging.
 *
 * Two modes reach this line and they mean materially different things to the
 * bike: silent cannot affect it at all, active transmits. A bare "Logging"
 * covering both would be actively misleading.
 *
 * One helper rather than the ternary copied into three call sites — they are
 * far enough apart in the file that they would drift.
 *
 * Longest string is "Active Logging" at 14 characters. Line() blanks with
 * 17, the panel's usable width in Font_7x10.
 */
static void ShowLoggingState(void) {
	const char *text   = "Silent Logging";
	uint16_t    colour = ST7735_GREEN;

	/*
	 * A bike we cannot poll reads as Silent Logging, because that is exactly
	 * what it is doing: capturing, transmitting nothing.
	 *
	 * NOT IN STEP WITH THE CAN MODE LINE, and the divergence is deliberate.
	 * That line tracks DIP_1 alone — "can this thing transmit" — because the
	 * identification scan transmits on profiles that have no poll, so a
	 * bike-dependent SILENT there would be a false safety claim. This line
	 * answers a different question: "what is it doing right now", and with no
	 * poll the honest answer during logging really is nothing.
	 *
	 * OPEN QUESTION: "Silent" is doing double duty across the two lines,
	 * meaning "cannot transmit" on one and "is not transmitting" on the other.
	 * Defensible, but easy to misread as a failed DIP switch.
	 */
	if (sysMode != NULL && sysMode->can_active
	 && BikeConfig_SelectionSupportsPoll()) {
		/*
		 * Green, same as silent. Active logging is neither an error nor a
		 * warning — it is a normal operating mode, and a red running-state
		 * line would cry wolf on every ride.
		 *
		 * The boot mode line shows CAN: ACTIVE in red. That one is answering
		 * a different question — "can this thing transmit" — at the moment
		 * you are deciding whether to plug it in, and there the warning is
		 * earned.
		 */
		text   = "Active Logging";
		colour = ST7735_GREEN;
	}

	Line(LINE_STATE, text, colour);
}

void AppMode_Init(const SystemMode_t *mode, const LogIndexResult_t *bootResolve) {
	sysMode = mode;

	if (bootResolve && bootResolve->status == LOGINDEX_ABORTED) {
		// Card was already too dirty to place a file at boot. Come up paused
		// and refuse to log until it's sorted out.
		cardLockout = true;
		retryIndex  = bootResolve->nextIndex;

		state = APP_SILENT_PAUSED;
		CANLog_RequestPause();

		Line(LINE_STATE,  "Paused", ST7735_YELLOW);
		Line(LINE_WARN,   "Card not clean", ST7735_RED);
		// Retry is a menu action, not a bare button press. Say which button
		// opens the menu — this is the only way out without a laptop.
		Line(LINE_PROMPT, "PB2 menu>Rotate", ST7735_WHITE);
		return;
	}

	if (bootResolve) {
		currentIndex = bootResolve->resolvedIndex;
		LogIndex_GetFilename(currentIndex, currentFilename, sizeof(currentFilename));

		if (bootResolve->increments > BOOT_EXPECTED_INCREMENTS) {
			Line(LINE_WARN, "Card not clean", ST7735_ORANGE);
		}
	}

	state = APP_SILENT_LOGGING;

	/* Solid — logging. The boot lamp test already left it lit, so this just
	   makes the intent explicit and syncs led3Level with the hardware. */
	led3Level = 0;
	Led3(LED3_LOGGING_LEVEL);

	ShowLoggingState();
}

AppState_t AppMode_GetState(void) {
	return state;
}

static void EnterPaused(void) {
	// canlog stops accepting frames immediately. Nothing is synced and nothing
	// is marked pending — a part-filled chunk left in the ring is expendable.
	// canlog also takes over LED_2 from here.
	//
	// No display work: the menu repaints the whole panel immediately after, so
	// anything drawn here is thrown away.
	CANLog_RequestPause();

	state = APP_SILENT_PAUSED;
}

/*
 * Internal. The menu closes unconditionally; this is the application
 * deciding what state to come back to afterwards, which is not the menu's
 * business.
 */
static bool TryResume(void) {
	if (cardLockout) {
		// Nowhere clean to write. Stay paused rather than pretend to log.
		return false;
	}

	// The next frame simply appends to whatever is already in the ring.
	CANLog_Resume();

	state = APP_SILENT_LOGGING;

	return true;
}

/*
 * THE acquisition rule. Every path that needs a log file goes through here —
 * boot, menu rotate, idle wake. One implementation means there are not three
 * places that have to agree about what counts as reusable.
 *
 * Only the start index differs between them, and it collapses to one
 * expression:
 *
 *   retryIndex     - resuming a scan that aborted on a dirty card
 *   currentIndex+1 - we know where we are, step past it
 *   0              - we don't, so ask flash
 *
 * The last case is boot. Flash always names the file that was last opened, so
 * starting there means an empty file from an interrupted session gets REUSED
 * rather than skipped. That reuse is why the scan must not start at +1 when we
 * have no current index.
 *
 * State is updated here so every path stays consistent; interpreting the result
 * is the caller's job.
 */
typedef enum {
	/* Use whatever file is already open. Boot uses this: nothing is open,
	   currentIndex is 0, so the scan starts from flash. */
	KEEP_OPEN_FILE = 0,

	/* Close the open file and take the next one. The ring is flushed into the
	   file being closed first — its contents belong there — and the heads
	   reset only if a file was open (see EnsureLogFile). */
	FORCE_CLOSE_OPEN_FILE
} LogFileClose_t;

static LogIndexResult_t EnsureLogFile(LogFileClose_t closeOpenFile,
                                      char *filename, uint32_t buflen) {

	LogIndexResult_t r = { LOGINDEX_FOUND, 0, currentIndex, currentIndex + 1u };

	if (closeOpenFile == FORCE_CLOSE_OPEN_FILE) {
		/*
		 * Done HERE, not by the caller. Asking the caller to remember to close
		 * before asking for a new file is a rule that works right up until
		 * someone adds a fourth caller and forgets — and the failure is silent,
		 * because EnsureLogFile would just hand back the file already open and
		 * carry on writing to it.
		 */
		/*
		 * Flush BEFORE closing, then reset the heads.
		 *
		 * The ring contents belong to the file being closed, so they are
		 * written to it. Same consistency rule as the idle close: a file holds
		 * what was captured while it was open, with no footnote.
		 *
		 * Not about the value of the data. A rotation is a deliberate "I have
		 * enough", so the tail is outside the window of interest by definition.
		 *
		 * CANLog_DiscardPending() still matters, but its job here is the head
		 * reset rather than the discard — it puts both heads back to zero so
		 * the next file starts on an aligned, empty ring.
		 */
		/*
		 * ONLY RESET THE HEADS IF A FILE WAS ACTUALLY OPEN.
		 *
		 * With a file open, FlushRemainder() has just drained the ring into it,
		 * so the reset discards nothing and realigns the heads for the new file.
		 *
		 * With NO file open — the idle wake, where ServiceIdle() already closed
		 * the file and drained the ring — the flush is a no-op, and the ring now
		 * holds the frames that WOKE us: the first traffic of the new leg,
		 * captured by the RX ISR after the close. Resetting the heads would
		 * throw them away, which is real data loss.
		 *
		 * Nothing needs realigning in that case: DrainRing() only returns once
		 * the read head has caught the insert head, which with 48-byte records
		 * and 4096-byte chunks can only happen at offset 0. The new file simply
		 * starts with those frames, ahead of its header record.
		 */
		const bool wasOpen = SDWriter_IsOpen();

		Filter_FlushLatches();   /* latched frames land in THIS file */
		SDWriter_FlushRemainder();

		if (wasOpen) {
			CANLog_DiscardPending();
		}
		SDWriter_Close();
	}
	else if (SDWriter_IsOpen()) {
		strncpy(filename, currentFilename, buflen - 1u);
		filename[buflen - 1u] = '\0';
		return r;
	}

	uint32_t start = (retryIndex   != 0u) ? retryIndex
	               : (currentIndex != 0u) ? currentIndex + 1u
	               :                        0u;

	r = LogIndex_Resolve(filename, buflen, start, LOGINDEX_MAX_INCREMENTS);

	if (r.status == LOGINDEX_ABORTED) {
		cardLockout = true;
		retryIndex  = r.nextIndex;
		return r;
	}

	if (SDWriter_OpenLog(filename) != HAL_OK) {
		cardLockout = true;
		retryIndex  = r.nextIndex;
		r.status    = LOGINDEX_ABORTED;   /* caller only needs "it failed" */
		return r;
	}

	currentIndex = r.resolvedIndex;
	retryIndex   = 0;
	cardLockout  = false;

	/*
	 * A file is open, so we are by definition not idle-closed. Clearing it
	 * here matters for a menu Rotate while idle-closed: if it stayed set,
	 * when the bus came back ServiceIdle() would force ANOTHER rotation —
	 * padding the fresh header out to a ~12 KB junk file and burning a file
	 * number.
	 */
	logIdleClosed = false;

	strncpy(currentFilename, filename, sizeof(currentFilename) - 1);
	currentFilename[sizeof(currentFilename) - 1] = '\0';

	/*
	 * Per-file header, emitted here because this is the only place a log file
	 * is ever created — boot, rotation and the menu all come through it.
	 *
	 * Makes every file self-describing: firmware version, DIP state and the
	 * index, with no external notes. That matters once rotation has produced
	 * eighty files and two rides are being compared weeks apart. Same argument
	 * as the FAT timestamps.
	 *
	 * Goes into the ring rather than being written directly, so it lands in the
	 * stream in timestamp order like everything else. Thread context here —
	 * CANLog_EmitRecord() guards the push for exactly this caller.
	 */
	if (sysMode != NULL) {
		/*
		 * Bit 0 = CAN active, bit 1 = K-line, bit 2 = USB drive mode.
		 * Bit 3 is RESERVED and always zero; decoders must not assign it a
		 * meaning. Bits 4-7 are unused.
		 */
		uint8_t dipBits = (uint8_t)((sysMode->can_active         ? 0x01u : 0u)
		                          | (sysMode->kline_mode         ? 0x02u : 0u)  /* K-line file */
		                          | (sysMode->usb_drive_mode     ? 0x04u : 0u));

		CANPoll_EmitFileHeader(currentIndex, dipBits);
		Filter_OnFileOpened();   /* filter state + rule table into the new file */
	}

	return r;
}

LogIndexResult_t AppMode_OpenBootLog(const SystemMode_t *mode,
                                     char *filename, uint32_t buflen) {
	/*
	 * Stored here as well as in AppMode_Init(), because main.c cannot call
	 * AppMode_Init() until it has this function's result. Same pointer both
	 * times, so the later assignment is a harmless no-op — but without this one
	 * sysMode is still NULL when EnsureLogFile() goes to write the header, and
	 * the boot file loses it.
	 */
	sysMode = mode;

	/* Nothing is open yet, and currentIndex is still 0, so the scan starts from
	   flash — which is what lets an empty file left by an interrupted session
	   be reused rather than skipped. */
	return EnsureLogFile(KEEP_OPEN_FILE, filename, buflen);
}

void AppMode_RotateFile(void) {
	char filename[LOGINDEX_MAX_LEN] = {0};

	// NOT WHILE A SCAN IS RUNNING.
	//
	// Rotation closes the file and resets the ring. Mid-scan that would split
	// the results across two files and land the end-of-scan flush in the
	// wrong one — and scan records are the one class of data this whole
	// procedure exists to produce.
	//
	// "Rotate file" sits one row below "Advanced" in the same menu, so a
	// single slip could trigger it mid-scan.
	//
	// Refused rather than queued: the user wants a clean file for the NEXT scan,
	// and a rotation that silently happens later is worse than one that says no.
	if (CANDiag_IsRunning()) {
		Menu_SetResponse("Scan running", ST7735_RED);
		return;
	}

	// Nothing was captured into the current file, so rotating would only
	// strand a 0-byte file. Warn and wait for a second press — an empty file
	// is a legitimate outcome once CAN filtering exists, so this is a
	// confirmation, not a refusal.
	//
	// Reporting goes through Menu_SetResponse, not Line(). Rotation is reached
	// only from the menu, and the menu owns the panel — writing to the
	// logging lines would land on top of the item list.
	//
	// Abandoning an empty file is usually a fumble, so it asks first, with a
	// visible Cancel/Confirm rather than a hidden two-press arming.
	// Menu_ActionIsConfirmed() is how we tell "user chose rotate" from "user
	// confirmed rotate" — without it the confirmation would dispatch straight
	// back into this check and recurse.
	if (!Menu_ActionIsConfirmed()
	 && SDWriter_IsOpen()
	 && SDWriter_CurrentSize() == 0) {

		Menu_RequestRotateEmpty();
		return;
	}

	// Closes the current file (flushing the ring's tail into it first) and
	// opens the next one. See EnsureLogFile().
	LogIndexResult_t r = EnsureLogFile(FORCE_CLOSE_OPEN_FILE, filename, sizeof(filename));

	if (r.status == LOGINDEX_ABORTED) {
		// No file open now, and process_sd_log_flushes() no-ops while that's
		// true. Locked out until power cycle or a successful retry. Selecting
		// Rotate again resumes the scan from where it stopped rather than
		// retrying the same names, so repeated presses walk up the card.
		Menu_SetResponse("Unclean-retry", ST7735_RED);
		return;
	}

	if (r.increments > 0) {
		Menu_SetResponse("OK-card dirty", ST7735_ORANGE);
	} else {
		Menu_SetResponse(filename, ST7735_GREEN);
	}
}

/*
 * Full-screen card summary.
 *
 * Template for any menu action that needs more room than the response line:
 * paint whatever you like, then call Menu_TakeOverScreen(). The menu stops
 * treating buttons as navigation and the next press of either one repaints it
 * exactly as it was.
 */
const char *AppMode_CurrentFilename(void) {
	return currentFilename;
}

void AppMode_ShowCardStats(void) {
	char line[24];

	ST7735_FillScreen(ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(0), "CARD STATS", Font_7x10,
			ST7735_CYAN, ST7735_BLACK);

	/*
	 * f_getfree() walks the FAT when the free-cluster count in FSInfo isn't
	 * trusted, which on this card is most of the time. That's ~7.7 MB read at
	 * SD speed rather than USB speed, so a fraction of a second — noticeable
	 * but acceptable for something you asked for. It is NOT acceptable on the
	 * logging path, which is why this is a menu action and not a status line.
	 */
	DWORD   freeClusters = 0;
	FATFS  *fs           = NULL;
	uint8_t row          = 2;

	if (f_getfree("", &freeClusters, &fs) == FR_OK && fs != NULL) {
		/* Cluster count is (n_fatent - 2): the first two FAT entries are
		   reserved and never describe real clusters. */
		uint32_t clusterKB  = (uint32_t)fs->csize / 2u;           /* 512B sectors */
		uint32_t totalMB    = (uint32_t)(((uint64_t)(fs->n_fatent - 2u) * fs->csize) / 2048u);
		uint32_t freeMB     = (uint32_t)(((uint64_t)freeClusters * fs->csize) / 2048u);
		uint32_t usedMB     = totalMB - freeMB;
		uint32_t usedPct    = (totalMB > 0u) ? (uint32_t)(((uint64_t)usedMB * 100u) / totalMB) : 0u;

		snprintf(line, sizeof(line), "Size %luMB", (unsigned long)totalMB);
		ST7735_WriteString(5, GetDisplayLine(row++), line, Font_7x10, ST7735_WHITE, ST7735_BLACK);

		snprintf(line, sizeof(line), "Used %luMB", (unsigned long)usedMB);
		ST7735_WriteString(5, GetDisplayLine(row++), line, Font_7x10, ST7735_WHITE, ST7735_BLACK);

		snprintf(line, sizeof(line), "Free %luMB", (unsigned long)freeMB);
		ST7735_WriteString(5, GetDisplayLine(row++), line, Font_7x10, ST7735_GREEN, ST7735_BLACK);

		snprintf(line, sizeof(line), "Used %lu%%", (unsigned long)usedPct);
		ST7735_WriteString(5, GetDisplayLine(row++), line, Font_7x10, ST7735_WHITE, ST7735_BLACK);

		row++;

		/* Cluster size is here because it's load-bearing — 16 KB is what
		   stopped the SD overruns, and a reformat that quietly changes it is
		   the kind of thing worth being able to check in the field. */
		snprintf(line, sizeof(line), "Cluster %luKB", (unsigned long)clusterKB);
		ST7735_WriteString(5, GetDisplayLine(row++), line, Font_7x10,
				(clusterKB > 16u) ? ST7735_RED : ST7735_WHITE, ST7735_BLACK);
	}
	else {
		ST7735_WriteString(5, GetDisplayLine(row++), "Read failed", Font_7x10,
				ST7735_RED, ST7735_BLACK);
		row++;
	}

	row++;

	/* Current file, and the index the synthesised clock is derived from. */
	snprintf(line, sizeof(line), "File %s", currentFilename);
	ST7735_WriteString(5, GetDisplayLine(row++), line, Font_7x10, ST7735_YELLOW, ST7735_BLACK);

	ST7735_WriteString(5, GetDisplayLine(12), "Any key = back", Font_7x10,
			ST7735_WHITE, ST7735_BLACK);

	Menu_TakeOverScreen();
}

static void Backlight(bool on) {
	// BL_SW, PE5 -> TIM9 CH1. Already PWM, so "dim" costs nothing more than
	// "off" — it's the compare value, not a different mechanism.
	__HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1,
			on ? BACKLIGHT_ON : BACKLIGHT_IDLE);
}

// LED_3 is PD13 -> TIM4 CH2. appmode owns this one; canlog owns LED_1 and
// LED_2. Still one writer per compare register.
static void Led3(uint16_t level) {
	if (level == led3Level) return;      /* nothing to say, don't write */

	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, level);
	led3Level = level;
}

/*
 * Evaluated every loop. Two tick subtractions.
 *
 * Screen and log file are handled independently and neither is edge-triggered.
 *
 * Keying the file off an idle-exit EDGE and asking which input caused the wake
 * would have a hole: a button press with a dead bus clears the idle state, so
 * when the bus comes back minutes later there is no transition left to fire
 * and the file is never reopened. Following bus STATE rather than a wake event
 * has no such hole.
 */
static void ServiceIdle(bool buttonPressed) {
	uint32_t now = HAL_GetTick();

	if (buttonPressed) {
		lastButtonMs = now;
	}

	const uint32_t busQuietMs    = CANLog_MsSinceLastFrame();
	const uint32_t buttonQuietMs = now - lastButtonMs;

	/* ---- screen: answers to both the bus and the buttons ---- */

	const bool shouldSleep = (busQuietMs    >= SCREEN_IDLE_MS)
	                      && (buttonQuietMs >= SCREEN_IDLE_MS);

	if (shouldSleep != screenAsleep) {
		screenAsleep = shouldSleep;
		Backlight(!screenAsleep);
	}

	/* ---- LED_3: which sleep phase, if any ---- */

	/*
	 * Keyed off the STATE, not off whether a file happened to be closed.
	 *
	 * Those differ: an empty file is deliberately left open at idle, so on a
	 * bench with no bus at all the logger enters logging-sleep and never closes
	 * anything. Reporting the file handle instead of the state would leave the
	 * LED solid forever and the phase invisible exactly where you'd most want
	 * to watch it.
	 */
	const bool logIdle = (busQuietMs >= LOG_IDLE_MS);

	if (logIdle) {
		/*
		 * Phase from absolute ticks rather than a running countdown, so it
		 * can't drift if the loop is held up — an f_sync() blocking for 120 ms
		 * makes one blip land late, not every one after it shift.
		 */
		Led3(((now % SLEEP_BLINK_PERIOD_MS) < SLEEP_BLINK_ON_MS)
				? SLEEP_BLINK_LEVEL : 0);
	}
	else {
		Led3(LED3_LOGGING_LEVEL);
	}

	/* ---- log file: answers to the bus alone ---- */

	/* Menu owns the file while it's open — pulling it out from under Rotate
	   and Resume would leave both operating on nothing. */
	if (Menu_IsActive()) {
		return;
	}

	if (!logIdleClosed) {
		/*
		 * An EMPTY file is left open. There's nothing to protect, and closing
		 * it would strand it: the reopen starts its scan at currentIndex + 1,
		 * so it would step straight over the empty file rather than reusing it.
		 *
		 * Whatever sits below BUFFER_SIZE in a non-empty one is lost, same as a
		 * pause. After minutes of silence everything above the flush threshold
		 * went to the card long ago.
		 */
		if (logIdle
		 && SDWriter_IsOpen()
		 && (SDWriter_CurrentSize() > 0u)) {

			/*
			 * Empty the ring before closing, so a file contains everything that
			 * was captured while it was open.
			 *
			 * NOT for data retention — the tail here is trailing traffic from a
			 * bus that has already gone quiet for three minutes, which is
			 * genuinely outside any capture window worth having. It is for
			 * CONSISTENCY: "this file holds what was logged into it" is a rule
			 * with no exceptions, rather than one with a footnote about up to
			 * 85 records that happened to still be in RAM.
			 */
			Filter_FlushLatches();   /* latched frames land in THIS file */
			SDWriter_FlushRemainder();

			SDWriter_Close();
			logIdleClosed = true;
		}
	}
	else if (!logIdle) {
		/* Bus is back. Each leg of the ride becomes its own closed file, which
		   is the data-integrity half of this rather than the power half. */
		char filename[LOGINDEX_MAX_LEN] = {0};

		logIdleClosed = false;

		/* Force the close even though idle already shut the file: the ring may
		   still hold a few records from the previous leg, and those belong to
		   the file that was closed, not the one about to open. */
		if (EnsureLogFile(FORCE_CLOSE_OPEN_FILE, filename, sizeof(filename)).status
		        != LOGINDEX_ABORTED) {
			Display_ShowLogging(sysMode, currentFilename);
			ShowLoggingState();
		} else {
			/*
			 * ACTUALLY pause, not just say so. Drawing "Paused" while leaving
			 * the state as logging would let the ISR keep filling a ring
			 * nothing drains (overruns climbing) while the screen lies. Same
			 * handling as a dirty card at boot.
			 */
			EnterPaused();
			Line(LINE_STATE,  "Paused", ST7735_YELLOW);
			Line(LINE_WARN,   "Card not clean", ST7735_RED);
			Line(LINE_PROMPT, "PB2 menu>Rotate", ST7735_WHITE);
		}
	}
}

/*
 * Paint scan progress, from the main loop.
 *
 * The sequencer runs on TIM6 and must never touch the ST7735 — SPI writes in an
 * interrupt would stall the RX path behind the display. It sets a dirty flag
 * instead and this drains it.
 *
 * Uses the menu's own response and item lines, so it overwrites the Simple /
 * Advanced rows in place rather than taking the screen over. The menu is still
 * live underneath: the scan can be abandoned by walking out of it.
 */
static void ServiceDiagProgress(void) {

	if (!CANDiag_TakeDirty()) {
		return;
	}

	/*
	 * Flush the moment the scan finishes.
	 *
	 * A scan produces maybe 150 records — well under the 4096-byte chunk the
	 * SD writer needs — and it is deliberately the LAST thing that happens. On a
	 * broadcasting bus ordinary traffic would eventually push the tail out, but
	 * on a non-broadcasting one nothing follows and the entire result dies in
	 * RAM at power-off.
	 *
	 * THE ONE CALLER WHERE THE DATA IS THE POINT. The other two — rotation and
	 * the idle close — flush for consistency, because their tails are trailing
	 * traffic outside any window worth keeping. Here the tail IS the result.
	 *
	 * A scan is reached from the menu and the menu pauses, so the insert head is
	 * stationary — comfortably stronger than the precondition
	 * SDWriter_FlushRemainder() actually needs.
	 *
	 * Runs on the DONE edge only — TakeDirty() has already cleared the flag, so
	 * this cannot repeat while the finished screen sits there.
	 */
	if (CANDiag_GetPhase() == CANDIAG_DONE) {
		Filter_FlushLatches();   /* latched frames land in THIS file */
		SDWriter_FlushRemainder();
	}

	/*
	 * 32, not 24: three uint16_t counters are five digits each worst case, so
	 * "Ok65535 Nrc65535 To65535" needs 25 bytes with the null. snprintf would
	 * only truncate, but GCC's format-truncation warning is right and worth
	 * honouring rather than sizing to the common case.
	 *
	 * The formats below are what actually matter though. The panel is 17
	 * columns, so both lines clip on screen long before the buffer is anywhere
	 * near full. Kept short enough to read at realistic counts — a Simple scan
	 * is around 40 requests, Advanced around 150 — and allowed to clip beyond
	 * that rather than padded out to a worst case nobody will see.
	 */
	char line[32];

	/*
	 * A refusal says WHY, and nothing overwrites it.
	 *
	 * Menu_Execute() sets the reason — "Silent mode", "Profile n/a". Without
	 * this branch, this function would run a tick later and replace it with
	 * the phase name, "Refused" — the one word the user already knew — and
	 * the counter lines would print "M1/0  Rq0" for a scan that never started.
	 *
	 * The point of CANDiag_GetRefusal() is to turn a refusal into something
	 * actionable; the progress display must not undo it.
	 */
	if (CANDiag_GetPhase() == CANDIAG_REFUSED) {
		Menu_SetResponse(CANDiag_GetRefusal(), ST7735_RED);
		Line(LINE_ROTATE, NULL, ST7735_WHITE);
		Line(LINE_WARN,   NULL, ST7735_WHITE);
		return;
	}

	Menu_SetResponse(CANDiag_GetPhaseName(), ST7735_CYAN);

	/*
	 * Two numbers, because they answer different questions. Requests sent says
	 * the sequencer is alive; answered-versus-refused says whether the bus is
	 * talking back. A sweep is SUPPOSED to be mostly refusals — that is how the
	 * supported set gets mapped — so a high refusal count is a result, not a
	 * fault, and the display should not colour it like one.
	 */
	/*
	 * P is the pending count, and it is on THIS line deliberately.
	 *
	 * Rq says the sequencer is issuing requests; P says it is waiting on one it
	 * has already issued. Together they are the liveness pair — if neither has
	 * moved, something is actually wrong.
	 *
	 * Without it the CVN read paints an identical screen for 19.8 seconds and
	 * the only honest reading is "hung". P ticks every four seconds throughout.
	 */
	snprintf(line, sizeof(line), "M%u/%u Rq%u P%u",
	         (unsigned)(CANDiag_GetModuleIndex() + 1u),
	         (unsigned)CANDiag_GetModuleCount(),
	         (unsigned)CANDiag_GetRequestCount(),
	         (unsigned)CANDiag_GetPendingCount());
	Line(LINE_ROTATE, line, ST7735_WHITE);

	snprintf(line, sizeof(line), "Ok%u Nr%u To%u",
	         (unsigned)CANDiag_GetAnsweredCount(),
	         (unsigned)CANDiag_GetRefusedCount(),
	         (unsigned)CANDiag_GetTimeoutCount());
	Line(LINE_WARN, line, ST7735_WHITE);
}

void AppMode_Process(void) {
	uint32_t held_ms;

	/* Before the button handling, so a press that closes the menu still leaves
	   the final numbers painted rather than a stale mid-scan snapshot. */
	ServiceDiagProgress();

	/*
	 * A press on a dark screen buys light and nothing else — in either mode.
	 * Acting on a menu you can't see is how a file gets rotated by accident,
	 * and a wake press shouldn't pause a run either.
	 */
	bool wakePress = screenAsleep;

	if (Menu_IsActive()) {
		bool pressed = false;

		// PB2 selects, PB3 cycles. Pause is implied by the menu being open.
		if (Buttons_TakeEvent(BTN_PB2, &held_ms)) {
			pressed = true;

			if (!wakePress) {
				Menu_Select();

				if (!Menu_IsActive()) {
					/*
					 * Menu closed. This is where the application reacts to
					 * whatever happened in there — currently just deciding
					 * whether it can resume, later also applying any settings
					 * that were changed.
					 *
					 * The menu owned the whole panel, so the logging view gets
					 * rebuilt from scratch either way.
					 */
					bool resumed = TryResume();

					Display_ShowLogging(sysMode, currentFilename);

					if (resumed) {
						ShowLoggingState();
					} else {
						Line(LINE_STATE,  "Paused", ST7735_YELLOW);
						Line(LINE_WARN,   "Card not clean", ST7735_RED);
						Line(LINE_PROMPT, "PB2 menu>Rotate", ST7735_WHITE);
					}
				}
			}
		}

		if (Buttons_TakeEvent(BTN_PB3, &held_ms)) {
			pressed = true;

			if (!wakePress) {
				Menu_Cycle();
			}
		}

		/* Backlight still times out with the menu open — someone may have
		   walked away mid-menu. The file is left alone while the menu owns it. */
		ServiceIdle(pressed);
		return;
	}

	// Logging.
	bool pressed = false;

	if (Buttons_TakeEvent(BTN_PB2, &held_ms)) {
		pressed = true;

		if (!wakePress) {
			EnterPaused();
			Menu_Enter();
		}
	}

	if (Buttons_TakeEvent(BTN_PB3, &held_ms)) {
		pressed = true;

		if (!wakePress) {
			CANLog_InsertMarker();
		}
	}

	ServiceIdle(pressed);

	// No paused blink here. A main-loop toggle would only restate what the
	// display already says. LED_2 is driven from the RX ISR on discarded
	// frames, so it reports something the screen can't: the bus is still live
	// and we're binning it.
}

/* ------------------------------------------------------------------ */
/* Log file numbering                                                  */
/* ------------------------------------------------------------------ */

/*
 * The case these exist for is a change of LOGGER, not a change of card.
 *
 * A replacement unit has blank flash, so it would begin numbering at 0001 —
 * but the numbering is meant to carry on from where the old unit stopped, and
 * if the earlier files have been moved off the card nothing on the card can
 * imply it either. Neither the stored name nor the resolver has an answer;
 * the number has to come from the user.
 */

void AppMode_ApplyFileNumber(uint32_t index) {

	/*
	 * CLOSE THE LOG FIRST. The menu is only reachable from a paused state, but
	 * paused is not flushed — SDWriter still has the file open and the ring
	 * still holds records that belong to it.
	 *
	 * Same order as a rotation, and for the same reason stated there: a file
	 * holds what was captured while it was open, with no footnote. Halting
	 * without this would silently drop the tail of the last file every time
	 * someone changed the numbering.
	 */
	if (SDWriter_IsOpen()) {
		Filter_FlushLatches();   /* latched frames land in THIS file */
		SDWriter_FlushRemainder();
		CANLog_DiscardPending();
		SDWriter_Close();
	}

	bool ok;

	if (index == 0u) {
		LogIndex_ClearStored();
		ok = true;
	} else {
		ok = (LogIndex_StoreIndex(index) == HAL_OK);
	}

	/* ---- say what happened, then stop ---- */

	char line[24];

	ST7735_FillScreen(ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(0), "FILE NUMBER", Font_7x10,
			ST7735_CYAN, ST7735_BLACK);

	if (!ok) {
		/* Only reachable with an index outside 1..9999, which the editor
		   clamps and the Use row cannot produce. Reported rather than
		   swallowed because reaching it means a caller is wrong. */
		ST7735_WriteString(5, GetDisplayLine(2), "Bad index", Font_7x10,
				ST7735_RED, ST7735_BLACK);
	} else if (index == 0u) {
		ST7735_WriteString(5, GetDisplayLine(2), "Reset to 0001", Font_7x10,
				ST7735_YELLOW, ST7735_BLACK);
	} else {
		snprintf(line, sizeof(line), "Next: %04lu", (unsigned long)index);
		ST7735_WriteString(5, GetDisplayLine(2), line, Font_7x10,
				ST7735_GREEN, ST7735_BLACK);
	}

	ST7735_WriteString(5, GetDisplayLine(4), "Log closed.", Font_7x10,
			ST7735_WHITE, ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(6), "Power cycle to", Font_7x10,
			ST7735_YELLOW, ST7735_BLACK);
	ST7735_WriteString(5, GetDisplayLine(7), "apply.", Font_7x10,
			ST7735_YELLOW, ST7735_BLACK);

	/*
	 * Interrupts off before the spin.
	 *
	 * Without this the TIM6 tick keeps driving the poll and CAN keeps
	 * acknowledging frames — so a logger sitting on a screen that says the
	 * session is over would still be transmitting at the bike, indefinitely,
	 * with nobody watching. The display writes above are blocking SPI and have
	 * completed by the time we get here.
	 *
	 * No watchdog is enabled on this build (HAL_IWDG_MODULE_ENABLED is off),
	 * so nothing will reset out of this. Power cycle is the only exit, which
	 * is the point.
	 */
	__disable_irq();

	for (;;) { }
}

void AppMode_SetFileNumber(uint32_t seed) {

	uint32_t value = (seed == 0u) ? 1u : seed;

	if (value > 9999u) { value = 9999u; }

	/*
	 * Two buttons, and deliberately the SAME TWO MEANINGS they have in the
	 * menu: PB3 advances, PB2 selects. Nothing new to learn and nothing new to
	 * remember, which matters for something used once a year.
	 *
	 * A long PB3 steps by 100. Buttons_TakeEvent() already reports how long
	 * the press was, so this costs a comparison — and without it, moving from
	 * 0001 to 0108 is 107 presses, which is the kind of friction that means
	 * the feature never gets used.
	 */
	/*
	 * Two screens: editing, then a three-way choice.
	 *
	 * THE THIRD OPTION IS THE IMPORTANT ONE. With only Save and "back to
	 * editing", the only ways out of the screen would be committing or a
	 * power cycle — the editor would trap you. Abandoning must be possible;
	 * it is the whole reason a confirm step exists.
	 *
	 * So the confirm screen is a tiny menu, cycled by PB3 and selected by PB2,
	 * exactly like every other menu in this firmware. No new grammar.
	 */
	enum { CH_SAVE = 0, CH_EDIT, CH_DISCARD, CH_COUNT };

	static const char *choiceText[CH_COUNT] = {
		"SAVE + restart",
		"Keep editing",
		"Discard",
	};

	bool     committing = false;   /* false = editing, true = confirm screen */
	uint8_t  choice     = CH_SAVE;
	uint32_t shown      = 0;       /* what is currently painted, 0 = nothing */
	bool     repaint    = true;

	for (;;) {

		if (repaint || shown != value) {

			char line[24];

			ST7735_FillScreen(ST7735_BLACK);
			ST7735_WriteString(5, GetDisplayLine(0), "SET FILE NUM", Font_7x10,
					ST7735_CYAN, ST7735_BLACK);

			snprintf(line, sizeof(line), "%04lu.DCAN", (unsigned long)value);
			ST7735_WriteString(5, GetDisplayLine(2), line, Font_7x10,
					ST7735_GREEN, ST7735_BLACK);

			if (committing) {
				for (uint8_t i = 0; i < CH_COUNT; i++) {
					snprintf(line, sizeof(line), "%c%s",
					         (i == choice) ? '>' : ' ', choiceText[i]);
					ST7735_WriteString(5, GetDisplayLine((uint8_t)(4u + i)), line,
							Font_7x10,
							(i == choice) ? ST7735_YELLOW : ST7735_WHITE,
							ST7735_BLACK);
				}
				ST7735_WriteString(5, GetDisplayLine(9), "Save ends run", Font_7x10,
						ST7735_ORANGE, ST7735_BLACK);
			} else {
				ST7735_WriteString(5, GetDisplayLine(5), "PB3 tap  +1", Font_7x10,
						ST7735_WHITE, ST7735_BLACK);
				ST7735_WriteString(5, GetDisplayLine(6), "PB3 1sec +100", Font_7x10,
						ST7735_WHITE, ST7735_BLACK);
				ST7735_WriteString(5, GetDisplayLine(7), "PB2 = done", Font_7x10,
						ST7735_WHITE, ST7735_BLACK);
			}

			shown   = value;
			repaint = false;
		}

		/*
		 * Polled here rather than returning to the main loop.
		 *
		 * This screen owns the buttons while it is up, which is why it is a
		 * loop and not a state in AppMode_Process(). Capture is paused and the
		 * file is still open and untouched, so nothing is being missed by
		 * sitting here — and the alternative, threading an editor mode through
		 * the main state machine, is a lot of machinery for a screen used
		 * roughly never.
		 */
		Buttons_Poll();

		uint32_t held = 0;

		if (Buttons_TakeEvent(BTN_PB3, &held)) {

			if (committing) {
				/* Cycle the choice, wrapping — Menu_Cycle()'s behaviour, so
				   the hand already knows it. */
				choice  = (uint8_t)((choice + 1u) % CH_COUNT);
				repaint = true;
			} else {
				/*
				 * 1000 ms, and the margin matters.
				 *
				 * Buttons_Poll() does not even look at a button until
				 * BTN_SETTLE_MS (450 ms) has passed, and the event fires on
				 * RELEASE carrying the full press duration — so the shortest
				 * possible tap still reports ~450 ms. A threshold near that
				 * floor would turn an ordinary press into +100 whenever a
				 * thumb lingered.
				 *
				 * Consequence worth knowing while using it: because the event
				 * is on release, there is no feedback mid-hold. The number
				 * jumps by 100 when you let go, not while you are holding.
				 */
				const uint32_t step = (held >= 1000u) ? 100u : 1u;

				value += step;

				/*
				 * Wrap rather than clamp. Clamping at 9999 strands you at the
				 * top with no way back except power cycling, since there is no
				 * decrement button; wrapping means overshooting costs another
				 * lap rather than the session.
				 */
				if (value > 9999u) { value = 1u; }
			}
		}

		if (Buttons_TakeEvent(BTN_PB2, &held)) {

			if (!committing) {
				committing = true;
				choice     = CH_SAVE;
				repaint    = true;
				continue;
			}

			switch (choice) {

			case CH_SAVE:
				AppMode_ApplyFileNumber(value);   /* never returns */
				break;

			case CH_EDIT:
				committing = false;
				repaint    = true;
				break;

			case CH_DISCARD:
			default:
				/*
				 * Out, changing nothing. Flash was never written — the store
				 * happens inside AppMode_ApplyFileNumber() and nowhere else,
				 * so abandoning really is free and the session carries on
				 * with the file it already had open.
				 *
				 * Menu_TakeOverScreen() hands the panel back the way Card
				 * stats does: the menu is not redrawn now, but the next press
				 * of either button restores it exactly as it was, same cursor
				 * and same scroll position.
				 */
				Menu_TakeOverScreen();
				return;
			}
		}
	}
}
