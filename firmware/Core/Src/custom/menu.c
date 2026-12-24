// menu.c — navigation and drawing. What the actions MEAN is the switch at the
// bottom; what the menu LOOKS like is the tables at the top.
#include "menu.h"
#include "appmode.h"
#include "display.h"
#include "bikeconfig.h"
#include "candiag.h"
#include "logindex.h"   /* LogIndex_ScanCard, for the file-number submenu */
#include "filter.h"     /* frame filter submenu */
#include "st7735.h"
#include "fonts.h"
#include <stdio.h>

/* ST7735_ORANGE comes from display.h, included above — one definition shared
   by every screen module rather than a copy in each. */

/*
 * Screen layout while the menu is up. The logging screen is fully repurposed
 * and restored on exit — squeezing the menu around the logging lines would
 * leave both cramped.
 */
#define MENU_LINE_STATUS    0    /* PAUSED */
#define MENU_LINE_NAME      1    /* which menu you're in */
#define MENU_LINE_FIRST     3    /* first item slot */
#define MENU_VISIBLE        5    /* item slots */
#define MENU_LINE_CONTEXT   8    /* optional per-menu context, above the response */
#define MENU_LINE_RESPONSE  9

/* Panel is 128px, Font_7x10 from x=5 gives 17 columns. Two are spent on the
   cursor marker, so labels want to stay inside 15. */
#define MENU_BLANK          "                 "

/* ------------------------------------------------------------------------ */
/* The menu, as a picture of itself.                                         */
/*                                                                           */
/* Item 0 is always the exit. Read top to bottom and you have the whole       */
/* structure, in the order it appears on screen.                             */
/* ------------------------------------------------------------------------ */

/* Forward declarations so the item tables can point at submenus defined below.
   Tentative definitions — the initialised ones further down complete them. */
static Menu_t menuRoot;
static Menu_t menuI2c;
static Menu_t menuBike;
static Menu_t menuSerial;
static Menu_t menuDiag;
static Menu_t menuFileNum;
static Menu_t menuFilter;
static Menu_t menuFilterList;

static void Menu_BuildDiagContext(void);

/*
 * I2C, Bike type and Serial sit at the root deliberately, for now.
 *
 * They belong under a Settings submenu eventually — but six items in five slots
 * is what exercises the viewport scroll, and collapsing them early would take
 * the root down to four and stop testing that path.
 *
 * When they do move: one new Menu_t, three rows relocated into it, one new row
 * here pointing at it. No navigation code changes.
 */
static const MenuItem_t itemsRoot[] = {
	{ "Resume",      MENU_ACT_EXIT,        NULL        },
	{ "Rotate file", MENU_ACT_ROTATE_FILE, NULL        },
	{ "Bike type",   MENU_ACT_NONE,        &menuBike   },
	{ "Filter",      MENU_ACT_NONE,        &menuFilter },
	{ "Diagnostic",  MENU_ACT_NONE,        &menuDiag   },
	{ "Card stats",  MENU_ACT_CARD_STATS,  NULL        },
	{ "File number", MENU_ACT_NONE,        &menuFileNum },
	{ "I2C",         MENU_ACT_NONE,        &menuI2c    },
	{ "Serial",      MENU_ACT_NONE,        &menuSerial },
};

/*
 * Diagnostic scan. Both entries are READ-ONLY procedures — nothing here
 * writes, resets, actuates, clears or flashes, and the transmit whitelist in
 * CANPoll_Send() enforces that rather than relying on these tables being
 * right.
 *
 * Simple is OBD-II only: Mode 01 supported-PID bitmaps and Mode 09 vehicle
 * information. Legislated, universally answered, and it needs no diagnostic
 * session at all.
 *
 * Advanced is everything Simple does plus UDS — session control where a read
 * is refused, and Mode 0x22 identifier reads. It can change a module's session
 * state, which is why it is a separate row rather than a flag on the first.
 */
/*
 * "Rotate file" is deliberately duplicated from the root menu.
 *
 * A scan is bracketed by a rotation at each end — a clean file in, a closed
 * file out — and doing that from the root would mean backing out of Diagnostic,
 * rotating, and descending again, twice per scan. The row is one table entry
 * and it dispatches the identical action; nothing about rotation is duplicated
 * except the way in.
 *
 * Second, matching the root menu's Resume / Rotate file ordering, so the
 * position is where the hand already expects it.
 */
static const MenuItem_t itemsDiag[] = {
	{ "Exit",        MENU_ACT_EXIT,          NULL },
	{ "Rotate file", MENU_ACT_ROTATE_FILE,   NULL },
	{ "Simple",      MENU_ACT_DIAG_SIMPLE,   NULL },
	{ "Advanced",    MENU_ACT_DIAG_ADVANCED, NULL },
};

static const MenuItem_t itemsI2c[] = {
	{ "Exit",           MENU_ACT_EXIT,     NULL },
	{ "I2C No Action",  MENU_ACT_I2C_NOP,  NULL },
	{ "Save I2C",       MENU_ACT_I2C_SAVE, NULL },
};

/*
 * The ONLY table here that is not const, because it is the only one built
 * rather than written.
 *
 * Bike profiles already exist as a table in bikeconfig.c. Hand-writing them
 * here as well means two lists that drift — a profile added to one and
 * forgotten in the other is silent, and the symptom is a menu row that does
 * nothing or a profile nobody can select. Generated from the single source
 * instead, at Menu_Enter(), so adding a profile is one edit in bikeconfig.c.
 *
 * Exit + every profile + Save. Sized from BIKE_ID_COUNT, so it cannot overflow
 * when profiles are added.
 *
 * Selecting and saving are separate rows on purpose. A selection takes effect
 * immediately and live — the poll notices on its next tick, abandons anything
 * in flight and re-arms against the new profile. Save is what commits it to
 * flash for next boot. Trying a profile out should not write to the
 * chip, and the convention across every config submenu is that leaving never
 * implies committing.
 */
static MenuItem_t itemsBike[BIKE_ID_COUNT + 2];

/* Backing store for the Auto row when it has resolved. MenuItem_t.label is a
   pointer, so the composed string has to outlive the build call. */
static char autoLabel[16];

/* Backing store for the diagnostic menu context line, same reason. */
static char diagContext[20];

/*
 * File numbering submenu. Built at Menu_Enter() like the bike list, because
 * its middle row names an actual number read off the card and a stale one
 * would be worse than none — you would be told to continue at a value that
 * was true last time the menu opened.
 *
 * Four rows, fixed: Exit, Use NNNN, Set manually, Reset to 0001. Not a
 * computed capacity like itemsBike, but built the same way so the label
 * strings can be composed.
 */
static MenuItem_t itemsFileNum[4];

/*
 * Frame filter. The fixed rows act on the profile IN EFFECT (Auto included);
 * "Load from SD" writes the SELECTED profile's slot and so needs an explicit
 * bike — in Auto the list can be browsed but picking refuses with a reason.
 * The context line is rebuilt on entry and after every filter action.
 */
static const MenuItem_t itemsFilter[] = {
	{ "Exit",          MENU_ACT_EXIT,         NULL },
	{ "Load from SD",  MENU_ACT_FILTER_LOAD,  NULL },
	{ "On/off (save)", MENU_ACT_FILTER_SAVED, NULL },
	{ "On/off (temp)", MENU_ACT_FILTER_TEMP,  NULL },
	{ "Remove filter", MENU_ACT_FILTER_CLEAR, NULL },
};

/* Pick list: Exit + one row per filter in FILTER.CFG. Built after each scan;
   labels point into filter.c's list, valid until the next scan. */
static MenuItem_t itemsFilterList[FILTER_MAX_LIST + 1u];
static char       filterListContext[20];
static char       fileNumUseLabel[16];
static char       fileNumContext[20];

/* What the scan found, kept so the handlers do not have to repeat it and so
   the manual screen can seed itself from the same answer the menu displayed.
   Zero means the card holds no logs; see LogIndex_ScanCard(). */
static uint32_t   scanHighest;
static bool       scanOk;

static const MenuItem_t itemsSerial[] = {
	{ "Exit",           MENU_ACT_EXIT,        NULL },
	{ "Ser No Action",  MENU_ACT_SERIAL_NOP,  NULL },
	{ "Save Serial",    MENU_ACT_SERIAL_SAVE, NULL },
};

/* Reusable confirmation. Name and parent are set at request time, so it can be
   reached from anywhere and returns to wherever it was called from.

   Deliberately plain. A generic yes/no is worth
   keeping clean — every dialog that only needs "are you sure" should land here
   rather than growing its own table. */
static const MenuItem_t itemsConfirm[] = {
	{ "Cancel",         MENU_ACT_EXIT,        NULL },
	{ "Confirm",        MENU_ACT_CONFIRM_YES, NULL },
};

/*
 * Rotate-an-empty-file. Its own table rather than a parameterised version of
 * the generic confirm above.
 *
 * Bending itemsConfirm[] into three rows with a swappable label would save
 * one table at the cost of making the reusable primitive carry a special
 * case — the wrong trade, in an application that is going to grow a lot of
 * menus. A MenuItem_t table is four lines; a muddied primitive is permanent.
 *
 * The MECHANISM is still shared: both dialogs stash through pendingConfirm and
 * fire MENU_ACT_CONFIRM_YES. Only the presentation differs, which is exactly
 * where the difference belongs.
 *
 * "Resume Logging" first because answering "no" here nearly always means you
 * are finished, not that you want to keep browsing — and stepping back up to
 * the root to get out would be two or three presses of nothing useful.
 */
static const MenuItem_t itemsRotateEmpty[] = {
	{ "Resume Logging", MENU_ACT_CLOSE,       NULL },
	{ "Force Rotate",   MENU_ACT_CONFIRM_YES, NULL },
	{ "Back",           MENU_ACT_EXIT,        NULL },
};

/*
 * The same dialog, reached from Diagnostic instead of the root.
 *
 * ONE ROW DIFFERS AND IT HAS TO. "Resume Logging" fires MENU_ACT_CLOSE, which
 * leaves the menu entirely — right when you came from the root and are done,
 * wrong when you are mid-scan-session and the next thing you want is Simple or
 * Advanced. Answering "no" would dump you out to the logging screen and make
 * you navigate all the way back in.
 *
 * "Back" is absent rather than renamed: with the first row already returning to
 * Diagnostic, a second row doing the same thing is a row that does nothing new.
 *
 * A second table rather than a flag on the first, for the reason set out above
 * — the difference is presentation, and presentation is exactly where tables
 * earn their keep. The mechanism is untouched: both stash through
 * pendingConfirm and fire MENU_ACT_CONFIRM_YES.
 */
static const MenuItem_t itemsRotateEmptyDiag[] = {
	{ "Back to Diag",   MENU_ACT_EXIT,        NULL },
	{ "Force Rotate",   MENU_ACT_CONFIRM_YES, NULL },
};

/* Counts derived, not hand-written — adding a row to a table above can't leave
   a stale number behind. */
static Menu_t menuRoot   = { "MENU",      NULL,      itemsRoot,
                             (uint8_t)(sizeof(itemsRoot)   / sizeof(itemsRoot[0])),   0, 0 };
static Menu_t menuI2c    = { "I2C",       &menuRoot, itemsI2c,
                             (uint8_t)(sizeof(itemsI2c)    / sizeof(itemsI2c[0])),    0, 0 };
/* count is 0 here and filled by Menu_BuildBikeMenu(). Deliberately not the
   array size — the array is a capacity, not a length. */
static Menu_t menuBike   = { "BIKE TYPE", &menuRoot, itemsBike, 0, 0, 0 };
/* Same story — count filled by Menu_BuildFileNumMenu(). */
static Menu_t menuFileNum = { "FILE NUMBER", &menuRoot, itemsFileNum, 0, 0, 0 };
static Menu_t menuFilter  = { "FILTER", &menuRoot, itemsFilter,
                             (uint8_t)(sizeof(itemsFilter) / sizeof(itemsFilter[0])), 0, 0 };
/* count filled by Menu_BuildFilterList(). */
static Menu_t menuFilterList = { "PICK FILTER", &menuFilter, itemsFilterList, 0, 0, 0 };
static Menu_t menuDiag   = { "DIAGNOSTIC", &menuRoot, itemsDiag,
                             (uint8_t)(sizeof(itemsDiag)   / sizeof(itemsDiag[0])),   0, 0 };
static Menu_t menuSerial = { "SERIAL",    &menuRoot, itemsSerial,
                             (uint8_t)(sizeof(itemsSerial) / sizeof(itemsSerial[0])), 0, 0 };

/* Name and parent of both dialogs are overwritten when they are opened. */
static Menu_t menuConfirm     = { "CONFIRM", &menuRoot, itemsConfirm,
                             (uint8_t)(sizeof(itemsConfirm) / sizeof(itemsConfirm[0])), 0, 0 };
static Menu_t menuRotateEmpty = { "CONFIRM", &menuRoot, itemsRotateEmpty,
                             (uint8_t)(sizeof(itemsRotateEmpty) / sizeof(itemsRotateEmpty[0])), 0, 0 };
static Menu_t menuRotateEmptyDiag = { "CONFIRM", &menuRoot, itemsRotateEmptyDiag,
                             (uint8_t)(sizeof(itemsRotateEmptyDiag) / sizeof(itemsRotateEmptyDiag[0])), 0, 0 };

/* ------------------------------------------------------------------------ */

static Menu_t *current = NULL;   /* NULL = menu not active */

/* An action has painted the whole screen. Buttons stop navigating until the
   next press, which repaints the menu exactly as it was. */
static bool screenTakenOver = false;

/* Action awaiting confirmation, and whether we're currently running one. The
   second stops a handler that asks for confirmation from asking again when the
   confirmation dispatches it — which would recurse forever. */
static MenuAction_t pendingConfirm     = MENU_ACT_NONE;
static bool         executingConfirmed = false;

static void Menu_Execute(MenuAction_t action, uint8_t param);
static void Menu_DrawFull(void);
static void Menu_DrawItems(void);

static void Line(uint8_t line, const char *msg, uint16_t colour) {
	ST7735_WriteString(5, GetDisplayLine(line), MENU_BLANK,
			Font_7x10, ST7735_BLACK, ST7735_BLACK);

	if (msg && msg[0]) {
		ST7735_WriteString(5, GetDisplayLine(line), msg,
				Font_7x10, colour, ST7735_BLACK);
	}
}

void Menu_SetResponse(const char *msg, uint16_t colour) {
	Line(MENU_LINE_RESPONSE, msg, colour);
}

bool Menu_IsActive(void) {
	return (current != NULL);
}

/*
 * Build the bike submenu from bikeTable.
 *
 * Done at Menu_Enter() rather than when descending into the submenu, so that
 * navigation has no special case in it — Menu_Select() stays a plain "descend
 * or execute" with no knowledge of which submenus happen to be generated.
 *
 * The list cannot change while the menu is open, so once per entry is enough.
 */
static void Menu_BuildBikeMenu(void) {

	uint8_t n = 0;

	itemsBike[n].label   = "Exit";
	itemsBike[n].action  = MENU_ACT_EXIT;
	itemsBike[n].submenu = NULL;
	itemsBike[n].param   = 0;
	n++;

	for (uint8_t id = 0; id < (uint8_t)BIKE_ID_COUNT; id++) {

		const char *label = BikeConfig_GetName((BikeId_t)id);

		/*
		 * The Auto row says what Auto has actually landed on.
		 *
		 * "Auto" alone is ambiguous in the way that matters: resolved-to-Yamaha
		 * and not-resolved-at-all look identical, and only one of them can run
		 * a diagnostic scan. Showing the resolution turns that into something
		 * you can read instead of infer.
		 *
		 * Composed HERE rather than on the logging screen deliberately. The
		 * logging view is deliberately not repainted once capture has
		 * started — but the menu repaints on every entry, so this
		 * is the one place the answer can be kept current for free.
		 */
		if ((BikeId_t)id == BIKE_AUTO && BikeConfig_AutoResolved()) {

			const BikeDef_t *d = BikeConfig_GetEffective();

			if (d != NULL) {
				/* Truncates rather than overflows if a future profile name is
				   long. Only profiles with a presence trigger can ever resolve,
				   so today this is "Auto>Yamaha" at 11 of the 15 columns. */
				snprintf(autoLabel, sizeof(autoLabel), "Auto>%s", d->name);
				label = autoLabel;
			}
		}

		itemsBike[n].label   = label;
		itemsBike[n].action  = MENU_ACT_BIKE_SELECT;
		itemsBike[n].submenu = NULL;
		itemsBike[n].param   = id;          /* which one, for the single handler */
		n++;
	}

	itemsBike[n].label   = "Save";
	itemsBike[n].action  = MENU_ACT_BIKE_SAVE;
	itemsBike[n].submenu = NULL;
	itemsBike[n].param   = 0;
	n++;

	menuBike.count = n;

	/* Rebuilt from scratch, so anything the cursor was pointing at is gone. */
	menuBike.cursor = 0;
	menuBike.top    = 0;

	Menu_BuildDiagContext();
}

/*
 * Separate from Menu_BuildBikeMenu() so a bike selection can refresh it.
 * Building it only on Menu_Enter() would mean choosing a different bike and
 * then descending into Diagnostic shows the OLD bus while the scan uses the
 * new one. Rebuilding the whole bike menu on select would also reset its
 * cursor, hence a separate function.
 */
static void Menu_BuildDiagContext(void) {

	/*
	 * What the diagnostic menu is about to scan.
	 *
	 * On the context line rather than the response line, because the response
	 * clears on every cycle and this has to stay put while you move between
	 * Simple and Advanced. It is the one fact you want before pressing either.
	 *
	 * Composed here alongside the bike menu since both are rebuilt on entry and
	 * both read the same source. An unresolved AUTO says so plainly — that is
	 * the state where a scan will be refused, and "Bus: ?" is a better warning
	 * than a name that looks settled.
	 */
	const BikeDef_t *d = BikeConfig_GetEffective();

	if (d != NULL) {
		snprintf(diagContext, sizeof(diagContext), "Bus: %s", d->name);
	} else {
		snprintf(diagContext, sizeof(diagContext), "Bus: ? (no ECU)");
	}

	menuDiag.context = diagContext;
}

/*
 * Build the file-number submenu, having first asked the card what it holds.
 *
 * THE NUMBER IS SHOWN, NOT JUST APPLIED. The row reads "Use 0108", so what
 * the action will do is legible before you select it and the selection is its
 * own confirmation — no separate dialog needed.
 *
 * That also makes the awkward cases visible rather than silent. An empty card
 * offers "Use 0001" with a context line saying so: obviously wrong when you
 * meant to continue from 107, and you reach for Set manually instead. Applying
 * the number quietly would renumber from 1 without ever saying what it was
 * doing.
 *
 * NOT "next free". Any gap is technically free — on a card holding 0100-0107
 * with 0103 missing, 0103 is free and this will never offer it. The question
 * being answered is "carry on after the last one", which is a different
 * question and the one that matters when the logger changed and the card did
 * not.
 */
static void Menu_BuildFileNumMenu(void) {

	uint32_t lowest = 0, highest = 0, count = 0;

	scanOk      = (LogIndex_ScanCard(&lowest, &highest, &count) == HAL_OK);
	scanHighest = highest;

	uint8_t n = 0;

	itemsFileNum[n].label   = "Exit";
	itemsFileNum[n].action  = MENU_ACT_EXIT;
	itemsFileNum[n].submenu = NULL;
	itemsFileNum[n].param   = 0;
	n++;

	if (!scanOk) {
		/* Card unreadable is NOT the same as card empty, and offering "Use
		   0001" here would be inventing an answer from a failed question. */
		snprintf(fileNumContext, sizeof(fileNumContext), "Card unreadable");
		snprintf(fileNumUseLabel, sizeof(fileNumUseLabel), "(no scan)");
	} else if (count == 0u) {
		snprintf(fileNumContext, sizeof(fileNumContext), "Card: no logs");
		snprintf(fileNumUseLabel, sizeof(fileNumUseLabel), "Use 0001");
	} else {
		/* Both ends, because the gap between them is the whole story when
		   files have been moved off: "0100-0107" says the low ones are gone
		   far more clearly than "highest 0107" does. */
		snprintf(fileNumContext, sizeof(fileNumContext), "Card:%04lu-%04lu",
		         (unsigned long)lowest, (unsigned long)highest);
		snprintf(fileNumUseLabel, sizeof(fileNumUseLabel), "Use %04lu",
		         (unsigned long)(highest + 1u));
	}

	itemsFileNum[n].label   = fileNumUseLabel;
	itemsFileNum[n].action  = MENU_ACT_FILENUM_USE;
	itemsFileNum[n].submenu = NULL;
	itemsFileNum[n].param   = 0;
	n++;

	itemsFileNum[n].label   = "Set manually";
	itemsFileNum[n].action  = MENU_ACT_FILENUM_MANUAL;
	itemsFileNum[n].submenu = NULL;
	itemsFileNum[n].param   = 0;
	n++;

	itemsFileNum[n].label   = "Reset to 0001";
	itemsFileNum[n].action  = MENU_ACT_FILENUM_RESET;
	itemsFileNum[n].submenu = NULL;
	itemsFileNum[n].param   = 0;
	n++;

	menuFileNum.count   = n;
	menuFileNum.context = fileNumContext;
	menuFileNum.cursor  = 0;
	menuFileNum.top     = 0;
}

/* Filter submenu context: which slot, which filter, on or off. */
static void Menu_BuildFilterContext(void) {
	menuFilter.context = Filter_ContextText();
}

/* Pick list from the last successful scan. */
static void Menu_BuildFilterList(void) {

	uint8_t n = 0;

	itemsFilterList[n].label   = "Exit";
	itemsFilterList[n].action  = MENU_ACT_EXIT;
	itemsFilterList[n].submenu = NULL;
	itemsFilterList[n].param   = 0;
	n++;

	for (uint8_t i = 0; i < Filter_ListCount(); i++) {
		itemsFilterList[n].label   = Filter_ListLabel(i);
		itemsFilterList[n].action  = MENU_ACT_FILTER_PICK;
		itemsFilterList[n].submenu = NULL;
		itemsFilterList[n].param   = Filter_ListId(i);
		n++;
	}

	menuFilterList.count = n;

	/* Says where a pick would go — or that it can't, before you try. */
	if (Filter_SelectionCanLoad()) {
		snprintf(filterListContext, sizeof(filterListContext), "Into: %s",
		         BikeConfig_GetName(BikeConfig_GetSelection()));
	} else {
		snprintf(filterListContext, sizeof(filterListContext), "Select bike 1st");
	}
	menuFilterList.context = filterListContext;
}

void Menu_Enter(void) {

	Menu_BuildBikeMenu();
	Menu_BuildFilterContext();

	/*
	 * Scans the card. A directory read, once per menu entry, while paused —
	 * and the menu is only ever opened from a paused state, so it cannot
	 * compete with the SD writer for the card.
	 */
	Menu_BuildFileNumMenu();

	current = &menuRoot;

	/* Land on item 0 every time. Entering should always put the most common
	   action — get back to logging — one press away, regardless of where the
	   cursor was left last time. */
	current->cursor = 0;
	current->top    = 0;

	Menu_DrawFull();
}

/*
 * Keeps the cursor visible, with ONE ITEM OF LOOKAHEAD below it.
 *
 * The obvious version scrolls only when the cursor would leave the window,
 * which parks it on the bottom row for the whole descent. That hides the one
 * thing you need while cycling: whether there is anything left. The list looks
 * identical on the second-to-last item and the last one, so the press that
 * wraps you back to the top is always a surprise and always an overshoot.
 *
 * So the cursor is held one row up from the bottom while descending, leaving a
 * row below it showing what is next. It is allowed onto the bottom row ONLY on
 * the genuinely last item — and landing there is then the signal that the next
 * press wraps.
 *
 * Walking the 8-row bike menu, cursor position within the window:
 *
 *   item    0  1  2  3  4  5  6  7
 *   row     0  1  2  3  3  3  3  4      <- pinned at 3 until the last item
 *   top     0  0  0  0  1  2  3  3
 *
 * Scrolling UP is left simple — the cursor goes to the top row. The wrap from
 * the last item back to the first is the case that matters, and it lands on
 * item 0 with the whole list below it.
 */
static void Menu_ScrollToCursor(void) {

	if (current->count <= MENU_VISIBLE) {
		current->top = 0;
		return;
	}

	const uint8_t maxTop = (uint8_t)(current->count - MENU_VISIBLE);

	if (current->cursor < current->top) {
		/* Moved above the window, including the wrap back to item 0. */
		current->top = current->cursor;
	}
	else if (current->cursor == (uint8_t)(current->count - 1u)) {
		/* The last item earns the bottom row. There is nothing to look ahead
		   to, and sitting there is what says "next press goes back to the
		   top". */
		current->top = maxTop;
	}
	else if ((uint8_t)(current->cursor + 1u)
	          >= (uint8_t)(current->top + MENU_VISIBLE)) {
		/* The item below the cursor would be off the bottom — scroll so it
		   stays on screen. */
		current->top = (uint8_t)(current->cursor + 2u - MENU_VISIBLE);
	}

	if (current->top > maxTop) {
		current->top = maxTop;
	}
}

void Menu_TakeOverScreen(void) {
	screenTakenOver = true;
}

bool Menu_ActionIsConfirmed(void) {
	return executingConfirmed;
}

/*
 * Shared plumbing for every confirmation dialog. The dialogs differ only in
 * their item table; opening one is identical work, so it lives here once.
 *
 * Row 0 of every dialog must be the non-destructive option — the cursor opens
 * there, which is what makes a stray double-press safe.
 */
static void Menu_OpenDialog(Menu_t *dialog, MenuAction_t action,
                            const char *prompt) {
	pendingConfirm = action;

	/* Parent is wherever we were, so the back row returns there with its cursor
	   untouched — the same behaviour as any other submenu. */
	dialog->parent = current;
	dialog->name   = prompt;
	dialog->cursor = 0;
	dialog->top    = 0;

	current = dialog;
	Menu_DrawFull();
}

void Menu_RequestConfirm(MenuAction_t action, const char *prompt) {
	if (current == NULL) return;
	Menu_OpenDialog(&menuConfirm, action, prompt);
}

void Menu_RequestRotateEmpty(void) {
	if (current == NULL) return;

	/*
	 * Which dialog depends on where the rotate was asked for.
	 *
	 * `current` is still the invoking menu at this point — Menu_Execute()
	 * dispatches MENU_ACT_ROTATE_FILE without moving it, and AppMode_RotateFile()
	 * calls straight back in here. So this reads the way in, not a guess at it.
	 *
	 * Menu_OpenDialog() then sets parent = current, so "Back to Diag" needs no
	 * special handling: MENU_ACT_EXIT already goes wherever we came from, with
	 * the cursor where it was left.
	 */
	Menu_t *dialog = (current == &menuDiag) ? &menuRotateEmptyDiag
	                                        : &menuRotateEmpty;

	Menu_OpenDialog(dialog, MENU_ACT_ROTATE_FILE, "Rotate empty?");
}

/*
 * Returns true if the press was consumed dismissing a full-screen action.
 *
 * Both button handlers call this first so either button gets you out — there's
 * nothing to navigate on an information screen, and the cursor and scroll
 * position are untouched, so it repaints exactly where you left it.
 */
static bool Menu_DismissedTakeOver(void) {
	if (!screenTakenOver) return false;

	screenTakenOver = false;
	Menu_DrawFull();
	return true;
}

void Menu_Cycle(void) {
	if (current == NULL) return;
	if (Menu_DismissedTakeOver()) return;

	current->cursor = (uint8_t)((current->cursor + 1u) % current->count);
	Menu_ScrollToCursor();

	/* The response belonged to the previous item. Leaving it up next to a
	   different action reads as though it describes that one. */
	Menu_SetResponse(NULL, 0);
	Menu_DrawItems();
}

void Menu_Select(void) {
	if (current == NULL) return;
	if (Menu_DismissedTakeOver()) return;

	const MenuItem_t *item = &current->items[current->cursor];

	if (item->submenu != NULL) {
		current = item->submenu;
		current->cursor = 0;      /* submenus open on their own exit entry */
		current->top    = 0;
		Menu_DrawFull();
		return;
	}

	Menu_Execute(item->action, item->param);
}

/* ------------------------------------------------------------------------ */
/* What the actions actually do.                                             */
/* ------------------------------------------------------------------------ */

static void Menu_Execute(MenuAction_t action, uint8_t param)
{
	switch (action) {

	case MENU_ACT_EXIT:
		if (current->parent != NULL) {
			/* Up one level. The parent's cursor is untouched, so we land back
			   on the item we descended from. */
			current = current->parent;
			Menu_DrawFull();
		}
		else {
			/*
			 * Root exit. Unconditional — the menu navigates and closes, it does
			 * not adjudicate whether the application can do anything useful
			 * afterwards. Clearing `current` is the signal; appmode polls
			 * Menu_IsActive() and decides what state to come back to, including
			 * applying whatever settings were changed in here.
			 */
			current = NULL;
		}
		break;

	case MENU_ACT_CLOSE:
		/*
		 * Out, from wherever we are. Same signal as a root exit — appmode polls
		 * Menu_IsActive() and decides what state to come back to — but it does
		 * not care how deep we were.
		 *
		 * No Menu_DrawFull(): appmode repaints the whole logging screen when it
		 * notices the menu has gone, so drawing here would be thrown away.
		 */
		current = NULL;
		break;

	case MENU_ACT_CONFIRM_YES: {
		const MenuAction_t confirmed = pendingConfirm;

		pendingConfirm = MENU_ACT_NONE;

		/* Back to the calling menu FIRST, so the action's response lands on the
		   screen the user returns to rather than on the confirmation.

		   current->parent, not menuConfirm.parent — `current` IS whichever
		   dialog is open, and there is more than one. Hardcoding menuConfirm
		   would send a Force Rotate back to the generic confirm's stale
		   parent. */
		current = (current != NULL) ? current->parent : NULL;
		Menu_DrawFull();

		executingConfirmed = true;
		/* No param: nothing confirmable takes one yet. If that changes,
		   pendingConfirm needs a partner to stash it alongside. */
		Menu_Execute(confirmed, 0);
		executingConfirmed = false;
		break;
	}

	case MENU_ACT_ROTATE_FILE:
		AppMode_RotateFile();
		break;

	case MENU_ACT_CARD_STATS:
		/* Draws its own full screen and calls Menu_TakeOverScreen(). The next
		   press of either button brings the menu straight back. */
		AppMode_ShowCardStats();
		break;

	/*
	 * --- file numbering ---
	 *
	 * None of these return. Each writes the index sector, closes the log and
	 * halts asking for a restart — see AppMode_ApplyFileNumber(). The reason
	 * is in menu.h: a running session would ignore the change entirely, and
	 * silently doing nothing is worse than stopping.
	 */

	case MENU_ACT_FILENUM_USE:
		if (!scanOk) {
			/* Nothing was measured, so there is no number to use. Refusing is
			   the honest answer; guessing 0001 would renumber the card. */
			Menu_SetResponse("No scan", ST7735_RED);
			break;
		}
		AppMode_ApplyFileNumber(scanHighest + 1u);
		break;

	case MENU_ACT_FILENUM_MANUAL:
		/* Seeded from the same scan the menu displayed, so adjusting is a
		   nudge rather than 108 presses up from 0001. */
		AppMode_SetFileNumber(scanOk ? (scanHighest + 1u) : 1u);
		break;

	case MENU_ACT_FILENUM_RESET:
		/* What the boot-time S3 hold does, reachable without a
		   power cycle. Confirmed first — it is the one row here that throws
		   numbering away rather than placing it. */
		Menu_RequestConfirm(MENU_ACT_FILENUM_RESET_GO, "Reset to 0001?");
		break;

	case MENU_ACT_FILENUM_RESET_GO:
		AppMode_ApplyFileNumber(0u);     /* 0 = clear stored */
		break;

	/* --- frame filter (filter.c) --- */

	case MENU_ACT_FILTER_LOAD: {
		/*
		 * Pass 1: read and fully validate FILTER.CFG, then show the list. Done
		 * even in Auto so the filters can be browsed; the pick is what needs
		 * an explicit bike, and refuses with a reason.
		 */
		const int n = Filter_ScanFile();
		if (n < 0) {
			Menu_SetResponse(Filter_LastError(), ST7735_RED);
			break;
		}
		if (n == 0) {
			Menu_SetResponse("No filters", ST7735_ORANGE);
			break;
		}
		Menu_BuildFilterList();
		current         = &menuFilterList;
		current->cursor = 0;
		current->top    = 0;
		Menu_DrawFull();
		break;
	}

	case MENU_ACT_FILTER_PICK: {
		if (!Filter_SelectionCanLoad()) {
			/* Stay on the list — the user can back out and pick a bike. */
			Menu_SetResponse("Select bike 1st", ST7735_ORANGE);
			break;
		}
		const bool ok = Filter_LoadById(param);

		/* Back to the filter menu with the new state on its context line. */
		current = &menuFilter;
		Menu_BuildFilterContext();
		Menu_DrawFull();

		if (ok) {
			char msg[18];
			snprintf(msg, sizeof(msg), "Loaded %02X", param);
			Menu_SetResponse(msg, ST7735_GREEN);
		} else {
			Menu_SetResponse(Filter_LastError(), ST7735_RED);
		}
		break;
	}

	case MENU_ACT_FILTER_SAVED:
	case MENU_ACT_FILTER_TEMP: {
		const bool ok = (action == MENU_ACT_FILTER_SAVED) ? Filter_ToggleSaved()
		                                                  : Filter_ToggleTemp();
		Menu_BuildFilterContext();
		Menu_DrawFull();
		if (ok) {
			uint16_t c = ST7735_WHITE;
			const char *s = Filter_StatusText(&c);
			Menu_SetResponse(s, c);
		} else {
			Menu_SetResponse(Filter_LastError(), ST7735_RED);
		}
		break;
	}

	case MENU_ACT_FILTER_CLEAR:
		/* Throws a loaded filter away — the one destructive row, so confirm. */
		Menu_RequestConfirm(MENU_ACT_FILTER_CLEAR_GO, "Remove filter?");
		break;

	case MENU_ACT_FILTER_CLEAR_GO: {
		const bool ok = Filter_ClearSlot();
		Menu_BuildFilterContext();
		Menu_DrawFull();
		Menu_SetResponse(ok ? "Filter removed" : Filter_LastError(),
		                 ok ? ST7735_GREEN : ST7735_RED);
		break;
	}

	/* --- stubs, one pair per submenu so dispatch is provable --- */

	case MENU_ACT_I2C_NOP:
		Menu_SetResponse("I2C No Action", ST7735_WHITE);
		break;

	case MENU_ACT_I2C_SAVE:
		Menu_SetResponse("I2C Saved", ST7735_GREEN);
		break;

	case MENU_ACT_BIKE_SELECT: {
		/* param is the BikeId_t, put there by Menu_BuildBikeMenu(). One case
		   for every profile there will ever be. */
		BikeId_t pick = (BikeId_t)param;

		/*
		 * K-line is not a CAN bike profile — it is a boot mode on DIP_2 (see
		 * modeconfig.h / kline.c). It stays in this list ON PURPOSE: selecting
		 * it is meaningless as a CAN profile, so instead it points you at the
		 * switch. That is the whole value of keeping it here — the menu
		 * reminds you where K-line actually lives. Do NOT move this row out of
		 * the bike table; the signpost is the point.
		 */
		if (pick == BIKE_GENERIC_KLINE) {
			Menu_SetResponse("K-line: use DIP2", ST7735_ORANGE);
			break;
		}

		BikeConfig_SetSelection(pick);
		Menu_BuildDiagContext();   /* keep Diagnostic's "Bus:" line in step */

		/*
		 * Says "selected", not "saved", because it is not. The distinction is
		 * the whole reason Save is a separate row, so the response has to
		 * reflect it or the row looks redundant.
		 *
		 * Response line is 17 columns. "Generic OBD 11" is 14, so the longest
		 * name plus " sel" is the most that fits — hence the short word.
		 */
		char msg[18];
		snprintf(msg, sizeof(msg), "%s sel", BikeConfig_GetName(pick));
		Menu_SetResponse(msg, ST7735_WHITE);
		break;
	}

	case MENU_ACT_DIAG_SIMPLE:
	case MENU_ACT_DIAG_ADVANCED:
		/*
		 * Starting is all that happens here. The scan runs on the TIM6 tick and
		 * reports through CANDiag_TakeDirty(), which appmode polls from the main
		 * loop — nothing draws to the panel from an interrupt.
		 *
		 * Capture is already paused: the menu pauses on entry, and by design
		 * the poll must not run during a scan because two
		 * transactions on one request/response pair cannot be told apart.
		 */
		if (CANDiag_Start(action == MENU_ACT_DIAG_ADVANCED)) {
			Menu_SetResponse("Scanning...", ST7735_WHITE);
		} else {
			/* Refusals name the reason. A scan that quietly finds nothing is
			   indistinguishable from a bus with nothing on it. */
			Menu_SetResponse(CANDiag_GetRefusal(), ST7735_RED);
		}
		break;

	case MENU_ACT_BIKE_SAVE:
		if (BikeConfig_Save() == HAL_OK) {
			Menu_SetResponse("Bike Saved", ST7735_GREEN);
		} else {
			/* The write-back check failed. Worth surfacing rather than
			   reporting success: this sector is touched nowhere else, so a
			   silent failure here is silent for the life of the unit. */
			Menu_SetResponse("Save FAILED", ST7735_RED);
		}
		break;

	case MENU_ACT_SERIAL_NOP:
		Menu_SetResponse("Ser No Action", ST7735_WHITE);
		break;

	case MENU_ACT_SERIAL_SAVE:
		Menu_SetResponse("Serial Saved", ST7735_GREEN);
		break;

	case MENU_ACT_NONE:
	default:
		break;
	}
}

/* ------------------------------------------------------------------------ */
/* Drawing.                                                                  */
/* ------------------------------------------------------------------------ */

static void Menu_DrawItems(void)
{
	for (uint8_t slot = 0; slot < MENU_VISIBLE; slot++) {
		uint8_t idx  = (uint8_t)(current->top + slot);
		uint8_t line = (uint8_t)(MENU_LINE_FIRST + slot);

		if (idx >= current->count) {
			Line(line, NULL, 0);        /* past the end — blank the slot */
			continue;
		}

		char row[20];
		bool selected = (idx == current->cursor);

		/* Marker AND colour. The marker alone is easy to lose on a small panel
		   in daylight; colour alone is no help if you're squinting at it. */
		row[0] = selected ? '>' : ' ';
		row[1] = ' ';

		uint8_t i = 0;
		while (current->items[idx].label[i] != '\0' && i < (sizeof(row) - 3u)) {
			row[i + 2u] = current->items[idx].label[i];
			i++;
		}
		row[i + 2u] = '\0';

		Line(line, row, selected ? ST7735_GREEN : ST7735_WHITE);
	}
}

static void Menu_DrawFull(void)
{
	ST7735_FillScreen(ST7735_BLACK);

	Line(MENU_LINE_STATUS, "PAUSED",      ST7735_YELLOW);
	Line(MENU_LINE_NAME,   current->name, ST7735_CYAN);

	Menu_DrawItems();

	/*
	 * Optional per-menu context, below the items and above the response.
	 *
	 * Drawn here rather than in Menu_DrawItems() because it belongs to the MENU
	 * rather than to the list — it must survive cycling, which is exactly what
	 * the response line does not do.
	 *
	 * Menus that leave it NULL get a blank line, which costs nothing and keeps
	 * the layout stable.
	 */
	if (current->context != NULL) {
		Line(MENU_LINE_CONTEXT, current->context, ST7735_WHITE);
	}
}
