#ifndef MENU_H
#define MENU_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Two-button menu.
 *
 * PB2 selects, PB3 cycles. Item 0 of every menu is its exit — at the root that
 * resumes logging, in a submenu it returns to the parent. Same rule everywhere,
 * so a double-press when entering a submenu lands on exit and puts you straight
 * back where you were.
 *
 * DESIGN NOTE, because the shape here is deliberate rather than default:
 *
 * The tables describe the menu's SHAPE and nothing else. They exist because
 * navigation — cycling with wrap, exit returning to the parent's remembered
 * cursor, a scrolling viewport — is identical at every level, and hard-coding
 * it per menu means duplicating it per menu.
 *
 * Everything that DOES something goes through a plain switch on MenuAction_t.
 * No function pointers, no per-item callbacks, no parameter plumbing. This is a
 * small static menu that may not be touched for years, and "what happens when I
 * press this" should land you on code rather than a table row pointing at a
 * function you then have to find. MenuAction_t is the complete, greppable index
 * of everything the menu can do, and an unhandled case is a compiler warning
 * rather than an item that silently does nothing.
 */

/* Everything the menu can do. Exhaustive — find a name here, find its case in
   Menu_Execute(). */
typedef enum {
	MENU_ACT_NONE = 0,        /* submenu entry — descending IS the action */
	MENU_ACT_EXIT,            /* root: close the menu. submenu: back to parent */

	/*
	 * Close the menu from ANY depth, rather than stepping up one level.
	 *
	 * Distinct from MENU_ACT_EXIT because exit is relative — in a submenu it
	 * means "back to parent" — and without this there is no way to say "I'm
	 * finished, get out" without walking up. That would make a confirmation
	 * prompt a two- or three-press detour on the way back to logging, when
	 * leaving is usually exactly what you want at that point.
	 *
	 * The root "Resume" row uses MENU_ACT_EXIT; at the root the two behave
	 * identically.
	 */
	MENU_ACT_CLOSE,

	MENU_ACT_ROTATE_FILE,
	MENU_ACT_CARD_STATS,
	MENU_ACT_CONFIRM_YES,     /* runs whatever Menu_RequestConfirm() stashed */

	/*
	 * File numbering. Needed when the LOGGER changes rather than the card:
	 * a new unit has blank flash and would restart at 0001, but the numbering
	 * is meant to carry on — and the old low-numbered files have already been
	 * moved off the card, so there is nothing left to infer it from.
	 *
	 * ALL THREE END THE SESSION. Mid-session rotation uses currentIndex + 1
	 * and never reads flash (appmode.c), so a change made here would do
	 * nothing until a power cycle. Rather than let that difference go
	 * unnoticed, the handler closes the log cleanly and halts asking for a
	 * restart — the same thing the boot-time S3 hold does.
	 */
	MENU_ACT_FILENUM_USE,     /* take the scanned highest + 1               */
	MENU_ACT_FILENUM_MANUAL,  /* open the increment screen                  */

	/*
	 * Reset is the only one of the three that THROWS NUMBERING AWAY rather
	 * than placing it, so it is the only one behind a confirm. _RESET opens
	 * the dialog; _RESET_GO is what the dialog runs.
	 *
	 * Two actions rather than a flag because Menu_RequestConfirm() stashes an
	 * action to re-dispatch — the same split the rotate-empty dialog uses.
	 */
	MENU_ACT_FILENUM_RESET,
	MENU_ACT_FILENUM_RESET_GO,

	/*
	 * Config stubs, one pair per submenu rather than shared handlers.
	 *
	 * Distinct actions on purpose: a shared "not implemented" proves nothing,
	 * whereas a response naming the submenu proves the right case ran and the
	 * table wiring is correct. That's what these are for until the real
	 * behaviour lands.
	 *
	 * Save is separate from exit everywhere, so leaving a submenu never
	 * implies committing.
	 */
	MENU_ACT_I2C_NOP,
	MENU_ACT_I2C_SAVE,

	/*
	 * ONE action for every bike, with MenuItem_t.param saying which.
	 *
	 * The alternative — MENU_ACT_BIKE_YAMAHA, _HONDA, _GENERIC_OBD_11 and so on
	 * — does not survive the list growing.
	 * Every case would be the same single line with a different constant, and
	 * the enum would fill up with names that carry no behaviour.
	 *
	 * The rows themselves are GENERATED from bikeTable in menu.c, so adding a
	 * profile is one edit in bikeconfig.c and nothing here at all.
	 */
	MENU_ACT_BIKE_SELECT,
	MENU_ACT_BIKE_SAVE,
	MENU_ACT_DIAG_SIMPLE,
	MENU_ACT_DIAG_ADVANCED,
	MENU_ACT_SERIAL_NOP,
	MENU_ACT_SERIAL_SAVE,

	/*
	 * Frame filter (filter.c). Load needs an explicitly selected CAN bike —
	 * it decides which flash slot is written. Toggle/clear act on the profile
	 * in effect, which includes the one Auto resolved to.
	 */
	MENU_ACT_FILTER_LOAD,      /* scan FILTER.CFG, open the pick list        */
	MENU_ACT_FILTER_PICK,      /* param = filter id, load it into the slot   */
	MENU_ACT_FILTER_SAVED,     /* flip the saved on/off (writes flash)       */
	MENU_ACT_FILTER_TEMP,      /* flip a RAM-only override                   */
	MENU_ACT_FILTER_CLEAR,     /* confirm, then ...                          */
	MENU_ACT_FILTER_CLEAR_GO   /* ... erase the slot                         */
} MenuAction_t;

typedef struct Menu Menu_t;

typedef struct {
	const char   *label;
	MenuAction_t  action;    /* MENU_ACT_NONE when submenu is set */
	Menu_t       *submenu;   /* NULL when action is set */

	/*
	 * Which one. Only meaningful for actions that are a list rather than a
	 * one-off — bike selection is the first, and there will be more.
	 *
	 * Exists because a list of N things that all DO the same thing does not
	 * want N actions and N switch cases each one line long. That pattern is
	 * fine for Rotate and Card stats, which genuinely differ; it falls apart at
	 * a dozen bikes.
	 *
	 * Zero for every row that does not set it: C fills omitted aggregate
	 * initialisers with zero, so tables that have no use for it can ignore it.
	 */
	uint8_t       param;
} MenuItem_t;

struct Menu {
	const char       *name;
	Menu_t           *parent;   /* NULL at the root */
	const MenuItem_t *items;
	uint8_t           count;

	/*
	 * Cursor and viewport live with the menu, not on a navigation stack.
	 *
	 * That's what makes depth unbounded: the cost is per-MENU, not per-LEVEL.
	 * Exit follows parent, and the parent's cursor is already sitting where you
	 * left it — which is exactly the "return to where you entered from"
	 * behaviour, for free and with no stack to size.
	 */
	uint8_t           cursor;
	uint8_t           top;      /* first visible item */

	/*
	 * Optional line under the items, above the response line. NULL for most
	 * menus.
	 *
	 * Exists for context a menu needs to show persistently rather than as a
	 * response — the response line clears on every cycle, so anything that has
	 * to stay put while you move the cursor cannot live there. First user is
	 * the diagnostic menu showing which bus it is about to scan.
	 */
	const char       *context;
};

/* Open the menu at the root. Caller is responsible for having paused. */
void Menu_Enter(void);

/* True while the menu owns the screen and the buttons. Goes false when the
   root is exited — the caller polls this to know it should resume. */
bool Menu_IsActive(void);

void Menu_Cycle(void);    /* PB3 — next item, wraps */
void Menu_Select(void);   /* PB2 — descend, or run the action */

/* Set the response line. Called by actions to report back. Cleared
   automatically on cycle and on exit, since both orphan whatever it said. */
void Menu_SetResponse(const char *msg, uint16_t colour);

/**
 * @brief Declare that an action has painted over the whole screen.
 *
 * The pattern for anything that needs more room than the response line: the
 * action draws whatever it likes, then calls this. The menu stops interpreting
 * buttons as navigation, and the *next press of either button* repaints the
 * menu exactly as it was — same menu, same cursor, same scroll position.
 *
 * Deliberately "any button" rather than a dedicated one. There is nothing to
 * navigate on an information screen, so making the user find the right button
 * to leave it is friction for its own sake.
 */
void Menu_TakeOverScreen(void);

/**
 * @brief Descend into the generic Cancel/Confirm submenu for a destructive
 *        action.
 *
 * The action is stashed and only runs if the user selects Confirm. Cancel is
 * item 0, same as every other exit, so the double-press escape works here too.
 *
 * The prompt goes on the menu's NAME line, not the response line — the response
 * clears on cycle, so moving between Cancel and Confirm would wipe the question.
 *
 * Keep this one plain. Anything that needs different wording or a third option
 * gets its own dialog next to it in menu.c, sharing the same stash-and-fire
 * mechanism — see Menu_RequestRotateEmpty(). A MenuItem_t table is four lines;
 * a reusable primitive carrying special cases is permanent.
 *
 * @param action What to run on confirmation.
 * @param prompt Short question, e.g. "Erase index?". Must outlive the menu —
 *               a string literal.
 */
void Menu_RequestConfirm(MenuAction_t action, const char *prompt);

/**
 * @brief Descend into the rotate-an-empty-file dialog.
 *
 * TWO VARIANTS, chosen by where the rotate was asked for. Both stash and fire
 * identically; only the way out differs, because the right way out depends
 * entirely on what the user is in the middle of.
 *
 * From the ROOT menu:
 *
 *     Resume Logging     close the menu entirely and get back to capturing
 *     Force Rotate       rotate anyway
 *     Back               up to the calling menu, cursor where it was
 *
 * From the DIAGNOSTIC menu:
 *
 *     Back to Diag       up to Diagnostic, ready for the next scan
 *     Force Rotate       rotate anyway
 *
 * "Resume Logging" would be wrong from Diagnostic: a scan session is rotate,
 * scan, rotate, and dumping the user out to the logging screen for answering
 * "no" means navigating all the way back in. The third row is absent in that
 * variant because with row 0 already returning to Diagnostic, a separate "Back"
 * does nothing new.
 *
 * Its own dialog rather than the generic confirm because it needs a third
 * option and because "Force Rotate" says what will happen where "Confirm" only
 * says that something will.
 *
 * Item 0 is the safe answer in both, and the cursor opens on it.
 *
 * An explicit dialog rather than "press again to confirm", because a button
 * that silently behaves differently on its second press is invisible on
 * screen.
 */
void Menu_RequestRotateEmpty(void);

/**
 * @brief True while a confirmed action is being dispatched.
 *
 * Lets a handler tell "the user picked this" from "the user confirmed this",
 * so it doesn't ask again and recurse forever.
 */
bool Menu_ActionIsConfirmed(void);

#endif
