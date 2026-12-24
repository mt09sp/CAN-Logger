#ifndef APPMODE_H
#define APPMODE_H

#include "modeconfig.h"
#include "logindex.h"
#include <stdbool.h>

/*
 * Action / dispatch layer.
 *
 * Consumes clean press events from buttons.c and decides what they mean
 * based on the current state. Knows nothing about debounce.
 *
 *   State             PB2 (S2)                      PB3 (S3)
 *   ----------------  ----------------------------  ------------------------
 *   SILENT_LOGGING    -> SILENT_PAUSED, open menu   insert stream marker
 *   SILENT_PAUSED     menu select (resume on exit)  menu cycle
 *
 * Rotation, card stats and the file-number editor are menu actions.
 */

typedef enum {
	APP_SILENT_LOGGING = 0,
	APP_SILENT_PAUSED
} AppState_t;

/* bootResolve is the result of the startup filename scan. If it aborted, the
   logger comes up paused and refuses to log until the card is dealt with. */
void       AppMode_Init(const SystemMode_t *mode, const LogIndexResult_t *bootResolve);

/* Call once per main loop iteration, after Buttons_Poll(). */
void       AppMode_Process(void);

AppState_t AppMode_GetState(void);

/**
 * @brief Rotate to the next log file.
 *
 * Exposed for the menu, which owns the button that triggers it. All the state
 * it touches — current index, retry index, card lockout, the empty-file
 * confirmation — lives here, so the rotation itself stays here too and the
 * menu just asks for it.
 */
void AppMode_RotateFile(void);

/**
 * @brief Paint a full-screen card summary and hand the screen back to the menu.
 *
 * Lives here rather than in menu.c because it needs FatFs, and menu.c is
 * deliberately ignorant of storage. Calls Menu_TakeOverScreen() when done, so
 * the next button press restores the menu.
 */
void AppMode_ShowCardStats(void);

/// Name of the log file currently open, "" if none. For screens outside
/// appmode (K-line mode) that want to show it without owning the state.
const char *AppMode_CurrentFilename(void);

/**
 * @brief Commit a log file number and END THE SESSION. Never returns.
 *
 * @param index 1..9999 to set that number, or 0 to clear the stored name so
 *              the next boot resolves from 0001.
 *
 * WHY IT HALTS. Mid-session rotation picks its next index from
 * currentIndex + 1 and never consults flash, so a running logger would ignore
 * this completely — you would set 0108, rotate, and get 0002. Making it apply
 * live would mean reaching into the resolve path from the menu; stopping
 * instead is both safer and honest, and matches the boot-time S3 index reset.
 *
 * Closes the open log properly before halting. The menu is entered paused, but
 * paused does not mean flushed — the ring still holds records belonging to the
 * open file, and they are written before it stops. Zero data loss is the goal
 * even on the way out.
 *
 * Interrupts are disabled before the final spin, so the poll stops and CAN
 * stops acknowledging. A logger left transmitting at a bike while the screen
 * says the session is over would be a poor way to end one.
 */
void AppMode_ApplyFileNumber(uint32_t index);

/**
 * @brief Full-screen editor for the log file number. Returns when done.
 *
 * Uses the menu's existing two-button grammar rather than inventing a gesture:
 * PB3 steps the value the way it steps a menu row, PB2 selects. A long PB3
 * steps by 100 so a few hundred is reachable without a few hundred presses.
 *
 * Commits via AppMode_ApplyFileNumber(), which does not return — so this
 * function only ever returns when the edit was cancelled.
 *
 * @param seed where to start, normally one past the highest file on the card.
 */
void AppMode_SetFileNumber(uint32_t seed);

/**
 * @brief Open the log file at boot.
 *
 * Goes through the same acquisition rule as rotation and idle-wake, rather than
 * main.c resolving and opening for itself. One rule, one implementation, so
 * the three callers cannot disagree about what counts as a reusable file.
 *
 * @param mode     DIP state, for the per-file header record. Taken here rather
 *                 than relying on AppMode_Init() having stored it, because
 *                 main.c has to open the boot log BEFORE it can call
 *                 AppMode_Init() — AppMode_Init() needs this function's result.
 *                 Without the parameter the boot file, which is the common
 *                 case, would silently get no header.
 * @param filename Receives the resolved name.
 * @param buflen   Size of filename.
 * @return Resolve result — LOGINDEX_ABORTED means no file was opened.
 */
LogIndexResult_t AppMode_OpenBootLog(const SystemMode_t *mode,
                                     char *filename, uint32_t buflen);

#endif
