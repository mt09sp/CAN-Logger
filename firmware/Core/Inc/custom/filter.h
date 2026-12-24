#ifndef FILTER_H
#define FILTER_H

#include <stdint.h>
#include <stdbool.h>
#include "modeconfig.h"

/*
 * Frame filter and event mode.
 *
 * What it does, in one breath: in ACTIVE mode, frames named in the bike
 * profile's filter are dropped or rate-limited in the CAN RX interrupt before
 * they reach the ring; a matching trigger frame opens a window during which
 * everything is logged; every file records what filter was in force and what
 * it threw away.
 *
 * Where it comes from: FILTER.CFG on the SD card (format v1, see
 * docs/filter-format.md), loaded through the menu into one flash slot per
 * CAN bike profile. The active filter is simply the slot of the profile in
 * effect — including the one Auto resolves to.
 *
 * Contexts:
 *   Filter_OnRxFrame   CAN RX ISR, priority 1
 *   Filter_Tick        TIM6 tick, priority 1 — equal, so these two never
 *                      preempt each other and share state without a lock
 *   everything else    main loop / menu; masks interrupts where it touches
 *                      the shared state
 */

#define FILTER_MAX_DROP     64u
#define FILTER_MAX_RATE     32u
#define FILTER_MAX_TRIG      8u
#define FILTER_MAX_LIST     32u    /* filters per FILTER.CFG */

#define FILTER_NAME_MAX     34u
#define FILTER_LINE_CHARS   17u    /* one screen line */

/* One flash sector per CAN profile: BIKE_YAMAHA..BIKE_GENERIC_OBD_29. */
#define FILTER_FLASH_BASE   0x002000u
#define FILTER_FLASH_STRIDE 0x001000u

/* Why a filter is not in force — FILTER_EV_INACTIVE [1]. */
#define FILTER_OFF_NONE        1u   /* no filter loaded for this profile   */
#define FILTER_OFF_DISABLED    2u   /* loaded, saved state is off          */
#define FILTER_OFF_TEMP        3u   /* temporarily switched off            */
#define FILTER_OFF_SILENT      4u   /* silent mode never filters           */
#define FILTER_OFF_UNRESOLVED  5u   /* Auto has not identified the bike    */
#define FILTER_OFF_NOT_CAN     6u   /* profile has no filter slot          */

/* ---- lifecycle -------------------------------------------------------- */

/// After W25QXX_Init() and BikeConfig_Init(), before the boot log opens. CAN
/// mode only — K-line mode never calls it and every entry point is then a
/// no-op.
void Filter_Init(const SystemMode_t *mode);

/// Main loop, every pass. Applies profile/Auto/toggle changes, spools the rule
/// table into a new file a few records at a time, emits periodic counts.
void Filter_Service(void);

/// Right after a log file's header record. Records the filter state into the
/// new file and starts spooling its rule table.
void Filter_OnFileOpened(void);

/// Before a file is closed or rotated: emit any frames still held in the
/// rate-limit latch so they land in the file they belong to. Main loop.
void Filter_FlushLatches(void);

/* ---- hot path ---------------------------------------------------------- */

/// CAN RX ISR, per frame, after the spam gate. true = log it now; false = it
/// was dropped or latched. Never called for a frame we answered.
bool Filter_OnRxFrame(uint32_t id, bool ext, uint8_t dlc,
                      const uint8_t *data, uint64_t nowUs);

/// TIM6 tick. Closes the event window and emits each rate-limit period.
void Filter_Tick(void);

/* ---- screen ------------------------------------------------------------ */

/// One status line for the mode block, e.g. "Filter 1E on". "" in K-line mode.
const char *Filter_StatusText(uint16_t *colour);

/// Menu context line: the slot the menu acts on, e.g. "Yamaha: 1E on".
const char *Filter_ContextText(void);

/* ---- menu actions -------------------------------------------------------- */

/// True if the bike SELECTION is a CAN profile — loading needs one explicitly,
/// because it decides which slot is written. Auto and K-line are refused.
bool Filter_SelectionCanLoad(void);

/// Pass 1: read and fully validate FILTER.CFG, building the pick list.
/// Returns the number of filters, or -1 with Filter_LastError() set.
int Filter_ScanFile(void);

uint8_t     Filter_ListCount(void);
uint8_t     Filter_ListId(uint8_t i);
const char *Filter_ListLabel(uint8_t i);    /* first 15 chars of the name */

/// Pass 2: re-read and re-validate the whole file, take section `filterId`,
/// write it to the selected profile's slot (saved state: on), apply it.
bool Filter_LoadById(uint8_t filterId);

/// Flip the saved on/off of the effective profile's slot. Writes flash.
bool Filter_ToggleSaved(void);

/// Flip a RAM-only override for this power cycle.
bool Filter_ToggleTemp(void);

/// Erase the effective profile's slot.
bool Filter_ClearSlot(void);

/// Short reason for the last failure, ≤ 17 chars, e.g. "L12 bad hex".
const char *Filter_LastError(void);

#endif
