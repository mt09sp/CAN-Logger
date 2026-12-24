/*
 * logindex.h
 */

#ifndef LOGINDEX_H
#define LOGINDEX_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

#define LOGINDEX_FLASH_ADDR  0x000000  ///< Flash sector reserved for the stored filename
#define LOGINDEX_MAX_LEN     16        ///< Max bytes for stored filename incl. null terminator

/// How many occupied filenames we'll step over before calling the card unclean.
/// Only an allowance for a mixed-up card — lower it freely.
#define LOGINDEX_MAX_INCREMENTS 10


/**
 * @brief Which extension this boot writes. "DCAN" (default) or "KLIN".
 *
 * Call before anything resolves a name. One numbering sequence serves both:
 * the card scan and the stored-name check accept either extension, so the
 * next number is simply the next number regardless of mode.
 */
void LogIndex_SetExtension(const char *ext4);

/**
 * @brief Build a "NNNN.<ext>" filename string for a given index.
 */
void LogIndex_GetFilename(uint32_t index, char *buf, uint32_t buflen);

/**
 * @brief Mount the SD card via FATFS.
 * @return HAL_OK on success, HAL_ERROR otherwise.
 */
HAL_StatusTypeDef SD_Mount(void);

/**
 * @brief Determine the log filename to use this session.
 *
 * Reads the last-known filename from flash, validates its format,
 * then checks the SD card: reuses an empty file at that index,
 * otherwise increments until a free/empty slot is found. Updates
 * flash only if the resolved filename differs from what was stored.
 *
 * @param outFilename Buffer to receive the resolved filename.
 * @param buflen      Size of outFilename.
 *
 */
void LogIndex_ResolveFilename(char *outFilename, uint32_t buflen);

/**
 * @brief Outcome of a bounded filename resolve.
 */
typedef enum {
	LOGINDEX_FOUND = 0,   ///< Resolved without stepping past anything
	LOGINDEX_SKIPPED,     ///< Had to step past existing non-empty files
	LOGINDEX_ABORTED      ///< Hit the increment limit — card not clean
} LogIndexStatus_t;

typedef struct {
	LogIndexStatus_t status;
	uint8_t          increments;     ///< How many occupied names were stepped over
	uint32_t         resolvedIndex;  ///< Index actually chosen (meaningless if ABORTED)
	uint32_t         nextIndex;      ///< Where a retry should resume from
} LogIndexResult_t;

/*
 * Note on `increments` and what counts as "not clean":
 *
 *   Booting with startIndex 0 reads the name from flash, which is the file
 *   that was in use last time. If it holds data, stepping past it exactly
 *   once is the normal healthy case — so at boot only increments > 1 means
 *   the card is carrying files we didn't put there this session.
 *
 *   Rotating passes an explicit startIndex of current+1, so the expected
 *   result is 0 increments and anything above that is a genuine skip.
 *
 * The raw count is reported here; the caller applies whichever threshold
 * fits how it started the scan.
 */

/**
 * @brief Bounded version of LogIndex_ResolveFilename().
 *
 * Same rules — missing name is created, existing empty name is reused,
 * existing non-empty name is stepped past — but gives up after
 * maxIncrements rather than looping forever on a full card.
 *
 * outFilename is left untouched on ABORTED, so the caller keeps the name it
 * already had. Flash is written either way: the resolved name on success, or
 * the resume point on abort, so a power cycle continues the walk up the card
 * instead of repeating retries the user already made.
 *
 * @param startIndex 0 to start from the filename stored in flash, otherwise
 *                   the index to begin scanning at (used to resume a retry).
 */
LogIndexResult_t LogIndex_Resolve(char *outFilename, uint32_t buflen,
                                  uint32_t startIndex, uint8_t maxIncrements);

/**
 * @brief What NNNN.DCAN files are actually on the card.
 *
 * A DIRECTORY SCAN, not a walk. LogIndex_Resolve() steps upward one index at a
 * time and gives up after maxIncrements, which is the right behaviour when
 * placing a file and the wrong one for answering "what is the highest number
 * here" — a card whose low files have been moved off would stop the walk dead
 * long before reaching them.
 *
 * NOT "the next free index", deliberately. Any gap is technically free: on a
 * card holding 0100-0107 with 0103 deleted, 0103 is free and this will never
 * report it. What it answers is "one past the last one", which is the question
 * actually being asked when you want numbering to carry on across a change of
 * logger.
 *
 * @param lowest  lowest index present, or 0 if the card holds none. May be NULL.
 * @param highest highest index present, or 0 if the card holds none. May be NULL.
 * @param count   how many matched. May be NULL.
 * @return HAL_OK if the directory could be read, HAL_ERROR otherwise. A card
 *         that reads fine but holds no logs is HAL_OK with count 0 — "empty"
 *         and "unreadable" are different answers and the caller shows them
 *         differently.
 */
HAL_StatusTypeDef LogIndex_ScanCard(uint32_t *lowest, uint32_t *highest,
                                    uint32_t *count);

/**
 * @brief Force the stored filename to a chosen index, unconditionally.
 *
 * Writes whatever it is given. No validation against the card, because the
 * whole point is to set a number for files that are NOT there — the logger has
 * changed and the old files live somewhere else now.
 *
 * TAKES EFFECT ON THE NEXT BOOT, not immediately. Mid-session rotation uses
 * currentIndex + 1 and never consults flash (appmode.c), so a running session
 * would ignore this completely. The caller is expected to halt and ask for a
 * restart rather than let that difference go unnoticed.
 *
 * @param index 1..9999. Values outside that cannot be represented by the
 *              NNNN.DCAN format and are rejected.
 */
HAL_StatusTypeDef LogIndex_StoreIndex(uint32_t index);

/// Clear the stored filename. Next boot resolves from 0001.
///
/// Same thing the boot-time S3 hold does — see main.c. Exposed so
/// the menu can offer it without needing a power cycle to reach it.
void LogIndex_ClearStored(void);

#endif



