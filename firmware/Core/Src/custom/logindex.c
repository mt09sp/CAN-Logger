/*
 * logindex.c
 * Tracks the current CAN log filename across power cycles using a
 * filename string (not a bare number) stored in external flash, so
 * garbage/uninitialized flash content is unlikely to be mistaken
 * for a valid prior value.
 */
#include "logindex.h"
#include "w25qxx.h"
#include "rtc.h"        /* RTC_SetFromLogIndex — clock is derived from the index */
#include "fatfs.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

/* Extension for names built this boot. K-line mode sets "KLIN" before the
   first resolve; everything else gets the default. */
static char currentExt[5] = "DCAN";

void LogIndex_SetExtension(const char *ext4)
{
    if (ext4 != NULL && strlen(ext4) == 4u) {
        memcpy(currentExt, ext4, 5);
    }
}

void LogIndex_GetFilename(uint32_t index, char *buf, uint32_t buflen)
{
    snprintf(buf, buflen, "%04lu.%s", (unsigned long)index, currentExt);
}

/**
 * @brief Check a string matches the exact "NNNN.DCAN" or "NNNN.KLIN" format.
 * Used to reject garbage flash content rather than trusting it blindly.
 *
 * BOTH extensions are accepted regardless of the current mode, deliberately:
 * the stored name and the card scan feed one shared numbering sequence, and
 * a K-line boot must step past a CAN file at the same number, not reuse it.
 */
static bool IsValidFilename(const char *s)
{
    // Expect exactly "NNNN.XXXX" - 4 digits + "." + 4-char extension = 9
    if (strnlen(s, LOGINDEX_MAX_LEN) != 9) return false;

    // check if the first 4 characters are digits
    for (int i = 0; i < 4; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
    }
    // check if the extension is one of ours.
    return (strncmp(&s[4], ".DCAN", 5) == 0)
        || (strncmp(&s[4], ".KLIN", 5) == 0);
}

// Mount the SD card (immediate mount, so a missing card fails here).
HAL_StatusTypeDef SD_Mount(void)
{
    return (f_mount(&SDFatFS, SDPath, 1) == FR_OK) ? HAL_OK : HAL_ERROR;
}

/**
 * @brief Persist a filename to flash, but only if it differs from what's
 * already there. The comparison is a flash-wear guard, not an optimisation.
 */
static void StoreFilename(const char *name, const char *stored)
{
    char check[LOGINDEX_MAX_LEN] = {0};

    strncpy(check, name, LOGINDEX_MAX_LEN - 1);

    if (strncmp(check, stored, LOGINDEX_MAX_LEN) != 0) {
        W25QXX_EraseSector(LOGINDEX_FLASH_ADDR);
        W25QXX_WritePage(LOGINDEX_FLASH_ADDR, (uint8_t*)check, LOGINDEX_MAX_LEN);
    }
}

LogIndexResult_t LogIndex_Resolve(char *outFilename, uint32_t buflen,
                                  uint32_t startIndex, uint8_t maxIncrements)
{
    LogIndexResult_t result = { LOGINDEX_FOUND, 0, 0, 0 };

    char stored[LOGINDEX_MAX_LEN] = {0};

    W25QXX_ReadBytes(LOGINDEX_FLASH_ADDR, (uint8_t*)stored, LOGINDEX_MAX_LEN);
    stored[LOGINDEX_MAX_LEN - 1] = '\0';

    bool hadValidStored = IsValidFilename(stored);
    uint32_t storedIndex = hadValidStored ? (uint32_t)atoi(stored) : 1;

    // startIndex 0 means "begin where flash says". Anything else is an
    // explicit start, either a rotation stepping past the current file or a
    // retry resuming from where a previous attempt gave up.
    uint32_t index = (startIndex == 0) ? storedIndex : startIndex;
    bool applyStoredCaution = (startIndex == 0) && hadValidStored;

    char candidate[LOGINDEX_MAX_LEN] = {0};
    FILINFO fno;

    for (;;) {
        LogIndex_GetFilename(index, candidate, sizeof(candidate));
        FRESULT res = f_stat(candidate, &fno);

        if (res == FR_NO_FILE) {
            // Flash claims THIS was the last file in use. Missing now means we
            // can't tell "never written" from "written, then card wiped" — err
            // on the side of caution and presume it held real data, so we never
            // create a fresh file at a number that may have been used before.
            if (!(applyStoredCaution && index == storedIndex)) {
                /*
                 * Set the clock before creating, so the file's CREATED stamp is
                 * right and not just its modified one. This is the only point
                 * where the index is known and the file doesn't exist yet.
                 *
                 * Boot only — the call self-limits to once per power-up. Within
                 * a session the clock runs on normally so rotated files stay
                 * contiguous in real elapsed time. The index sets where this
                 * session STARTS, not where each file sits.
                 *
                 * No-ops entirely if a real clock is running.
                 */
                RTC_SetFromLogIndex(index);

                FIL f;
                f_open(&f, candidate, FA_CREATE_NEW | FA_WRITE);
                f_close(&f);
                break;
            }
        }
        else if (res == FR_OK && fno.fsize == 0) {
            // Existing empty file, reuse it. Still offer the clock the index —
            // at boot this is the session's starting point, and after that the
            // call self-limits and does nothing.
            RTC_SetFromLogIndex(index);
            break;
        }

        /*
         * A CARD ERROR IS NOT AN OCCUPIED SLOT.
         *
         * Anything other than FR_OK / FR_NO_FILE (FR_NOT_READY, FR_DISK_ERR —
         * card pulled or failing) must not step forward like a full slot.
         * Otherwise every slot "fails", the walk hits maxIncrements, and the
         * abort below STORES the advanced index — permanently burning eleven
         * file numbers per failed attempt for a card that is simply absent.
         * Give up on the spot instead, leave flash alone, and let the caller
         * retry this same slot.
         */
        if (res != FR_OK && res != FR_NO_FILE) {
            result.status    = LOGINDEX_ABORTED;
            result.nextIndex = index;
            return result;
        }

        // Occupied, or cautious about the stored name — both step forward.
        index++;
        result.increments++;

        if (result.increments > maxIncrements) {
            // Card is carrying more files than we're prepared to step over.
            // outFilename is left untouched so the caller keeps whatever name
            // it already had.
            result.status    = LOGINDEX_ABORTED;
            result.nextIndex = index;

            // Persist the resume point. Without this a power cycle would
            // restart the walk from the beginning and repeat every retry the
            // user had already made — which is the one thing they can't
            // afford roadside with no laptop.
            //
            // Side effect worth knowing: flash now names a file we never
            // opened. If that slot happens to be free, the cautious rule at
            // the top of the loop steps past it on the next boot, costing one
            // slot per abort-then-power-cycle. Conservative and cheap.
            {
                char resume[LOGINDEX_MAX_LEN] = {0};
                LogIndex_GetFilename(index, resume, sizeof(resume));
                StoreFilename(resume, stored);
            }

            return result;
        }
    }

    strncpy(outFilename, candidate, buflen - 1);
    outFilename[buflen - 1] = '\0';

    result.status        = (result.increments > 0) ? LOGINDEX_SKIPPED : LOGINDEX_FOUND;
    result.resolvedIndex = index;
    result.nextIndex     = index + 1;

    StoreFilename(outFilename, stored);

    return result;
}

void LogIndex_ResolveFilename(char *outFilename, uint32_t buflen)
{
    char stored[LOGINDEX_MAX_LEN] = {0};

    // Read flash to see if the latest filename is recorded.
    W25QXX_ReadBytes(LOGINDEX_FLASH_ADDR, (uint8_t*)stored, LOGINDEX_MAX_LEN);
    stored[LOGINDEX_MAX_LEN - 1] = '\0';

    // Only trust flash if it actually holds a validly-formatted prior claim.
    // A blank/garbage flash means "nothing was ever recorded" — safe to start
    // fresh at 1 with no caution needed, since flash isn't claiming anything.
    bool hadValidStored = IsValidFilename(stored);
    uint32_t index = hadValidStored ? (uint32_t)atoi(stored) : 1;
    uint32_t storedIndex = index;  // remember the specific number flash claimed, if any

    FILINFO fno;

    for (;;) {
        LogIndex_GetFilename(index, outFilename, buflen);
        FRESULT res = f_stat(outFilename, &fno);

        if (res == FR_NO_FILE) {
            if (hadValidStored && index == storedIndex) {
                // Flash claims THIS was the last file in use. Missing now means
                // we can't tell "never written" from "written, then card wiped" —
                // err on the side of caution and presume it was written, so we
                // never risk creating a fresh file at a number that may have
                // held real capture data before the card was emptied.
                index++;
                continue;
            }
            // Any other number was never claimed by flash as "last used" —
            // safe to create fresh here.
            FIL f;
            f_open(&f, outFilename, FA_CREATE_NEW | FA_WRITE);
            f_close(&f);
            break;
        }
        else if (res == FR_OK && fno.fsize == 0) {
            break;                      // existing empty file, reuse it
        }
        index++;                        // exists & non-empty, try next
    }

    char check[LOGINDEX_MAX_LEN] = {0};
    strncpy(check, outFilename, LOGINDEX_MAX_LEN - 1);
    if (strncmp(check, stored, LOGINDEX_MAX_LEN) != 0) {
        W25QXX_EraseSector(LOGINDEX_FLASH_ADDR);
        W25QXX_WritePage(LOGINDEX_FLASH_ADDR, (uint8_t*)check, LOGINDEX_MAX_LEN);
    }
}





/* ------------------------------------------------------------------ */
/* Choosing an index by hand — the "I changed logger" case             */
/* ------------------------------------------------------------------ */

/*
 * For a situation the resolve logic cannot answer on its own: a replacement
 * logger. Its flash is blank, so it would start numbering at 0001 — but the
 * numbering is meant to carry on from where the old unit left off, and if the
 * earlier files have been moved off the card there is nothing for the normal
 * walk to find and nothing for it to infer from.
 */

HAL_StatusTypeDef LogIndex_ScanCard(uint32_t *lowest, uint32_t *highest,
                                    uint32_t *count)
{
    if (lowest  != NULL) { *lowest  = 0; }
    if (highest != NULL) { *highest = 0; }
    if (count   != NULL) { *count   = 0; }

    DIR     dir;
    FILINFO fno;

    if (f_opendir(&dir, "") != FR_OK) {
        return HAL_ERROR;
    }

    uint32_t lo = 0, hi = 0, n = 0;

    for (;;) {
        if (f_readdir(&dir, &fno) != FR_OK) {
            f_closedir(&dir);
            return HAL_ERROR;
        }

        if (fno.fname[0] == '\0') {
            break;                       /* end of directory */
        }

        if (fno.fattrib & AM_DIR) {
            continue;
        }

        /*
         * UPPER-CASED FIRST, and that is not tidiness.
         *
         * IsValidFilename() demands a literal ".DCAN", which is right for the
         * resolver because every name it checks was built by
         * LogIndex_GetFilename(). Here the name comes off the card, and with
         * _USE_LFN enabled FatFs honours the NT case flags in the 8.3 entry —
         * so a file that has been off to a PC and come back can legitimately
         * read "0107.dcan" and would be silently skipped.
         *
         * This whole feature exists because files get moved on and off the
         * card by hand, so that is the expected path, not an edge case. The
         * symptom would be a scan that reports a card as empty while the user
         * is looking at the files on it.
         */
        char name[LOGINDEX_MAX_LEN] = {0};
        strncpy(name, fno.fname, LOGINDEX_MAX_LEN - 1);

        for (char *p = name; *p != '\0'; p++) {
            if (*p >= 'a' && *p <= 'z') {
                *p = (char)(*p - ('a' - 'A'));
            }
        }

        /*
         * Reuse the same format check the resolver trusts, so "a log file"
         * means exactly one thing across the module. A card carrying
         * 0107.DCAN.bak or LOG0107.DCAN is not carrying log 107.
         *
         * Note strncpy above also rejects anything longer than 15 characters
         * by truncation, which then fails the length test — correct, since a
         * valid name is exactly 9.
         */
        if (!IsValidFilename(name)) {
            continue;
        }

        const uint32_t idx = (uint32_t)strtoul(name, NULL, 10);

        if (idx == 0u) {
            continue;                    /* 0000.DCAN is not a valid index */
        }

        if (n == 0u || idx < lo) { lo = idx; }
        if (idx > hi)            { hi = idx; }
        n++;
    }

    f_closedir(&dir);

    if (lowest  != NULL) { *lowest  = lo; }
    if (highest != NULL) { *highest = hi; }
    if (count   != NULL) { *count   = n; }

    return HAL_OK;
}

HAL_StatusTypeDef LogIndex_StoreIndex(uint32_t index)
{
    if (index == 0u || index > 9999u) {
        return HAL_ERROR;
    }

    char name[LOGINDEX_MAX_LEN]   = {0};
    char stored[LOGINDEX_MAX_LEN] = {0};

    LogIndex_GetFilename(index, name, sizeof(name));

    /* Through StoreFilename() rather than erasing and writing directly, so the
       no-change guard applies here too. Picking the number that is already
       stored should not cost a sector erase. */
    W25QXX_ReadBytes(LOGINDEX_FLASH_ADDR, (uint8_t*)stored, LOGINDEX_MAX_LEN);
    stored[LOGINDEX_MAX_LEN - 1] = '\0';

    StoreFilename(name, stored);

    return HAL_OK;
}

void LogIndex_ClearStored(void)
{
    /*
     * Erase only. An erased sector reads 0xFF, IsValidFilename() rejects it,
     * and the resolver treats that as "nothing stored" and begins at 0001 —
     * which is exactly what the boot-time S3 hold relies on.
     */
    W25QXX_EraseSector(LOGINDEX_FLASH_ADDR);
}
