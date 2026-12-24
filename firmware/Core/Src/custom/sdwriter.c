// sdwriter.c
#include "sdwriter.h"
#include "canlog.h"
#include "canpoll.h"   /* CANPoll_EmitEvent + the 0x7FE event codes */
#include "fatfs.h"

static FIL logFile;
static bool fileOpen = false;

HAL_StatusTypeDef SDWriter_OpenLog(const char *filename) {
	if (f_open(&logFile, filename, FA_OPEN_ALWAYS | FA_WRITE) != FR_OK)
		return HAL_ERROR;

	// Append position, matters if reusing an empty file. Checked: a failed
	// seek leaves the write position at 0, which on a non-empty file would
	// overwrite its start. Refuse the file instead.
	if (f_lseek(&logFile, f_size(&logFile)) != FR_OK) {
		f_close(&logFile);
		return HAL_ERROR;
	}
	fileOpen = true;
	return HAL_OK;
}

bool SDWriter_IsOpen(void) {
	return fileOpen;
}

uint32_t SDWriter_CurrentSize(void) {
	return fileOpen ? (uint32_t)f_size(&logFile) : 0;
}

void process_sd_log_flushes(void) {
    // No file — an unclean-card abort leaves us here deliberately. Writing to
    // a closed FIL would be undefined, so do nothing at all.
    if (!fileOpen) return;

    uint32_t highWaterBytes = 0;  // for telemetry, see below

    for (;;) {
        uint32_t cur_insert_head_pos = buf_insert_head_pos;  // re-snapshot each pass
        uint32_t ready_bytes;

        if (cur_insert_head_pos >= buf_read_head_pos) {
            ready_bytes = cur_insert_head_pos - buf_read_head_pos;
        } else {
            ready_bytes = (TOTAL_POOL_SIZE - buf_read_head_pos) + cur_insert_head_pos;
        }

        if (ready_bytes > highWaterBytes) highWaterBytes = ready_bytes;
        CANLog_SetHighWaterMark(highWaterBytes);  // update running max, see below

        if (ready_bytes < BUFFER_SIZE) break;  // nothing more worth flushing this call

        // Can't write past the physical end of raw_pool[] in one call —
        // that's the real constraint, not the logical wrap point.
        uint32_t contiguous_to_end = TOTAL_POOL_SIZE - buf_read_head_pos;
        uint32_t chunk = (ready_bytes < contiguous_to_end) ? ready_bytes : contiguous_to_end;

        // Round down to a whole multiple of BUFFER_SIZE, keeping every
        // write chunk-aligned (the read head must stay BUFFER_SIZE-aligned).
        chunk -= (chunk % BUFFER_SIZE);

        if (chunk == 0) {
            // We only got here because ready_bytes >= BUFFER_SIZE, so there IS
            // a full chunk waiting — but the contiguous run to the end of the
            // pool is short of one. That can only happen if buf_read_head_pos
            // has lost its BUFFER_SIZE alignment, and it is permanent, not
            // transient: the read head can never advance again.
            //
            // Flag it rather than break silently: a silent stall here stops
            // logging with no visible symptom.
            CANLog_SetSDWriteResult(0xFFFF, 0);
            break;
        }

        UINT written;

        FRESULT res = f_write(&logFile, raw_pool + buf_read_head_pos, chunk, &written);

        CANLog_SetSDWriteResult((uint16_t)res, (uint16_t)written);

        if (res == FR_OK && written == chunk) {
            uint32_t next_pos = buf_read_head_pos + chunk;
            if (next_pos >= TOTAL_POOL_SIZE) next_pos = 0;
            buf_read_head_pos = next_pos;
        } else {
            break;  // write failed — stop this call's loop, don't spin on a bad card
        }
    }

    if (CANLog_SyncRequested()) {

        FRESULT sres = f_sync(&logFile);

        if (sres != FR_OK) CANLog_SetSyncError((uint16_t)sres);
    }
}

void SDWriter_Close(void) {
	if (fileOpen) {
		/*
		 * Result checked. f_close() does the final sync — directory entry size
		 * and cluster chain — so a failure here can leave the file on the card
		 * shorter than what was written. It lands in the same sync-error slot
		 * as the periodic f_sync() failures, so it shows up in the counters.
		 */
		FRESULT res = f_close(&logFile);
		if (res != FR_OK) {
			CANLog_SetSyncError((uint16_t)res);
		}
		fileOpen = false;
	}
}

/*
 * Force everything currently in the ring out to the card.
 *
 * THE PROBLEM. process_sd_log_flushes() only emits whole BUFFER_SIZE chunks —
 * "if (ready_bytes < BUFFER_SIZE) break". Anything under 4096 bytes therefore
 * waits for more traffic to push it past the threshold. On a bus that keeps
 * broadcasting, more traffic always arrives, which is why this never mattered
 * for logging: by the time the seat is off and the logger unplugged, the tail
 * has long since been shoved out by ordinary frames.
 *
 * It stops being true in two cases. A non-broadcasting bus has nothing to
 * follow with, and a user-initiated diagnostic run is deliberately the LAST
 * thing that happens — so its results sit in RAM and die at power-off, which is
 * the one outcome that makes the whole exercise pointless.
 *
 * THE APPROACH, and why it is this one. The logger can inject records of its
 * own, so the tail is padded out with no-op records rather than the write path
 * being taught to emit partial chunks.
 *
 * That matters because a partial write would have to move buf_read_head_pos off
 * a BUFFER_SIZE boundary, and violating that invariant stalls the SD writer
 * permanently and silently (see process_sd_log_flushes()). Padding touches none
 * of it — the heads keep moving exactly as they do in normal running, and every
 * write stays 4096-aligned.
 *
 * BOUNDED. RECORD_SIZE 48 and BUFFER_SIZE 4096 share a factor of 16, so the
 * insert head lands on a flush boundary every 256 records at worst. The SD
 * writer is run between pads, so the ring drains as it fills and cannot overrun; the
 * guard is belt and braces against a stalled card rather than an expected path.
 *
 * WHY IT IS CALLED, and it is not data retention.
 *
 * The tail is trailing traffic from a bus that has gone quiet, or the remains of
 * a capture the user has just declared finished. Genuinely outside any window
 * worth having. The reason to write it is CONSISTENCY: "a file holds everything
 * that was captured while it was open" is a rule with no exceptions, rather than
 * one with a footnote about up to 85 records left in RAM. The diagnostic scan is
 * the one caller where the data itself is the point.
 *
 * PRECONDITION: the insert head must not be advancing faster than this pads.
 *
 * Deliberately weaker than "capture must be paused", which only two of the
 * three callers can actually offer. Rotation and
 * the diagnostic scan are both reached from the menu and are genuinely paused;
 * the idle close is not — the bus has simply been silent for three minutes.
 *
 * That is sufficient. The loop re-reads the insert head every pass, so a frame
 * arriving mid-flush costs one more pad rather than breaking anything, and the
 * guard bounds it either way. Stating the real requirement beats stating a
 * stronger one that a caller then quietly violates.
 */
/*
 * Pad the ring until everything in it has been written, running the SD writer
 * between pads so it drains as it fills and cannot overrun.
 *
 * Bounded: RECORD_SIZE 48 and BUFFER_SIZE 4096 share a factor of 16, so the
 * insert head reaches a flush boundary within 256 records at worst. The guard
 * is double that — belt and braces against a stalled card rather than an
 * expected path.
 *
 * @return true if the ring emptied, false if the guard fired with data still
 *         stranded.
 */
static bool DrainRing(uint16_t *padsOut) {

    uint32_t guard = 512u;

    for (;;) {
        uint32_t insert = buf_insert_head_pos;
        uint32_t ready;

        if (insert >= buf_read_head_pos) {
            ready = insert - buf_read_head_pos;
        } else {
            ready = (TOTAL_POOL_SIZE - buf_read_head_pos) + insert;
        }

        if (ready == 0u)    return true;
        if (guard-- == 0u)  return false;

        CANLog_EmitPadRecord();
        (*padsOut)++;
        process_sd_log_flushes();
    }
}

void SDWriter_FlushRemainder(void) {

    if (!fileOpen) return;

    uint16_t pads = 0;
    (void)DrainRing(&pads);

    /*
     * NO "FLUSH DONE" RECORD, and no second drain — deliberately.
     *
     * A completion record reporting drained-vs-guard would need a second
     * DrainRing() purely to flush that one record out, and its guarantee would
     * run backwards:
     *
     *   - SD healthy: the first drain already succeeded, so the report says
     *     "it worked" about something never in doubt — and the second drain
     *     pays a full alignment lap (up to ~255 pads) to persist it.
     *   - SD failing: the first drain hits DrainRing's 512 guard and the report
     *     says "stranded" — but the second drain then tries to flush that record
     *     through the same dead card and hits the guard too, so the one warning
     *     worth having never reaches the disk.
     *
     * The information is already in the pad stream: every record carries the
     * water mark inline, so the last record before close shows whether the
     * ring drained to zero, in both the healthy and the stranded case.
     *
     * Pad count is likewise recoverable by counting CANPOLL_EV_PAD records on
     * the desktop, which filters them out anyway.
     */
    (void)pads;
}
