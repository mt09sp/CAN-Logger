// sdwriter.h
#ifndef SDWRITER_H
#define SDWRITER_H
#include "main.h"
#include <stdbool.h>


HAL_StatusTypeDef SDWriter_OpenLog(const char *filename);
void SDWriter_Close(void);

/**
 * @brief Push a part-filled chunk out to the card by padding the ring.
 *
 * The SD writer only emits whole BUFFER_SIZE chunks, so a tail under 4096 bytes
 * normally waits for more traffic. Where none is coming — a non-broadcasting
 * bus, or the end of a diagnostic run — this pads with no-op records until the
 * ring drains.
 *
 * PRECONDITION: the insert head must not be advancing faster than this pads.
 * Not the same as "must be paused" — the idle-close caller is not paused, just
 * on a bus that has been quiet for minutes. See sdwriter.c for why that is
 * sufficient.
 */
void SDWriter_FlushRemainder(void);

/// True while a log file is open. Nothing may be flushed when this is false.
bool SDWriter_IsOpen(void);

/// Size of the currently open log file in bytes, 0 if none is open.
/// Used to decide whether a rotation would leave an empty file behind.
uint32_t SDWriter_CurrentSize(void);


void process_sd_log_flushes(void);

#endif
