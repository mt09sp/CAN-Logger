#ifndef MODECONFIG_H
#define MODECONFIG_H

#include "main.h"
#include <stdbool.h>
/**
 * @brief Resolved system mode, read from the DIP switches at boot.
 */
typedef struct {
    // DIP_1 ON (low) = ACTIVE: CAN_MODE_NORMAL. The logger ACKs and can
    // transmit — required for UDS probing, and the point at which a firmware
    // bug becomes the bike's problem rather than just a bad log.
    // OFF (high) = SILENT: the peripheral cannot even ACK. Default on purpose.
    bool can_active;

    // DIP_2 ON = K-LINE MODE. A dedicated capture mode on USART1 via the
    // L9637D, receive only. Forks the boot like USB mode does: CAN is never
    // initialised, no poll, no scan, no CAN menu. Files are NNNN.KLIN.
    bool kline_mode;

    // DIP_3 ON = come up as a USB mass-storage drive and do NOT log. Mutually
    // exclusive with logging: MSC gives the host raw block access, so FatFs
    // must never be mounted at the same time.
    bool usb_drive_mode;
} SystemMode_t;

/*
 * DIP_1 and DIP_3. Three modes, and DIP_3 wins:
 *
 *   DIP_1  DIP_3   mode
 *   off    off     silent logging          (the default)
 *   on     off     active poll, live on the bus
 *    x     on      USB drive
 *
 * DIP_3 alone selects USB, with DIP_1 left where it was, so going to USB and
 * back is one switch each way with nothing else to remember to restore.
 *
 * Bit 3 of the 0x80 file header mode bitfield is reserved and always 0.
 */

/*
 * K-line is a DEDICATED MODE on DIP_2, not a parallel capture alongside CAN.
 * Merging a byte stream into the frame record layout would be the hard part;
 * a separate mode sidesteps it entirely while reusing the ring/SD pipeline
 * unchanged. See kline.h.
 *
 *   DIP_2  DIP_3   mode
 *   on     off     K-line capture (DIP_1 ignored — nothing to transmit)
 *    x     on      USB drive still wins
 */

/**
 * @brief Read the three DIP switch pins and populate a SystemMode_t.
 * @param mode Pointer to the struct to fill in.
 */
void ModeConfig_Read(SystemMode_t *mode);

#endif
