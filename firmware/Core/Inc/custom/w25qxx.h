#ifndef W25QXX_H
#define W25QXX_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define W25QXX_SECTOR_SIZE  4096
#define W25QXX_PAGE_SIZE    256

HAL_StatusTypeDef W25QXX_Init(void);

/// The JEDEC ID read by the last W25QXX_Init(), whether it was accepted or not.
///
/// Exists because "Flash Fail" on its own cannot distinguish a chip that is not
/// there from one that is there and reports a different part number — and the
/// second is far more likely on a new board, since the whole W25Q family is
/// pin-compatible and vendors substitute freely.
///
///   0x000000 or 0xFFFFFF   nothing answering. Wiring, power, CS or SPI.
///   anything else          a real chip. Check it against the accepted list.
uint32_t W25QXX_LastJedecId(void);

/// Size of the fitted part in bytes, or 0 if the ID was not recognised.
///
/// The JEDEC capacity byte is log2 of the size, so this is just `1 << id`.
/// Fitted parts vary in size (2 MB and 1 MB have both been seen), so
/// anything that needs real space should ask rather than assume. The logger itself needs two 4 KB sectors and does not
/// care.
uint32_t W25QXX_CapacityBytes(void);

/// True if W25QXX_Init() found the part write-protected and cleared it.
/// Only ever true on a chip that arrived locked — see the notes in the .c.
bool W25QXX_WasUnprotected(void);

/// Measure the real size by address wrap-around, ignoring what the ID claims.
///
/// DESTRUCTIVE and SLOW. Erases and writes up to nine scratch sectors from
/// 0x01F000 upward — clear of logindex and bikeconfig, but not of anything a
/// future build might put up there. Half a second typically, three and a half
/// worst case. Diagnostic only; do not call it on every boot.
///
/// @return size in bytes, or one of the sentinels below. Real sizes start at
///         0x20000, so none of these can collide with one.
uint32_t W25QXX_ProbeCapacityBytes(void);

/// Clear block protection by writing 0x00 to status register 1.
///
/// Non-volatile, so once per chip. Returns HAL_ERROR if the protect bits
/// survive the write — which means SRP0 is set AND the /WP pin is held low,
/// and no amount of software will shift it.
HAL_StatusTypeDef W25QXX_Unprotect(void);

/// Status register 1. bit0 BUSY, bit1 WEL, bits2-4 BP0-2, bit5 TB, bit6 SEC,
/// bit7 SRP0. A WEL that will not set means every erase and program is being
/// silently discarded.
uint8_t W25QXX_ReadStatus1(void);

/// Status before and after a WriteEnable, plus a fresh JEDEC read.
/// Diagnostic only.
void W25QXX_WriteEnableSelfTest(uint8_t *srBefore, uint8_t *srAfter,
                                uint32_t *jedecAgain);

/// Erase a sector, write one byte, report what was read back at each step.
/// DESTRUCTIVE to that sector. Diagnostic only — see the notes in the .c.
void W25QXX_SectorSelfTest(uint32_t addr, uint8_t *afterErase, uint8_t *afterWrite);

#define W25QXX_PROBE_NO_WRAP      0u   /* nothing aliased by 16 MB           */
#define W25QXX_PROBE_SEED_FAIL    1u   /* could not write the reference byte */
#define W25QXX_PROBE_WRITE_FAIL   2u   /* a probe write did not land         */
void W25QXX_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len);
void W25QXX_EraseSector(uint32_t addr);
void W25QXX_WritePage(uint32_t addr, uint8_t *buf, uint32_t len);

/// Program any length, split at 256-byte page boundaries.
///
/// W25QXX_WritePage() is a single page-program command, and the chip WRAPS
/// within the page when len runs past its end — overwriting the start of the
/// same page rather than continuing into the next. Fine for small records that
/// fit inside one page; wrong for anything larger. The target must already be
/// erased.
void W25QXX_WriteBuffer(uint32_t addr, const uint8_t *buf, uint32_t len);

#endif
