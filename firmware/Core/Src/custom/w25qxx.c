/*
 * w25qxx.c
 */

#include "w25qxx.h"
#include "spi.h"

#define CMD_WRITE_ENABLE  0x06
#define CMD_READ_STATUS1  0x05
#define CMD_READ_DATA     0x03
#define CMD_SECTOR_ERASE  0x20
#define CMD_PAGE_PROGRAM  0x02
#define CMD_JEDEC_ID      0x9F
#define CMD_WRITE_STATUS1 0x01

static void CS_Low(void)  { HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_RESET); }
static void CS_High(void) { HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET); }

static void WriteEnable(void)
{
    uint8_t cmd = CMD_WRITE_ENABLE;
    CS_Low();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    CS_High();
}

static void WaitBusy(void)
{
    uint8_t cmd = CMD_READ_STATUS1;
    uint8_t status;
    CS_Low();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    do {
        HAL_SPI_Receive(&hspi1, &status, 1, HAL_MAX_DELAY);
    } while (status & 0x01);
    CS_High();
}

static uint32_t ReadJEDEC(void)
{
    uint8_t cmd = CMD_JEDEC_ID;
    uint8_t id[3] = {0};
    CS_Low();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    // read 3 bytes into the byte array id
    HAL_SPI_Receive(&hspi1, id, 3, HAL_MAX_DELAY);
    CS_High();
    return (id[0] << 16) | (id[1] << 8) | id[2];
}

/**
 * @brief Confirm the onboard flash responds as a Winbond W25Q-family part.
 *
 * CMD_JEDEC_ID = 0x9F returns three bytes: manufacturer (0xEF for Winbond),
 * memory type (0x40 or 0x70), capacity (log2 of the size in bytes).
 */
static uint32_t lastJedecId  = 0;
static bool     unprotectRan = false;

uint32_t W25QXX_LastJedecId(void) { return lastJedecId; }

HAL_StatusTypeDef W25QXX_Init(void)
{
    lastJedecId = ReadJEDEC();

    /*
     * Accepts the W25Q family, not one part number.
     *
     * Matching only 0xEF4015 (the W25Q16BV) would reject every pin-compatible
     * substitute on a board that would work fine. The whole W25Q family is
     * 3-byte addressed with 4096-byte sectors and 256-byte pages, which is all
     * this driver uses, so capacity and series are irrelevant to it:
     *
     * THE CAPACITY BYTE IS log2 OF THE SIZE IN BYTES, so the range is
     * mechanical rather than a list to maintain:
     *
     *     EF 40 11   W25Q10   128 KB
     *     EF 40 12   W25Q20   256 KB
     *     EF 40 13   W25Q40   512 KB
     *     EF 40 14   W25Q80     1 MB   <- seen as a substitute
     *     EF 40 15   W25Q16     2 MB   <- the dev board part
     *     EF 40 16   W25Q32     4 MB
     *     EF 40 17   W25Q64     8 MB
     *     EF 40 18   W25Q128   16 MB
     *     EF 70 1x   W25Qxx-JV, same sizes, newer series, different type byte
     *
     * A manufacturer byte of 0xEF plus a plausible capacity is the real
     * requirement.
     *
     * The floor is deliberately low: a perfectly good W25Q80 must not read as
     * "Flash Fail". The logger needs two 4 KB
     * sectors — logindex and bikeconfig — so anything from 0x11 up is
     * sufficient for THIS firmware. A build that needs real space should check
     * W25QXX_CapacityBytes() rather than relying on this floor.
     *
     * NOT widened to other manufacturers. GigaDevice and Macronix parts are
     * mostly command-compatible, but "mostly" is doing work there and nothing
     * here has been tested against one. Add them when one turns up and the ID
     * is on the screen to read.
     */
    const uint8_t mfg      = (uint8_t)(lastJedecId >> 16);
    const uint8_t memType  = (uint8_t)(lastJedecId >> 8);
    const uint8_t capacity = (uint8_t)(lastJedecId);

    if (mfg != 0xEFu) {
        return HAL_ERROR;
    }
    if (memType != 0x40u && memType != 0x70u) {
        return HAL_ERROR;
    }
    /* 0x11 = 128 KB through 0x18 = 16 MB. Outside that it is not a part this
       decode understands, so treat it as unknown rather than guessing. */
    if (capacity < 0x11u || capacity > 0x18u) {
        return HAL_ERROR;
    }

    /*
     * UNLOCK A CHIP THAT ARRIVED PROTECTED.
     *
     * Parts have been seen arriving with SR1 = 0xBC — SRP0 set and BP2:1:0 =
     * 111, the whole array write-protected. Erase and program are accepted and
     * silently discarded: WriteEnable succeeds, WEL sets, nothing happens.
     * It presents as a working chip that will not keep anything.
     *
     * A factory-new part ships at 0x00, so this only fires on a part that was
     * protected before it got here. Costs one status read per boot otherwise,
     * and specifically does NOT write when there is nothing to clear — the
     * status register is non-volatile and has its own endurance budget.
     *
     * Deliberately silent about failure. If the write does not take, /WP is
     * held low and no amount of retrying will help; the sector writes will
     * fail later and visibly, which is a better place to notice.
     */
    const uint8_t sr = W25QXX_ReadStatus1();

    if ((sr & 0xFCu) != 0u) {
        (void)W25QXX_Unprotect();
        unprotectRan = true;
    }

    return HAL_OK;
}

bool W25QXX_WasUnprotected(void) { return unprotectRan; }

/*
 * Status register 1, read once. Not the polling loop in WaitBusy().
 *
 *   bit 0  BUSY   an erase or program is in progress
 *   bit 1  WEL    write enable latch — MUST be 1 after a WriteEnable, or
 *                 every erase and program is silently discarded
 *   2..4   BP0-2  block protect
 *   bit 5  TB     top/bottom select for the protected region
 *   bit 6  SEC    sector/block protect granularity
 *   bit 7  SRP0   status register protect, pairs with the /WP pin
 */
uint8_t W25QXX_ReadStatus1(void)
{
    uint8_t cmd = CMD_READ_STATUS1;
    uint8_t status = 0;
    CS_Low();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi1, &status, 1, HAL_MAX_DELAY);
    CS_High();
    return status;
}

/*
 * Clear block protection by writing 0x00 to status register 1.
 *
 * SR = 0xBC means SRP0 set, TB set, and BP2:1:0 = 111, which on a W25Q is
 * THE WHOLE ARRAY PROTECTED. Erase and program are accepted and silently
 * discarded — WriteEnable even reports success, the WEL bit sets, and nothing
 * happens. A brand-new part ships with SR = 0x00, so a part reading like this
 * was protected before it arrived.
 *
 * Writing 0x00 clears BP0-2, TB, SEC and SRP0 in one go.
 *
 * MAY NOT WORK, and that is informative. SRP0 = 1 pairs with the /WP pin: if
 * /WP is held low the status register is hardware-locked and this write is
 * ignored. A failure here is therefore the difference between "a previous
 * owner set the protect bits" and "this board holds /WP low", and only the
 * second needs a soldering iron.
 *
 * NON-VOLATILE on these parts, so it only needs doing once per chip.
 */
HAL_StatusTypeDef W25QXX_Unprotect(void)
{
    WriteEnable();

    uint8_t cmd[2] = { CMD_WRITE_STATUS1, 0x00u };
    CS_Low();
    HAL_SPI_Transmit(&hspi1, cmd, 2, HAL_MAX_DELAY);
    CS_High();
    WaitBusy();

    /* Everything except BUSY and WEL must have gone. */
    return ((W25QXX_ReadStatus1() & 0xFCu) == 0u) ? HAL_OK : HAL_ERROR;
}

/*
 * Does a WriteEnable actually arm the chip?
 *
 * An erased NOR cell reads 0xFF, so a sector self-test reading 0x00 after
 * erase means the erase never happened — and the most common reason an erase
 * silently does nothing is that WEL never got set, either because the command
 * is not reaching the part or because block protection is refusing it.
 *
 * Also re-reads the JEDEC ID afterwards. If that still matches what
 * W25QXX_Init() read at boot, the bus is alive and the fault is specific to
 * the write path; if it has stopped working, something broader is wrong.
 */
void W25QXX_WriteEnableSelfTest(uint8_t *srBefore, uint8_t *srAfter,
                                uint32_t *jedecAgain)
{
    if (srBefore != NULL) { *srBefore = W25QXX_ReadStatus1(); }

    WriteEnable();

    if (srAfter != NULL) { *srAfter = W25QXX_ReadStatus1(); }

    if (jedecAgain != NULL) { *jedecAgain = ReadJEDEC(); }
}

/*
 * Erase a sector, write one byte, and hand back what was actually read at each
 * step. No judgement, just the bytes.
 *
 * Exists because a SEED FAIL from W25QXX_ProbeCapacityBytes() — a boolean
 * "the write did not land" — is not enough to act on. Two very different faults
 * produce it — the erase not happening, or the program not happening — and
 * they point at different causes.
 *
 *   afterErase 0xFF, afterWrite 0xA5   both worked
 *   afterErase 0xFF, afterWrite 0xFF   erase worked, PROGRAM did not
 *   afterErase not 0xFF                ERASE did not work
 *
 * Run it at a known-good address and the suspect one and compare.
 */
void W25QXX_SectorSelfTest(uint32_t addr, uint8_t *afterErase, uint8_t *afterWrite)
{
    uint8_t v = 0;

    W25QXX_EraseSector(addr);
    W25QXX_ReadBytes(addr, &v, 1);
    if (afterErase != NULL) { *afterErase = v; }

    uint8_t marker = 0xA5u;
    W25QXX_WritePage(addr, &marker, 1);
    W25QXX_ReadBytes(addr, &v, 1);
    if (afterWrite != NULL) { *afterWrite = v; }
}

/*
 * What size the silicon ACTUALLY is, by address wrap-around.
 *
 * The JEDEC ID is what the chip says about itself. This is what it does. A
 * board reporting EF4014 — W25Q80, 1 MB — on a design specified with a W25Q16,
 * with the chip buried under the daughter board where the package cannot be
 * read, is either a substitute or a corrupt ID read, and only a test of the
 * silicon can tell those apart.
 *
 * HOW IT WORKS. A flash part ignores address bits above its own size, so on a
 * device of D bytes, address A reads physical (A mod D). Seed a marker at a
 * base address, then write a different marker at base + S for increasing
 * powers of two S. The first S that clobbers the base is the device size,
 * because (base + S) mod D == base exactly when D divides S, and the smallest
 * such S is D itself.
 *
 * Base is 0x01F000, the top sector of the smallest part this driver accepts —
 * so it exists on every candidate, and it is nowhere near logindex at
 * 0x000000 or bikeconfig at 0x001000.
 *
 * COSTS UP TO NINE SECTOR ERASES. Typically ~50 ms each, worst case 400 ms, so
 * call it half a second normally and three and a half at the limit. Not
 * something to do on every boot — see the switch in main.c.
 *
 * @return size in bytes, or 0 if nothing wrapped by 16 MB.
 */
uint32_t W25QXX_ProbeCapacityBytes(void)
{
    const uint32_t base       = 0x01F000u;
    const uint8_t  baseMarker = 0xA5u;

    uint8_t readback = 0;

    /*
     * VERIFY THE SEED BEFORE TRUSTING ANY RESULT.
     *
     * 128 KB is the FIRST candidate, and an unverified failed seed write
     * produces exactly that answer for any device: base reads 0xFF, the first
     * comparison fails, and the loop returns immediately. Without this check
     * a broken test and a tiny chip are indistinguishable.
     */
    W25QXX_EraseSector(base);
    uint8_t seed = baseMarker;
    W25QXX_WritePage(base, &seed, 1);

    W25QXX_ReadBytes(base, &readback, 1);
    if (readback != baseMarker) {
        return W25QXX_PROBE_SEED_FAIL;
    }

    uint8_t step = 0;

    for (uint32_t size = 0x20000u; size <= 0x1000000u; size <<= 1, step++) {

        /* Distinct from baseMarker and from each other, so a readback says
           which probe overwrote the base rather than just that one did. */
        uint8_t mark = (uint8_t)(0x10u + step);

        W25QXX_EraseSector(base + size);
        W25QXX_WritePage(base + size, &mark, 1);

        /*
         * Confirm the probe write landed. Without this, a write that silently
         * failed leaves base untouched and the loop concludes "no wrap" — the
         * opposite error to the seed case, and just as invisible.
         *
         * When the probe DOES alias onto base this still reads back as mark,
         * so it does not mask the wrap we are looking for.
         */
        W25QXX_ReadBytes(base + size, &readback, 1);
        if (readback != mark) {
            return W25QXX_PROBE_WRITE_FAIL;
        }

        W25QXX_ReadBytes(base, &readback, 1);
        if (readback != baseMarker) {
            W25QXX_EraseSector(base);   /* leave the scratch sector clean */
            return size;
        }
    }

    W25QXX_EraseSector(base);
    return W25QXX_PROBE_NO_WRAP;
}

uint32_t W25QXX_CapacityBytes(void)
{
    const uint8_t capacity = (uint8_t)(lastJedecId);

    if (capacity < 0x11u || capacity > 0x18u) {
        return 0;
    }
    return 1uL << capacity;
}

void W25QXX_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint8_t cmd[4] = { CMD_READ_DATA, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF };
    CS_Low();
    HAL_SPI_Transmit(&hspi1, cmd, 4, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi1, buf, len, HAL_MAX_DELAY);
    CS_High();
}

void W25QXX_EraseSector(uint32_t addr)
{
    uint8_t cmd[4] = { CMD_SECTOR_ERASE, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF };
    WriteEnable();
    CS_Low();
    HAL_SPI_Transmit(&hspi1, cmd, 4, HAL_MAX_DELAY);
    CS_High();
    WaitBusy();
}

void W25QXX_WritePage(uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint8_t cmd[4] = { CMD_PAGE_PROGRAM, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF };
    WriteEnable();
    CS_Low();
    HAL_SPI_Transmit(&hspi1, cmd, 4, HAL_MAX_DELAY);
    HAL_SPI_Transmit(&hspi1, buf, len, HAL_MAX_DELAY);
    CS_High();
    WaitBusy();
}

void W25QXX_WriteBuffer(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    while (len > 0u) {
        /* Room left in the current page — a chunk never crosses a boundary. */
        uint32_t room  = W25QXX_PAGE_SIZE - (addr % W25QXX_PAGE_SIZE);
        uint32_t chunk = (len < room) ? len : room;

        /* WritePage takes a non-const pointer but only reads the buffer. */
        W25QXX_WritePage(addr, (uint8_t *)buf, chunk);

        addr += chunk;
        buf  += chunk;
        len  -= chunk;
    }
}
