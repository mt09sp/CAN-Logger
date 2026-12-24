/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_storage_if.c
  * @version        : v1.0_Cube
  * @brief          : Memory management layer.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_storage_if.h"

/* USER CODE BEGIN INCLUDE */
#include "bsp_driver_sd.h"
#include "sdio.h"          /* hsd, for the raw card state latch */
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* Diagnostic counters — see usbd_storage_if.h. */
volatile uint32_t USBStorage_Reads    = 0;
volatile uint32_t USBStorage_Writes   = 0;
volatile uint32_t USBStorage_Fails    = 0;

volatile uint32_t USBStorage_NotReady = 0;
volatile uint32_t USBStorage_ReadErr  = 0;
volatile uint32_t USBStorage_WriteErr = 0;
volatile uint32_t USBStorage_WaitErr  = 0;

volatile uint32_t USBStorage_LastCardState = 0;

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device.
  * @{
  */

/** @defgroup USBD_STORAGE
  * @brief Usb mass storage device module
  * @{
  */

/** @defgroup USBD_STORAGE_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Private_Defines
  * @brief Private defines.
  * @{
  */

#define STORAGE_LUN_NBR                  1
#define STORAGE_BLK_NBR                  0x10000
#define STORAGE_BLK_SIZ                  0x200

/* USER CODE BEGIN PRIVATE_DEFINES */

/*
 * STORAGE_BLK_NBR / STORAGE_BLK_SIZ above are CubeMX's placeholders and are
 * NOT used — the real geometry is read from the card in STORAGE_GetCapacity_FS().
 * Reporting the placeholder 0x10000 blocks would present Windows with a 32 MB
 * volume regardless of the card fitted.
 */

/*
 * Polled transfer timeout, in ms.
 *
 * Kept short deliberately. These callbacks run in the OTG_FS interrupt, so any
 * time spent here is time the USB stack is not responding to the host. A single
 * 512-byte block at 24 MHz on a 4-bit bus is well under a millisecond; 250 ms is
 * already enormously generous and bounds the damage from a sulking card.
 *
 * NOTE this only works because main.c raises SysTick above OTG_FS before
 * starting USB. HAL timeouts are driven by HAL_GetTick(), and at its default
 * priority 15 SysTick cannot preempt the USB ISR — uwTick would never advance
 * and every HAL timeout in here would be infinite.
 */
#define STORAGE_SD_TIMEOUT_MS   250U

/*
 * Writes need their own, far longer budget.
 *
 * 250 ms was chosen with reads in mind — a few blocks off a card is sub-
 * millisecond. Writes are nothing like that: this project has measured
 * f_sync() stalls of 90-120 ms on the logging path, and a card doing internal
 * garbage collection mid-write can stall for much longer again. sd_diskio.c
 * allows 30 seconds for the same operations.
 *
 * Getting this wrong doesn't just fail the transfer — the host has already
 * committed FAT entries for data that never landed, so the volume comes back
 * needing repair. Better to hold the USB interrupt for a few seconds than to
 * corrupt the card. Windows' own USBSTOR timeout is around 60 s, so this stays
 * well inside it.
 */
#define STORAGE_SD_WRITE_TIMEOUT_MS   5000U

/*
 * Bound for the card-ready spin. A plain iteration count rather than a tick
 * comparison, so it stays finite even if the SysTick arrangement above is ever
 * changed back. Deliberately belt-and-braces: an unbounded spin in here hangs
 * the entire USB stack, which presents as the device enumerating and then
 * failing to start about a minute later.
 */
#define STORAGE_READY_SPINS     5000UL

/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Private_Variables
  * @brief Private variables.
  * @{
  */

/* USER CODE BEGIN INQUIRY_DATA_FS */
/** USB Mass storage Standard Inquiry Data. */
const int8_t STORAGE_Inquirydata_FS[] = {/* 36 */

  /* LUN 0 */
  0x00,
  0x80,
  0x02,
  0x02,
  (STANDARD_INQUIRY_DATA_LEN - 5),
  0x00,
  0x00,
  0x00,
  /*
   * SCSI INQUIRY identity. This is what Windows shows under Disk Drives — it
   * was reading "STM Product USB Device" because these were left at the ST
   * defaults. Separate from the USB string descriptors in usbd_desc.c, which
   * is why both have to be changed to fully rename the device.
   *
   * Field widths are FIXED and unpadded entries corrupt the response:
   *   vendor 8, product 16, revision 4. Pad with spaces, do not shorten.
   */
  'C', 'A', 'N', 'L', 'O', 'G', 'G', 'R', /* Vendor   : 8 bytes  */
  'C', 'A', 'N', '-', 'L', 'o', 'g', 'g', /* Product  : 16 bytes */
  'e', 'r', ' ', 'S', 'D', ' ', ' ', ' ',
  '0', '1', '0' ,'0'                      /* Revision : 4 bytes  */
};
/* USER CODE END INQUIRY_DATA_FS */

/* USER CODE BEGIN PRIVATE_VARIABLES */

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t STORAGE_Init_FS(uint8_t lun);
static int8_t STORAGE_GetCapacity_FS(uint8_t lun, uint32_t *block_num, uint16_t *block_size);
static int8_t STORAGE_IsReady_FS(uint8_t lun);
static int8_t STORAGE_IsWriteProtected_FS(uint8_t lun);
static int8_t STORAGE_Read_FS(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_len);
static int8_t STORAGE_Write_FS(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_len);
static int8_t STORAGE_GetMaxLun_FS(void);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
static int8_t STORAGE_WaitReady(uint32_t timeoutMs);
/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_StorageTypeDef USBD_Storage_Interface_fops_FS =
{
  STORAGE_Init_FS,
  STORAGE_GetCapacity_FS,
  STORAGE_IsReady_FS,
  STORAGE_IsWriteProtected_FS,
  STORAGE_Read_FS,
  STORAGE_Write_FS,
  STORAGE_GetMaxLun_FS,
  (int8_t *)STORAGE_Inquirydata_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the storage unit (medium) over USB FS IP
  * @param  lun: Logical unit number.
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
int8_t STORAGE_Init_FS(uint8_t lun)
{
  /* USER CODE BEGIN 2 */
  UNUSED(lun);

  /*
   * NOT CALLED by this version of the middleware. usbd_msc.c only ever invokes
   * GetMaxLun() from the fops table, so nothing reaches here — do not rely on
   * it to bring the card up.
   *
   * The real initialisation happens in main.c before MX_USB_DEVICE_Init().
   * This is kept only so the fops table stays complete and honest.
   */
  return (BSP_SD_Init() == MSD_OK) ? USBD_OK : USBD_FAIL;
  /* USER CODE END 2 */
}

/**
  * @brief  Returns the medium capacity.
  * @param  lun: Logical unit number.
  * @param  block_num: Number of total block number.
  * @param  block_size: Block size.
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
int8_t STORAGE_GetCapacity_FS(uint8_t lun, uint32_t *block_num, uint16_t *block_size)
{
  /* USER CODE BEGIN 3 */
  UNUSED(lun);

  /* Real geometry from the card, not the CubeMX placeholders. */
  HAL_SD_CardInfoTypeDef info;
  BSP_SD_GetCardInfo(&info);

  if (info.LogBlockNbr == 0U || info.LogBlockSize == 0U)
  {
    return (USBD_FAIL);
  }

  *block_num  = info.LogBlockNbr;
  *block_size = (uint16_t)info.LogBlockSize;

  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief   Checks whether the medium is ready.
  * @param  lun:  Logical unit number.
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
int8_t STORAGE_IsReady_FS(uint8_t lun)
{
  /* USER CODE BEGIN 4 */
  UNUSED(lun);

  /* One call, not two. Calling BSP_SD_GetCardState() to decide and then
     HAL_SD_GetCardState() to latch samples the card twice, so the latched
     value can be the healthy state it recovered into rather than the one that
     caused the failure — which is why CS reported 4 (TRANSFER) for a
     not-ready failure. */
  HAL_SD_CardStateTypeDef cardState = HAL_SD_GetCardState(&hsd);

  if (cardState != HAL_SD_CARD_TRANSFER)
  {
    USBStorage_LastCardState = (uint32_t)cardState;
    USBStorage_NotReady++;
    USBStorage_Fails++;
    return (USBD_FAIL);
  }

  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  Checks whether the medium is write protected.
  * @param  lun: Logical unit number.
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
int8_t STORAGE_IsWriteProtected_FS(uint8_t lun)
{
  /* USER CODE BEGIN 5 */
  UNUSED(lun);

  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Reads data from the medium.
  * @param  lun: Logical unit number.
  * @param  buf: data buffer.
  * @param  blk_addr: Logical block address.
  * @param  blk_len: Blocks number.
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
int8_t STORAGE_Read_FS(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_len)
{
  /* USER CODE BEGIN 6 */
  UNUSED(lun);

  /*
   * Polled, not the _DMA variant, on purpose. buf points into the MSC class's
   * bot_data[] which is a uint8_t array inside a struct — its 4-byte alignment
   * isn't guaranteed, and SDIO DMA requires it. The polled path does word
   * accesses, which the M4 handles unaligned. Moving to DMA later would need an
   * aligned bounce buffer.
   */
  USBStorage_Reads++;

  if (BSP_SD_ReadBlocks((uint32_t *)(void *)buf, blk_addr, blk_len,
                        STORAGE_SD_TIMEOUT_MS) != MSD_OK)
  {
    /*
     * One retry after letting the card settle.
     *
     * An RX overrun leaves the card in SENDING, so the failure is contagious —
     * everything after it fails until the card gets back to TRANSFER. Without
     * a retry the first transient kills the whole mount: observed as eight
     * consecutive read failures and no partition.
     *
     * Bounded by STORAGE_WaitReady(), which matters because this runs in the
     * OTG_FS interrupt.
     */
    (void)STORAGE_WaitReady(STORAGE_SD_TIMEOUT_MS);

    if (BSP_SD_ReadBlocks((uint32_t *)(void *)buf, blk_addr, blk_len,
                          STORAGE_SD_TIMEOUT_MS) != MSD_OK)
    {
      USBStorage_ReadErr++;
      USBStorage_Fails++;
      return (USBD_FAIL);
    }
  }

  /*
   * No readiness wait on the success path — deliberately.
   *
   * HAL_SD_ReadBlocks() is the blocking variant: it already waits for DATAEND
   * and issues CMD12 on multi-block reads, so the card is back in TRANSFER by
   * the time it returns. Polling CMD13 again afterwards was pure overhead, and
   * it ran inside the OTG_FS interrupt on every single transfer.
   *
   * It cost roughly half the throughput — 7.7 MB was taking 16 s (481 kB/s)
   * against a Full Speed ceiling near 1 MB/s, with ~4.5 ms per transfer
   * unaccounted for after allowing for USB transmit, the SD read and the
   * CBW/CSW round trips.
   *
   * Writes still wait: those genuinely need card programming time. And the
   * retry path above still waits, because that is the case where the card
   * really is stuck. If this was wrong, USBStorage_ReadErr will climb — the
   * retry is what makes removing it safe to try.
   */
  return (USBD_OK);
  /* USER CODE END 6 */
}

/**
  * @brief  Writes data into the medium.
  * @param  lun: Logical unit number.
  * @param  buf: data buffer.
  * @param  blk_addr: Logical block address.
  * @param  blk_len: Blocks number.
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
int8_t STORAGE_Write_FS(uint8_t lun, uint8_t *buf, uint32_t blk_addr, uint16_t blk_len)
{
  /* USER CODE BEGIN 7 */
  UNUSED(lun);

  USBStorage_Writes++;

  if (BSP_SD_WriteBlocks((uint32_t *)(void *)buf, blk_addr, blk_len,
                         STORAGE_SD_WRITE_TIMEOUT_MS) != MSD_OK)
  {
    USBStorage_WriteErr++;
    USBStorage_Fails++;
    return (USBD_FAIL);
  }

  /*
   * Must not return until the card has finished programming, or the host's
   * next command lands on a busy card.
   *
   * Uses the long write budget, not the read one. A card can sit in
   * PROGRAMMING well past 250 ms, and giving up early reports a failure for a
   * write that was actually in progress — which is worse than waiting, because
   * the host has already committed the metadata.
   */
  if (STORAGE_WaitReady(STORAGE_SD_WRITE_TIMEOUT_MS) != USBD_OK)
  {
    USBStorage_WaitErr++;
    USBStorage_Fails++;
    return (USBD_FAIL);
  }

  return (USBD_OK);
  /* USER CODE END 7 */
}

/**
  * @brief  Returns the Max Supported LUNs.
  * @param  None
  * @retval Lun(s) number.
  */
int8_t STORAGE_GetMaxLun_FS(void)
{
  /* USER CODE BEGIN 8 */
  return (STORAGE_LUN_NBR - 1);
  /* USER CODE END 8 */
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/*
 * Bounded wait for the card to return to the transfer state.
 *
 * Returns USBD_FAIL rather than spinning forever. Failing a single SCSI command
 * makes the host retry or report an error; hanging in here kills the USB stack
 * outright and the device just stops answering.
 */
static int8_t STORAGE_WaitReady(uint32_t timeoutMs)
{
  /*
   * Tick-based rather than a spin count, because a write can leave the card in
   * PROGRAMMING for far longer than a read ever will and the two need very
   * different budgets. Safe here only because main.c raises SysTick above
   * OTG_FS before starting USB — otherwise uwTick would not advance inside
   * this interrupt and the timeout would never expire.
   */
  uint32_t start = HAL_GetTick();

  while (BSP_SD_GetCardState() != SD_TRANSFER_OK)
  {
    if ((HAL_GetTick() - start) >= timeoutMs)
    {
      /* Latch WHY, not just that it failed. BSP_SD_GetCardState() collapses
         everything to OK/BUSY and throws away the reason. */
      USBStorage_LastCardState = (uint32_t)HAL_SD_GetCardState(&hsd);
      return (USBD_FAIL);
    }
  }

  return (USBD_OK);
}

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */

