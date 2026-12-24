/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_storage_if.h
  * @version        : v1.0_Cube
  * @brief          : Header for usbd_storage_if.c file.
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

/* Define to prevent recursive inclusion -------------------------------------*/

#ifndef __USBD_STORAGE_IF_H__
#define __USBD_STORAGE_IF_H__

#ifdef __cplusplus
 extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "usbd_msc.h"

/* USER CODE BEGIN INCLUDE */

/* USER CODE END INCLUDE */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief For Usb device.
  * @{
  */

/** @defgroup USBD_STORAGE USBD_STORAGE
  * @brief Header file for the usb_storage_if.c file
  * @{
  */

/** @defgroup USBD_STORAGE_Exported_Defines USBD_STORAGE_Exported_Defines
  * @brief Defines.
  * @{
  */

/* USER CODE BEGIN EXPORTED_DEFINES */

/* USER CODE END EXPORTED_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Exported_Types USBD_STORAGE_Exported_Types
  * @brief Types.
  * @{
  */

/* USER CODE BEGIN EXPORTED_TYPES */

/*
 * Live counters for the USB-mode diagnostic display. Written from the OTG_FS
 * interrupt, read from the main loop — 32-bit aligned, so reads are atomic on
 * Cortex-M4 and no guarding is needed.
 *
 * These answer the question the event log can't: is the host actually issuing
 * SCSI commands, and are they succeeding? Zero reads means nothing is reaching
 * the storage layer at all.
 */
extern volatile uint32_t USBStorage_Reads;
extern volatile uint32_t USBStorage_Writes;
extern volatile uint32_t USBStorage_Fails;    /* total, all three below */

/* Broken out, because a lumped total can't tell these apart and they point at
   completely different faults:
     NotReady - the card isn't in TRANSFER state when the host polls
     ReadErr  - BSP_SD_ReadBlocks() itself returned an error
     WaitErr  - the post-transfer readiness spin timed out                     */
extern volatile uint32_t USBStorage_NotReady;
extern volatile uint32_t USBStorage_ReadErr;
extern volatile uint32_t USBStorage_WriteErr;
extern volatile uint32_t USBStorage_WaitErr;

/* Last HAL_SD_CardStateTypeDef seen when the card was NOT in TRANSFER.
   Latching it turns "the card wasn't ready" into "the card was in state N",
   which is the difference between busy, fallen out of transfer, and errored.
     1 READY  2 IDENT  3 STANDBY  4 TRANSFER  5 SENDING
     6 RECV   7 PROG   8 DISCONNECTED       0xFF ERROR                        */
extern volatile uint32_t USBStorage_LastCardState;

/* USER CODE END EXPORTED_TYPES */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Exported_Macros USBD_STORAGE_Exported_Macros
  * @brief Aliases.
  * @{
  */

/* USER CODE BEGIN EXPORTED_MACRO */

/* USER CODE END EXPORTED_MACRO */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Exported_Variables USBD_STORAGE_Exported_Variables
  * @brief Public variables.
  * @{
  */

/** STORAGE Interface callback. */
extern USBD_StorageTypeDef USBD_Storage_Interface_fops_FS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_STORAGE_Exported_FunctionsPrototype USBD_STORAGE_Exported_FunctionsPrototype
  * @brief Public functions declaration.
  * @{
  */

/* USER CODE BEGIN EXPORTED_FUNCTIONS */

/* USER CODE END EXPORTED_FUNCTIONS */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* __USBD_STORAGE_IF_H__ */

