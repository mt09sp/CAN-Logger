/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rtc.h
  * @brief   This file contains all the function prototypes for
  *          the rtc.c file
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
#ifndef __RTC_H__
#define __RTC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern RTC_HandleTypeDef hrtc;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_RTC_Init(void);

/* USER CODE BEGIN Prototypes */

/**
 * @brief Derive the calendar from the log file index.
 *
 * There is no battery on VBAT, so every cold boot starts at the same date and
 * files from different sessions would all carry identical timestamps. The file
 * index is the one thing that IS monotonic across power cycles — it lives in
 * the W25Q — so the clock is synthesised from it:
 *
 *     date/time = RTC_DEFAULT (31 Jan 2026 00:00) + index * 4 hours
 *
 * File 0072 lands 288 hours = 12 days past the base. Not real time, but
 * ordered, distinct and stable, which is what a file listing actually needs.
 *
 * @param index Log file number, e.g. 72 for 0072.DCAN
 */
void RTC_SetFromLogIndex(uint32_t index);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __RTC_H__ */

