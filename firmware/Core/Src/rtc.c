/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rtc.c
  * @brief   This file provides code for the configuration
  *          of the RTC instances.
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
#include "rtc.h"
#include <stdbool.h>
/* USER CODE BEGIN 0 */

/*
 * Written to backup register DR0 once the calendar has been seeded. Any other
 * value (including the 0 a cold backup domain powers up with) means "not set".
 * Arbitrary but distinctive, so random RAM contents are unlikely to match.
 */
#define RTC_SEEDED_MAGIC   0x32F2u

/* Cold-start default, in BCD. Only used when DR0 says the calendar has never
   been seeded. 31 Jan 2026 is a Saturday. */
#define RTC_DEFAULT_YEAR   0x26   /* 2026 */
#define RTC_DEFAULT_MONTH  RTC_MONTH_JANUARY
#define RTC_DEFAULT_DATE   0x31
#define RTC_DEFAULT_WDAY   RTC_WEEKDAY_SATURDAY

/* USER CODE END 0 */

RTC_HandleTypeDef hrtc;

/* RTC init function */
void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */

  /*
   * Seed the calendar once, not on every boot.
   *
   * Backup register DR0 lives in the backup domain, which survives a reset. So
   * a reset partway through a session — debugger, watchdog, brownout — doesn't
   * rewind the clock and leave rotated files looking out of order.
   *
   * NOT VERIFIED ON HARDWARE: whether VBAT is tied to VDD on this dev board.
   * If it is, the calendar survives resets but not a true power-off. If VBAT is
   * floating, this guard does nothing useful but costs nothing either.
   */
  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0) == RTC_SEEDED_MAGIC)
  {
    return;   /* already running — leave the time alone */
  }

  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x0;
  sTime.Minutes = 0x0;
  sTime.Seconds = 0x0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 0x1;
  sDate.Year = 0x0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /*
   * The generated block above hardcodes 01/01/2000. Overriding it here rather
   * than editing those lines keeps the change through a CubeMX regen — set it
   * in CubeMX as well if you'd rather have one source of truth.
   *
   * Time is left at 00:00:00 from above; only the date needs correcting.
   */
  sDate.WeekDay = RTC_DEFAULT_WDAY;
  sDate.Month   = RTC_DEFAULT_MONTH;
  sDate.Date    = RTC_DEFAULT_DATE;
  sDate.Year    = RTC_DEFAULT_YEAR;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }

  /* Mark the calendar as seeded so the check above skips it next time. */
  HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, RTC_SEEDED_MAGIC);

  /* USER CODE END RTC_Init 2 */

}

void HAL_RTC_MspInit(RTC_HandleTypeDef* rtcHandle)
{

  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(rtcHandle->Instance==RTC)
  {
  /* USER CODE BEGIN RTC_MspInit 0 */

  /* USER CODE END RTC_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_RTC;
    PeriphClkInitStruct.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* RTC clock enable */
    __HAL_RCC_RTC_ENABLE();
  /* USER CODE BEGIN RTC_MspInit 1 */

  /* USER CODE END RTC_MspInit 1 */
  }
}

void HAL_RTC_MspDeInit(RTC_HandleTypeDef* rtcHandle)
{

  if(rtcHandle->Instance==RTC)
  {
  /* USER CODE BEGIN RTC_MspDeInit 0 */

  /* USER CODE END RTC_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_RTC_DISABLE();
  /* USER CODE BEGIN RTC_MspDeInit 1 */

  /* USER CODE END RTC_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* Hours of synthetic clock advance per log file. */
#define RTC_HOURS_PER_FILE   4U

/*
 * Civil date <-> day count, after Howard Hinnant's algorithms. Epoch is
 * 1970-01-01 = day 0.
 *
 * Needed because index * 4 hours rolls past month and year boundaries — file
 * 0072 is 12 days out, file 0999 is over 166 days. Incrementing a date field
 * and patching up month lengths and leap years by hand is where this sort of
 * thing quietly goes wrong, so it converts to a day count, adds, and converts
 * back.
 */
static int32_t RTC_DaysFromCivil(int32_t y, uint32_t m, uint32_t d)
{
	y -= (m <= 2U) ? 1 : 0;

	const int32_t  era = ((y >= 0) ? y : (y - 399)) / 400;
	const uint32_t yoe = (uint32_t)(y - era * 400);                        /* 0..399   */
	const uint32_t doy = (153U * (m + ((m > 2U) ? -3U : 9U)) + 2U) / 5U + d - 1U;
	const uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;         /* 0..146096 */

	return era * 146097 + (int32_t)doe - 719468;
}

static void RTC_CivilFromDays(int32_t z, int32_t *y, uint32_t *m, uint32_t *d)
{
	z += 719468;

	const int32_t  era = ((z >= 0) ? z : (z - 146096)) / 146097;
	const uint32_t doe = (uint32_t)(z - era * 146097);                     /* 0..146096 */
	const uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
	const int32_t  yr  = (int32_t)yoe + era * 400;
	const uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);       /* 0..365   */
	const uint32_t mp  = (5U * doy + 2U) / 153U;                           /* 0..11    */
	const uint32_t dy  = doy - (153U * mp + 2U) / 5U + 1U;                 /* 1..31    */
	const uint32_t mn  = mp + ((mp < 10U) ? 3U : (uint32_t)-9);

	*y = yr + ((mn <= 2U) ? 1 : 0);
	*m = mn;
	*d = dy;
}

/*
 * Is the clock still sitting on the cold-start default?
 *
 * If a battery ever goes on VBAT the RTC keeps real time, and synthesising a
 * date from the file index would destroy it. Without a battery, every cold boot
 * lands on the default and the index is all we have.
 *
 * One hour of slack: without a battery the clock reads the default plus however
 * long boot took, i.e. seconds. An hour is generous margin and still can't be
 * reached by any synthesised value, since the smallest non-zero index is
 * already 4 hours out.
 */
#define RTC_DEFAULT_PROXIMITY_HOURS   1U

static bool RTC_IsNearDefault(void)
{
	RTC_TimeTypeDef sTime = {0};
	RTC_DateTypeDef sDate = {0};

	/* Time before date — reading RTC_TR locks the shadow registers until
	   RTC_DR is read. */
	if (HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK) return false;
	if (HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN) != HAL_OK) return false;

	const int32_t nowDays  = RTC_DaysFromCivil((int32_t)sDate.Year + 2000,
	                                           sDate.Month, sDate.Date);
	const int32_t baseDays = RTC_DaysFromCivil(2026, 1, 31);

	const int32_t nowHours  = nowDays  * 24 + (int32_t)sTime.Hours;
	const int32_t baseHours = baseDays * 24;

	int32_t diff = nowHours - baseHours;
	if (diff < 0) diff = -diff;

	return (diff <= (int32_t)RTC_DEFAULT_PROXIMITY_HOURS);
}

void RTC_SetFromLogIndex(uint32_t index)
{
	RTC_TimeTypeDef sTime = {0};
	RTC_DateTypeDef sDate = {0};

	/*
	 * Decided once, on the first call, and remembered.
	 *
	 * It has to be cached: this runs again on every file rotation, and by then
	 * the clock has already been moved away from the default by the first call.
	 * Re-testing proximity would see a "real" clock and stop synthesising after
	 * the first file.
	 *
	 *  -1 not yet decided,  0 real clock present,  1 ours to synthesise
	 */
	static int8_t clockIsSynthetic = -1;
	static bool   alreadyApplied   = false;

	/*
	 * Once per power-up, at boot, and never again.
	 *
	 * Within a session the clock must run CONTINUOUSLY so rotated files are
	 * contiguous in real elapsed time. Five rotations while probing the bike
	 * over half an hour should read as half an hour of files, not twenty hours.
	 *
	 * The index only sets the STARTING point — where this session sits relative
	 * to previous ones. After that it's just a clock.
	 */
	if (alreadyApplied) {
		return;
	}

	if (clockIsSynthetic < 0) {
		clockIsSynthetic = RTC_IsNearDefault() ? 1 : 0;
	}

	if (clockIsSynthetic == 0) {
		/* Something is keeping real time. Leave it alone, permanently. */
		alreadyApplied = true;
		return;
	}

	alreadyApplied = true;

	/* Base is the same cold-start default MX_RTC_Init() uses, so index 0 lands
	   exactly on it and nothing moves if there are no files yet. */
	const int32_t baseDays = RTC_DaysFromCivil(2026, 1, 31);

	const uint32_t totalHours = index * RTC_HOURS_PER_FILE;

	int32_t  y;
	uint32_t m;
	uint32_t d;
	RTC_CivilFromDays(baseDays + (int32_t)(totalHours / 24U), &y, &m, &d);

	sTime.Hours          = (uint8_t)(totalHours % 24U);
	sTime.Minutes        = 0U;
	sTime.Seconds        = 0U;
	sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
	sTime.StoreOperation = RTC_STOREOPERATION_RESET;

	if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK)
	{
		return;
	}

	/* Weekday is not derived by the hardware, it has to be supplied. Day 0 of
	   the epoch (1970-01-01) was a Thursday, and HAL uses ISO numbering with
	   Monday = 1, so the +3 lines the two up. */
	const int32_t days = baseDays + (int32_t)(totalHours / 24U);

	sDate.WeekDay = (uint8_t)(((days + 3) % 7) + 1);
	sDate.Month   = (uint8_t)m;
	sDate.Date    = (uint8_t)d;
	sDate.Year    = (uint8_t)(y - 2000);   /* RTC year is an offset from 2000 */

	(void)HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
}

/* USER CODE END 1 */

