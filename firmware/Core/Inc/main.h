/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/*
 * FIRMWARE VERSION — the single source for the whole stack. The per-file log
 * header carries the two numbers; the boot screen shows the string. Bump here
 * and nowhere else.
 *
 * Plain integers, no 'u' suffix, so the stringify gives "0.1" not "0u.1u".
 */
#define FW_VERSION_MAJOR    0
#define FW_VERSION_MINOR    1

#define FW_STR_(a, b)       #a "." #b
#define FW_STR(a, b)        FW_STR_(a, b)
#define FW_VERSION_STRING   FW_STR(FW_VERSION_MAJOR, FW_VERSION_MINOR)

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

void USB_MODE_MAIN_LOOP(void);
/* KLINE_MODE_MAIN_LOOP() is declared in custom/kline.h, which owns the type
   it takes. main.c includes it. */


/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LL_DISABLED_Pin GPIO_PIN_3
#define LL_DISABLED_GPIO_Port GPIOE
#define BL_SW_Pin GPIO_PIN_5
#define BL_SW_GPIO_Port GPIOE
#define KL_DISABLED_Pin GPIO_PIN_13
#define KL_DISABLED_GPIO_Port GPIOC
#define WAKE_BTN_Pin GPIO_PIN_0
#define WAKE_BTN_GPIO_Port GPIOA
#define WAKE_BTN_EXTI_IRQn EXTI0_IRQn
#define ONBOARD_LED_Pin GPIO_PIN_1
#define ONBOARD_LED_GPIO_Port GPIOA
#define L_LINE_Pin GPIO_PIN_7
#define L_LINE_GPIO_Port GPIOA
#define L_LINE_EXTI_IRQn EXTI9_5_IRQn
#define TFT_DC_Pin GPIO_PIN_5
#define TFT_DC_GPIO_Port GPIOC
#define BL_DIRECT_Pin GPIO_PIN_1
#define BL_DIRECT_GPIO_Port GPIOB
#define PB_3_Pin GPIO_PIN_8
#define PB_3_GPIO_Port GPIOE
#define PB_3_EXTI_IRQn EXTI9_5_IRQn
#define DIP_1_Pin GPIO_PIN_10
#define DIP_1_GPIO_Port GPIOE
#define DIP_1_EXTI_IRQn EXTI15_10_IRQn
#define I2C_INT1_9250_Pin GPIO_PIN_13
#define I2C_INT1_9250_GPIO_Port GPIOE
#define I2C_INT1_9250_EXTI_IRQn EXTI15_10_IRQn
#define I2C_INT2_Pin GPIO_PIN_15
#define I2C_INT2_GPIO_Port GPIOE
#define I2C_INT2_EXTI_IRQn EXTI15_10_IRQn
#define TFT_CS_Pin GPIO_PIN_12
#define TFT_CS_GPIO_Port GPIOB
#define TFT_RST_Pin GPIO_PIN_14
#define TFT_RST_GPIO_Port GPIOB
#define I2C_EN_Pin GPIO_PIN_10
#define I2C_EN_GPIO_Port GPIOD
#define DIP_3_Pin GPIO_PIN_11
#define DIP_3_GPIO_Port GPIOD
#define DIP_3_EXTI_IRQn EXTI15_10_IRQn
#define DIP_2_Pin GPIO_PIN_12
#define DIP_2_GPIO_Port GPIOD
#define DIP_2_EXTI_IRQn EXTI15_10_IRQn
#define LED_3_Pin GPIO_PIN_13
#define LED_3_GPIO_Port GPIOD
#define PB_2_Pin GPIO_PIN_14
#define PB_2_GPIO_Port GPIOD
#define PB_2_EXTI_IRQn EXTI15_10_IRQn
#define FAKE_SD_CARD_Pin GPIO_PIN_6
#define FAKE_SD_CARD_GPIO_Port GPIOC
#define FLASH_CS_Pin GPIO_PIN_15
#define FLASH_CS_GPIO_Port GPIOA
#define V0_PB_Pin GPIO_PIN_3
#define V0_PB_GPIO_Port GPIOD
#define V0_PB_EXTI_IRQn EXTI3_IRQn
#define LED_1_Pin GPIO_PIN_8
#define LED_1_GPIO_Port GPIOB
#define LED_2_Pin GPIO_PIN_9
#define LED_2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
