/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "can.h"
#include "dma.h"
#include "fatfs.h"
#include "i2c.h"
#include "rtc.h"
#include "sdio.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/*
 * main.c uses strcpy() and snprintf() directly, so it includes their headers
 * itself rather than relying on someone else's header chain.
 */
#include <string.h>
#include <stdio.h>

#include "st7735.h"
#include "fonts.h"
#include "display.h"
#include "canlog.h"
#include "modeconfig.h"
#include "w25qxx.h"
#include "sdwriter.h"
#include "logindex.h"
#include "kline.h"
#include "filter.h"
#include "bikeconfig.h"
#include "buttons.h"
#include "appmode.h"
/* Not in the generated block because the USB init call is suppressed in
   CubeMX; MX_USB_DEVICE_Init() is called here only for DIP_3 (USB mode). */
#include "usb_device.h"
/* BSP_SD_Init() / BSP_SD_GetCardInfo() for USB drive mode — the card is not
   otherwise initialised on that path. */
#include "bsp_driver_sd.h"
/* USBStorage_Reads / _Writes / _Fails for the USB-mode diagnostic display. */
#include "usbd_storage_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define RESET_HOLD_MS 5000

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* Defined in usb_device.c. CubeMX doesn't declare it in usb_device.h, which is
   why usbd_storage_if.c carries its own extern for the same handle. Needed here
   to read dev_state for the USB-mode diagnostic display. */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_SDIO_SD_Init();
  MX_SPI1_Init();
  MX_I2C1_Init();
  MX_RTC_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_FATFS_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM9_Init();
  MX_TIM5_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */

  	bool isReset = false;
  	bool didStartupFail = false;

	// Filename index reset: hold S3 (PB_3) at boot. Deliberately NOT S2 — S2
	// is the one that gets pressed habitually for start/stop, and this path
	// erases the stored filename index. Countdown is shown on LED_1 (TIM4
	// CH3), since the dev board's PA1 LED is covered by the daughter board.
	if (HAL_GPIO_ReadPin(PB_3_GPIO_Port, PB_3_Pin) == GPIO_PIN_RESET) {
		// Button held at boot — give the user a visible countdown via the LED
		// (fills up over 5s) so it's obvious a reset is in progress, and safe
		// to release early to cancel with no action taken.
		uint32_t holdStart = HAL_GetTick();
		bool completedHold = true;

		while (HAL_GetTick() - holdStart < RESET_HOLD_MS) {
			if (HAL_GPIO_ReadPin(PB_3_GPIO_Port, PB_3_Pin) == GPIO_PIN_SET) {
				completedHold = false;  // released early — abort, no reset
				break;
			}
			uint32_t elapsed = HAL_GetTick() - holdStart;
			uint32_t brightness = (elapsed * 999) / RESET_HOLD_MS;  // ramps 0→999 over 5s
			__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, brightness);
		}

		if (completedHold) {
			isReset = true;

			// clear the filename
			W25QXX_EraseSector(LOGINDEX_FLASH_ADDR);

			// Flash now reads as blank; LogIndex_ResolveFilename() will treat this
			// as "nothing stored" and start checking from 0001.DCAN normally —
			// existing logic already handles skipping past any files still on
			// the card from a previous bike's session.
			for (int i = 0; i < 6; i++) {  // quick triple-blink = "reset done" confirmation
				__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, (i % 2) ? 0 : 999);
				HAL_Delay(250);
			}
		}
		__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);  // LED off, resume normal boot
	}



  SystemMode_t sysMode;
  ModeConfig_Read(&sysMode);

  /* Before anything resolves a filename: K-line files are NNNN.KLIN, one
     numbering sequence shared with the CAN files. */
  LogIndex_SetExtension(sysMode.kline_mode ? "KLIN" : "DCAN");

  // timer starts

  /*
   * TIM5 is the 64-bit timestamp clock, and this is its ONLY start. It must
   * be the _IT variant: the update interrupt counts the 2^32 us wraps.
   *
   * Start it exactly once. HAL refuses a second start on a handle that is no
   * longer READY and returns HAL_ERROR — so starting it here with plain
   * HAL_TIM_Base_Start() and "adding" the interrupt later with
   * HAL_TIM_Base_Start_IT() would silently leave the update interrupt
   * disabled. tim5_overflow_count would then stay 0 and UIF stay set after
   * the first wrap; CANLog_GetUs()'s "wrap pending" branch would supply the
   * missing 2^32 only while the counter is below 2^31, so timestamps would
   * step back 2^32 us (6442.45 s -> 2147.48 s) for half of each 71.6-minute
   * cycle.
   *
   * CANLog_Init() and KLine_Init() therefore ASSERT the interrupt is on
   * rather than starting it.
   *
   * No UIF clear needed first: HAL's TIM_Base_SetConfig sets URS around its
   * UG so init does not raise UIF (stm32f4xx_hal_tim.c), and timestamps start
   * near 0 — a set UIF would read +71.6 min at boot.
   */
  if (HAL_TIM_Base_Start_IT(&htim5) != HAL_OK) {
    Error_Handler();
  }

  /* Every HAL start is checked. An ignored HAL_ERROR can leave a subsystem
     silently dead (as above, for TIM5). These can only fail on a code or
     CubeMX bug (handle or channel not READY), which is deterministic — so it
     halts on the first bench power-up, not mid-ride. Error_Handler() is a
     silent hang: a frozen boot screen means look here. */

  // BL direct timer
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK) { Error_Handler(); }
  // BL switched timer
  if (HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1) != HAL_OK) { Error_Handler(); }
  // onboard led TIMERS
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK) { Error_Handler(); }
  // pwm led TIMERS
  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK) { Error_Handler(); }

  HAL_Delay(1);

  // LED INIT
  // onboard LED — visible when the unit is in a clear case. Lamp-test it
  // with the rest; canlog.c takes ownership from CANLog_Init() onwards and
  // drives it as the spam-gate discard indicator.
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 999);
  // LED 1
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 999);
  // LED 2
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 999);
  // LED 3
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 999);


	// backlight switched (PE5  T9 CH1)
	__HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 0);  // Backlight off until the startup screen is drawn
	//-------------------


  char filename[16] = {0}; // Fills the entire array with null terminators (\0)

  HAL_Delay(1);

  /*
   * DIP_3 at boot selects USB mass-storage mode, and it forks the whole boot
   * here rather than later.
   *
   * USB mode shares nothing with logging below this point: no flash index, no
   * filename resolution, no FatFs mount, no CAN. Mounting FatFs would be
   * actively harmful — MSC hands the host raw block access, and two writers on
   * one card corrupts it.
   *
   * The USB stack is entirely interrupt-driven from OTG_FS, so the empty loop
   * really is all that's needed. One-way until power-cycle; flipping DIP_3 back
   * does nothing, because handing the card back while Windows still has FAT
   * structures cached is how you lose files.
   */
  if (sysMode.usb_drive_mode) {
	  USB_MODE_MAIN_LOOP();
  }
  // END OF USB

  Display_ShowStartup(&sysMode, filename);
  __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 999);  // Backlight full on

  if (W25QXX_Init() != HAL_OK) {
      /*
       * SHOW THE ID. "Flash Fail" alone cannot tell a missing chip from a
       * working one that reports a different part number, and on a new board
       * the second is the likely case — the W25Q family is pin-compatible and
       * substitutions are routine.
       *
       *   000000 / FFFFFF   nothing answering: wiring, power, CS, or SPI
       *   EFxxxx            a Winbond part this build does not accept yet
       *   anything else     another manufacturer
       */
      char idLine[18];
      snprintf(idLine, sizeof(idLine), "Flash? %06lX",
               (unsigned long)W25QXX_LastJedecId());

	    ST7735_WriteString(2,  GetDisplayLine(6), idLine, Font_7x10, ST7735_RED, ST7735_BLACK);
  }
  else if (W25QXX_WasUnprotected()) {
	    /*
	     * The part arrived with its block-protect bits set and W25QXX_Init()
	     * has just cleared them. Worth saying out loud rather than silently
	     * fixing: a chip shipped locked is a chip that has had a previous life,
	     * and that is something to know about a board on day one.
	     *
	     * One-off. The status register write is non-volatile, so the next boot
	     * says "Flash OK!" like any other.
	     */
	    ST7735_WriteString(2,  GetDisplayLine(6), "Flash OK (unlockd)", Font_7x10, ST7735_YELLOW, ST7735_BLACK);
  }
  else {
	    ST7735_WriteString(2,  GetDisplayLine(6), "Flash OK!", Font_7x10, ST7735_GREEN, ST7735_BLACK);
  }


  /*
   * Which bike, from its own flash sector. Must follow W25QXX_Init() and
   * precede CANLog_Init(), which starts the poll against whatever this loads.
   *
   * A flash failure above is not fatal here: BikeConfig_Init() falls back to
   * BIKE_AUTO on anything it cannot read, which is the safe answer — no
   * transmission until the bus identifies itself.
   */
  BikeConfig_Init();

  /*
   * Frame filter: loads the effective profile's slot from flash. After the
   * bike config (it needs the profile) and BEFORE the boot log opens, so the
   * first file records the filter state too. CAN mode only — K-line never
   * filters, and every filter entry point is a no-op without this call.
   */
  if (!sysMode.kline_mode) {
	  Filter_Init(&sysMode);
  }

  /*
   * Repaint the mode block, because Display_ShowStartup() ran ~20 lines above
   * this and painted it with whatever BikeConfig held BEFORE the load — which
   * is always BIKE_AUTO.
   *
   * Without the repaint the boot screen would lie about the selection. The
   * behaviour would still be right, since CANLog_Init() below picks up the
   * loaded value, but every power cycle would LOOK like the saved bike had
   * been lost.
   *
   * Repainting here rather than moving the flash init above the display: the
   * "Flash Fail" / "Flash OK" messages are written after the startup screen
   * precisely because the startup screen clears the panel, and reordering that
   * would silently drop them.
   */
  Display_Mode(&sysMode);

  LogIndexResult_t bootResolve = { LOGINDEX_FOUND, 0, 0, 0 };

  HAL_StatusTypeDef sdStatus = SD_Mount();

  if (sdStatus == HAL_OK) {
	  uint32_t clusterSizeBytes = SDFatFS.csize * 512;

	  ST7735_WriteString(2,  GetDisplayLine(7), "SD OK!", Font_7x10, ST7735_GREEN, ST7735_BLACK);

		if (clusterSizeBytes >= 32768) {
			char clusterMsg[24];
			snprintf(clusterMsg, sizeof(clusterMsg), "Cluster: %luKB", (unsigned long)(clusterSizeBytes / 1024));

			ST7735_WriteString(2, GetDisplayLine(11), "Cluster size high", Font_7x10, ST7735_RED, ST7735_BLACK);
			ST7735_WriteString(2, GetDisplayLine(12), clusterMsg, Font_7x10, ST7735_RED, ST7735_BLACK);
		}

	  /*
	   * Filename selection, in outline: read the last-used name from flash and
	   * check it on the card. An existing empty file is reused without
	   * incrementing. A missing file at the stored number is stepped past
	   * (it may have held data before the card was emptied). An existing
	   * non-empty file is stepped past and flash updated.
	   */

	  /*
	   * Resolve and open through appmode, not here. It is the single
	   * acquisition rule shared with rotation and idle-wake — three separate
	   * implementations of "find me a usable file" is three chances for them to
	   * disagree about what counts as reusable.
	   *
	   * Bounded scan: if the card carries so many files that none can be placed
	   * within the allowance, nothing is opened and AppMode_Init() brings the
	   * logger up paused.
	   *
	   * The clock is synthesised from the index inside LogIndex_Resolve(),
	   * immediately before the file is created — the only point where the index
	   * is known and the file doesn't exist yet.
	   */
	  bootResolve = AppMode_OpenBootLog(&sysMode, filename, sizeof(filename));

	  if (bootResolve.status == LOGINDEX_ABORTED) {
		  strcpy(filename, "NO SLOT");
	  }

  } else {
	  ST7735_WriteString(2,  GetDisplayLine(7), "SD Fail :(", Font_7x10, ST7735_RED, ST7735_BLACK);
      strcpy(filename, "SD FAIL");
      didStartupFail = true;
  }


  Display_FileName(filename);
  HAL_Delay(1);

  if(isReset){
	  ST7735_WriteString(2,  GetDisplayLine(8), "SD Reset.", Font_7x10, ST7735_YELLOW, ST7735_BLACK);
	  ST7735_WriteString(2,  GetDisplayLine(9), "Restart to use", Font_7x10, ST7735_YELLOW, ST7735_BLACK);
	  while(1) {

	  }
  }

  if(didStartupFail){
	  ST7735_WriteString(2,  GetDisplayLine(8), "Start up failed.", Font_7x10, ST7735_RED, ST7735_BLACK);
	  while(1) {

	  }
  }

  /*
   * K-LINE MODE FORKS HERE and does not return. Everything above is shared —
   * flash, bike config, SD mount, the boot log with its header — and
   * everything below is CAN. CANLog_Init() never runs, so no CAN peripheral
   * is initialised, no poll, no scan, no CAN menu. See kline.h.
   */
  if (sysMode.kline_mode) {
	  KLINE_MODE_MAIN_LOOP(&sysMode);
  }

  CANLog_Init(sysMode.can_active);

  Buttons_Init();
  AppMode_Init(&sysMode, &bootResolve);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  // Detection: decides whether a clean press happened. Knows nothing
	  // about logging.
	  Buttons_Poll();

	  // Action: decides what a press means for the current state. Knows
	  // nothing about debounce.
	  AppMode_Process();

	  // Filter: applies profile/Auto/toggle changes, spools the rule table
	  // into a new file, emits periodic drop counts. Cheap when idle.
	  Filter_Service();

	  // 64-bit timestamp clock self-check: repairs and logs a stopped
	  // counter, disabled wrap interrupt or stuck wrap flag. A few register
	  // reads when healthy. See CANLog_ServiceClock().
	  CANLog_ServiceClock(true);

	  // Clears activity LEDs stranded lit when the events driving them stop.
	  // Has to live out here — the ISR that toggles them isn't running.
	  CANLog_ServiceLeds();

	  process_sd_log_flushes();

	  /*
	   * Sleep the core until something happens.
	   *
	   * Not a low-power mode — clocks and peripherals keep running, nothing is
	   * reconfigured and no interrupt is missed. It just stops the core burning
	   * 168 MHz re-reading button flags and ring positions that haven't moved.
	   *
	   * Worst-case latency is bounded by SysTick at 1 kHz, so the loop still
	   * runs at least every millisecond even on a completely dead bus. Nothing
	   * here needs better than that — an f_sync() blocks it for 90-120 ms as a
	   * matter of routine.
	   */
	  __WFI();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// The USB Mass storage drive is a separate captured sub module.
/*
 * K-line capture loop. Same shape as the logging loop below it, minus
 * everything CAN: no AppMode, no CAN LED service. Capture is entirely
 * interrupt-driven (kline.c); this loop only services presentation —
 * buttons, LED_3, the periodic counter record — and drains the ring.
 */
void KLINE_MODE_MAIN_LOOP(const SystemMode_t *mode) {

	Buttons_Init();
	KLine_Init(mode);

	for (;;) {
		Buttons_Poll();
		KLine_Service();
		CANLog_ServiceClock(true);   /* timestamp clock self-check */
		process_sd_log_flushes();
		__WFI();
	}
}

void USB_MODE_MAIN_LOOP(void){

    Display_ShowUsbMode();
    __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 999);  // backlight on

    /*
     * The card has to be brought up explicitly here. Two separate reasons,
     * both verified rather than assumed:
     *
     *  - MX_SDIO_SD_Init() only fills hsd.Init. It never calls HAL_SD_Init(),
     *    so nothing has identified the card at this point. In logging mode
     *    FatFs does it via SD_initialize() -> BSP_SD_Init().
     *  - STORAGE_Init_FS() is never invoked. This version of usbd_msc.c only
     *    ever calls GetMaxLun() from the fops table, so the Init entry is
     *    dead code.
     *
     * Leave it out and the device enumerates fine — Windows shows "Eject
     * STM32 Mass Storage" — but TEST UNIT READY fails, so it reports no
     * media and never assigns a drive letter.
     */
    /*
     * Boot self-test.
     *
     * Only checks that are deterministic and cannot false-report live here.
     * A check that cries wolf on a working device is worse than no check —
     * it trains you to ignore the screen.
     *
     * Deliberately NOT included: a sector-0 read probe. It would report a
     * read failure on a device that mounts and copies perfectly, because the
     * very first polled read after init fails with hsd.ErrorCode 0x20,
     * HAL_SD_ERROR_RX_OVERRUN — MX_SDIO_SD_Init() sets HardwareFlowControl
     * DISABLE, so the SDIO clock isn't gated on FIFO state and a polled read
     * can overrun before the CPU drains it. FatFs never sees this because it
     * uses BSP_SD_ReadBlocks_DMA. It is a real marginal behaviour but it does
     * not affect operation, so it is not reported as a fault (see the warm-up
     * read below).
     */
    const char *usbFault = NULL;   /* first failing check, NULL = all passed */

    if (BSP_SD_Init() != MSD_OK) {
        /*
         * Park here rather than returning. Falling out of this function drops
         * into the logging startup with DIP_3 still selecting USB mode — the
         * unit would silently do the opposite of what the switch says.
         */
        ST7735_WriteString(5, GetDisplayLine(2), "SD INIT FAIL",    Font_7x10, ST7735_RED, ST7735_BLACK);
        ST7735_WriteString(5, GetDisplayLine(4), "Cannot continue", Font_7x10, ST7735_RED, ST7735_BLACK);
        while (1) { }
    }
    else {
        HAL_SD_CardInfoTypeDef usbCardInfo;
        BSP_SD_GetCardInfo(&usbCardInfo);

        /* Geometry has to be sane or GetCapacity hands Windows a volume that
           doesn't match the card, which presents as an unformatted disk. */
        if (usbCardInfo.LogBlockSize != 512U) {
            usbFault = "BAD BLOCK SIZE";
        } else if (usbCardInfo.LogBlockNbr == 0U) {
            usbFault = "BAD BLK COUNT";
        }

        // 512-byte blocks, so blocks/2048 = MB. Avoids 64-bit maths here.
        char cardMsg[20];
        snprintf(cardMsg, sizeof(cardMsg), "Card: %luMB",
                 (unsigned long)(usbCardInfo.LogBlockNbr / 2048UL));
        ST7735_WriteString(5, GetDisplayLine(2), cardMsg, Font_7x10,
                           (usbFault == NULL) ? ST7735_GREEN : ST7735_RED,
                           ST7735_BLACK);

        /* Nothing drawn on success — the status line below is the confirmation,
           and a second green line saying the same thing is just clutter. */
        if (usbFault != NULL) {
            ST7735_WriteString(5, GetDisplayLine(3), usbFault, Font_7x10,
                               ST7735_RED, ST7735_BLACK);
        }

        /*
         * WARM-UP READ. Not a test — the result is deliberately ignored.
         *
         * The first polled read after BSP_SD_Init() reliably fails with
         * HAL_SD_ERROR_RX_OVERRUN (0x20) and leaves the card stuck in
         * SENDING (card state 5). Whatever hits it next then fails too,
         * because the card never gets back to TRANSFER.
         *
         * If that "next thing" is the USB stack, the mount dies: MSC gets
         * eight failed reads and Windows gives up. Doing the read here means
         * thread context takes the hit, where we can afford to wait a full
         * second for the card to recover before USB ever sees it.
         *
         * Measured, not speculation: without this block a working mount
         * (1885 reads, zero errors) becomes eight failed reads and no
         * partition, with nothing else changed.
         *
         * Root cause is that MX_SDIO_SD_Init() sets HardwareFlowControl
         * DISABLE, so the SDIO clock is not gated on FIFO state. The proper
         * fix is enabling it in CubeMX, but there is an ST erratum around
         * SDIO flow control on some F4 silicon, so that needs testing on its
         * own rather than being bundled in here.
         */
        static uint32_t usbWarmup[128];   /* 512 bytes, word-aligned by type */

        uint32_t usbSettle = HAL_GetTick();
        while ((BSP_SD_GetCardState() != SD_TRANSFER_OK)
               && ((HAL_GetTick() - usbSettle) < 1000U)) { }

        (void)BSP_SD_ReadBlocks(usbWarmup, 0, 1, 1000U);   /* result ignored */

        /* Now wait out the recovery. This is the part that actually matters. */
        usbSettle = HAL_GetTick();
        while ((BSP_SD_GetCardState() != SD_TRANSFER_OK)
               && ((HAL_GetTick() - usbSettle) < 1000U)) { }

        /*
         * SysTick above OTG_FS, for this mode only.
         *
         * The MSC storage callbacks run inside the OTG_FS interrupt and call
         * into BSP_SD_*, whose timeouts are driven by HAL_GetTick(). SysTick
         * defaults to priority 15 — it cannot preempt an interrupt at 4, so
         * uwTick would never advance and every HAL timeout reached from the
         * USB ISR would be infinite. A stalled card then hangs the whole USB
         * stack: the device enumerates, stops answering, and USBSTOR gives up
         * about a minute later with a Code 10.
         *
         * Safe to do here because USB drive mode runs nothing else — no CAN,
         * no SD writer, no buttons. The SysTick handler is a single increment
         * at 1 kHz, so preempting at 0 costs nothing.
         */
        HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

        MX_USB_DEVICE_Init();
    }

    /*
     * Live diagnostics. USB itself runs entirely from the OTG_FS interrupt,
     * so this loop is free — and an ST7735 write can't block USB because it
     * runs in thread context at lower priority than the ISR.
     *
     * What it tells you that the Windows event log can't:
     *   Rd/Wr climbing  -> the host is issuing SCSI commands and they work
     *   Rd stuck at 0   -> nothing reaches the storage layer at all
     *   Err climbing    -> commands arrive but the card is refusing them
     *   state != CONF   -> enumeration never completed
     */
    /*
     * Quiet on success, loud on failure.
     *
     * A healthy run shows a card size and a status word. Nothing else — a wall
     * of counters on a working device is noise, and noise is what stops anyone
     * reading the screen when it does matter.
     *
     * The mount genuinely is slow: Windows reads roughly 7.7 MB before it
     * assigns a letter, which is about the size of the FAT on a 32 GB FAT32
     * volume, at Full Speed. It's walking the allocation table to work out free
     * space. Nothing to fix device-side, so the status line reports it honestly
     * instead of looking hung.
     */
#define USB_MOUNT_SETTLE_MS  1200U

    uint32_t    usbLastRefresh = 0;
    uint32_t    usbLastReads   = 0;
    uint32_t    usbLastChange  = 0;
    uint32_t    usbFirstReadMs = 0;      /* tick of the very first SCSI read */
    bool        usbMounted     = false;
    const char *usbShown       = NULL;   /* last status written, avoids redraw */

    while (1) {
        if ((HAL_GetTick() - usbLastRefresh) < 250U) {
            continue;
        }
        usbLastRefresh = HAL_GetTick();

        /*
         * Only readerr/waiterr count as faults. Measured on a fully working
         * mount: n1 r0 w0 across 1885 reads — a transient not-ready is normal,
         * and flagging it would be the false report this screen exists to
         * avoid.
         */
        bool usbFaulted = (usbFault != NULL)
                       || (USBStorage_ReadErr  > 0)
                       || (USBStorage_WriteErr > 0)
                       || (USBStorage_WaitErr  > 0);

        if (!usbFaulted) {
            uint32_t readsNow = USBStorage_Reads;

            if (readsNow != usbLastReads) {
                if (usbLastReads == 0U) {
                    usbFirstReadMs = HAL_GetTick();   /* transfer phase starts */
                }
                usbLastReads  = readsNow;
                usbLastChange = HAL_GetTick();
            }

            const char *status;
            uint16_t    colour;

            /*
             * Report OUR link state, not the host's presence.
             *
             * There is no VBUS sensing — PA9, the USB_OTG_FS VBUS pin, is the
             * K-line TX — so an unplugged cable and a cable that failed to
             * enumerate both sit at USBD_STATE_DEFAULT and are
             * indistinguishable. A message like "Waiting for PC" would claim
             * knowledge we don't have. ADDRESSED is worth showing separately: sitting there means
             * the host started talking and didn't finish, which is a real
             * fault rather than an idle state.
             */
            if (usbMounted) {
                status = "MOUNTED";       colour = ST7735_GREEN;
            } else if (hUsbDeviceFS.dev_state == USBD_STATE_DEFAULT) {
                status = "No USB link";   colour = ST7735_WHITE;
            } else if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
                status = "Linking...";    colour = ST7735_YELLOW;
            } else if (readsNow == 0U) {
                status = "Connecting...";  colour = ST7735_YELLOW;
            } else if ((HAL_GetTick() - usbLastChange) >= USB_MOUNT_SETTLE_MS) {
                usbMounted = true;
                status = "MOUNTED";        colour = ST7735_GREEN;

                /*
                 * Transfer phase only — first SCSI read to last. Excludes
                 * boot, the SD warm-up, the settle loops and the quiet period
                 * used to decide it had finished. Kept because it's the one
                 * number that makes cards comparable; parked low on the screen
                 * so it doesn't compete with the MOUNTED line.
                 */
                char usbTimeMsg[24];
                snprintf(usbTimeMsg, sizeof(usbTimeMsg), "Mount %lums",
                         (unsigned long)(usbLastChange - usbFirstReadMs));
                ST7735_WriteString(5, GetDisplayLine(9), usbTimeMsg, Font_7x10,
                                   ST7735_WHITE, ST7735_BLACK);
            } else {
                status = "Mounting...";    colour = ST7735_YELLOW;
            }

            /* Pointer compare is enough — these are all the same literals. */
            if (status != usbShown) {
                usbShown = status;
                ST7735_WriteString(5, GetDisplayLine(4), "                 ",
                                   Font_7x10, ST7735_BLACK, ST7735_BLACK);
                ST7735_WriteString(5, GetDisplayLine(4), status, Font_7x10,
                                   colour, ST7735_BLACK);
            }

            /* Deliberately left mounted once mounted. Copying files makes the
               read counter climb again, but the volume is still mounted and
               flipping back to "Mounting..." would be a lie. */
        }
        else {
            /* Something is genuinely wrong — put everything on screen. */
            const char *usbState;
            switch (hUsbDeviceFS.dev_state) {
                case USBD_STATE_DEFAULT:    usbState = "DEFAULT"; break;
                case USBD_STATE_ADDRESSED:  usbState = "ADDR";    break;
                case USBD_STATE_CONFIGURED: usbState = "CONF";    break;
                case USBD_STATE_SUSPENDED:  usbState = "SUSP";    break;
                default:                    usbState = "?";       break;
            }

            char usbMsg[24];

            if (usbShown != (const char *)1) {
                usbShown = (const char *)1;   /* sentinel: fault view is up */
                ST7735_WriteString(5, GetDisplayLine(4), "FAULT            ",
                                   Font_7x10, ST7735_RED, ST7735_BLACK);
            }

            // Fixed-width fields so a shrinking number can't leave debris.
            snprintf(usbMsg, sizeof(usbMsg), "R%-6lu W%-6lu",
                     (unsigned long)USBStorage_Reads,
                     (unsigned long)USBStorage_Writes);
            ST7735_WriteString(5, GetDisplayLine(5), usbMsg, Font_7x10,
                               ST7735_WHITE, ST7735_BLACK);

            /*
             *   n -> card reported not-ready to the host
             *   r -> the SD read itself failed
             *   W -> the SD WRITE failed. This is the one that corrupts the
             *        filesystem: the host has already committed FAT entries
             *        for data that never reached the card.
             *   t -> timed out waiting for the card to leave PROGRAMMING
             */
            snprintf(usbMsg, sizeof(usbMsg), "n%-3lu r%-3lu W%-3lu t%-3lu",
                     (unsigned long)USBStorage_NotReady,
                     (unsigned long)USBStorage_ReadErr,
                     (unsigned long)USBStorage_WriteErr,
                     (unsigned long)USBStorage_WaitErr);
            ST7735_WriteString(5, GetDisplayLine(6), usbMsg, Font_7x10,
                               ST7735_WHITE, ST7735_BLACK);

            snprintf(usbMsg, sizeof(usbMsg), "E%-5lu %-7s",
                     (unsigned long)USBStorage_Fails, usbState);
            ST7735_WriteString(5, GetDisplayLine(7), usbMsg, Font_7x10,
                               ST7735_RED, ST7735_BLACK);

            /* Raw card state at the last failure. 4 = TRANSFER (healthy),
               5 = SENDING (stuck mid-read after an overrun), 7 = PROGRAMMING,
               3 = STANDBY, 0xFF = ERROR, 0 = never failed. */
            snprintf(usbMsg, sizeof(usbMsg), "CS:%-3lu",
                     (unsigned long)USBStorage_LastCardState);
            ST7735_WriteString(5, GetDisplayLine(8), usbMsg, Font_7x10,
                               ST7735_WHITE, ST7735_BLACK);
        }
    }


}







/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
