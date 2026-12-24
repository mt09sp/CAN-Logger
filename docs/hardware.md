# Hardware

The logger is an off-the-shelf **STM32F407VGT6 development board** (a common
AliExpress board) with a custom **daughter board (v1)** on top. Everything
vehicle-facing is on the daughter board. Schematic and PCB are in
[`../hardware/`](../hardware/). `CAN-Logger.pdf` is the readable schematic.

> Manufacturing outputs (Gerbers, BOM) are not included. Generate them from
> the Altium project.

## What each board provides

| Dev board (AliExpress STM32F407VGT6) | Daughter board (this design) |
|---|---|
| STM32F407VGT6, 168 MHz | 12 V → 5 V power supply |
| microSD socket (SDIO, 4-bit) | CAN transceiver |
| ST7735 128×160 TFT (SPI2) | K-line / L-line transceivers |
| W25Q16 2 MB SPI flash (SPI1) | USB pull-ups |
| | SDIO pull-ups |
| | 3 LEDs, 2 push buttons, 3 DIP switches |

The schematic PDF has part numbers and values.

## Pin map

From `firmware/CAN-Logger.ioc`, which is the source of truth.

| Pin | Function | Notes |
|---|---|---|
| PD0 / PD1 | CAN1 RX / TX | 500 kbit/s (42 MHz / 6, 14 TQ) |
| PA9 / PA10 | USART1 TX / RX | K-line, 10400 baud |
| PA7 | L_LINE | EXTI, L-line edge capture |
| PE3 | LL_DISABLED | L-line driver disable |
| PC13 | KL_DISABLED | K-line driver disable |
| PC8–PC12, PD2 | SDIO D0–D3, CK, CMD | |
| PB3 / PB4 / PB5 | SPI1 SCK / MISO / MOSI | W25Q flash |
| PA15 | FLASH_CS | |
| PB13 / PB15 | SPI2 SCK / MOSI | TFT |
| PB12 / PC5 / PB14 | TFT_CS / TFT_DC / TFT_RST | |
| PE5 | BL_SW | Backlight, TIM9 CH1 PWM |
| PB1 | BL_DIRECT | Alternative backlight drive, TIM3 CH4 (unused on v1) |
| PA11 / PA12 | USB OTG FS DM / DP | |
| PB8 | LED_1 | TIM4 CH3 PWM |
| PB9 | LED_2 | TIM4 CH4 PWM |
| PD13 | LED_3 | TIM4 CH2 PWM |
| PA1 | ONBOARD_LED | TIM2 CH2 (dev board LED, covered by the daughter board) |
| PD14 | PB_2 (S2) | Button, EXTI |
| PE8 | PB_3 (S3) | Button, EXTI |
| PE10 | DIP_1 | |
| PD12 | DIP_2 | |
| PD11 | DIP_3 | |
| PA0 | WAKE_BTN | Dev board user button, covered by the daughter board |
| PB6 / PB7 | I2C1 SCL / SDA | Configured, not used by this firmware |
| PE13 / PE15 / PD10 | I2C_INT1 / I2C_INT2 / I2C_EN | Configured, not used by this firmware |
| PD5 / PD6, PD8 / PD9 | USART2, USART3 | Configured, not used by this firmware |
| PD3 | V0_PB | Unused button input, kept in the `.ioc` |
| PC6 | FAKE_SD_CARD | Input |

## DIP switches

Read once at boot. Each has a pull-up; **ON reads low** and means selected.

| Switch | OFF | ON |
|---|---|---|
| DIP_1 | **CAN silent** — cannot ACK or transmit; physically unable to disturb the bus | CAN active — ACKs, and the active poll / scan may transmit |
| DIP_2 | CAN logging | K-line logging |
| DIP_3 | Logging | USB mass-storage drive (no logging) |

Silent is the default, OFF position on purpose.

## Buttons

| Button | Short press |
|---|---|
| S2 (PD14) | Pause / open the menu |
| S3 (PE8) | Cycle menu items / stream marker |

The menu covers file rotation, card statistics, file numbering, bike profile,
diagnostic scan and filter. Button behaviour per state is in
`firmware/Core/Src/custom/appmode.c` and `menu.c`.

## LEDs

Driven by PWM. Polarity and brightness were set on the real board. Don't
infer them from a datasheet.

| LED | Meaning |
|---|---|
| LED_1 | CAN receive activity |
| LED_2 | Paused and discarding data |
| LED_3 | Logging (solid) / logging sleep (slow blip) / K-line activity |
| ONBOARD | Spam gate suppressing a flooding ID |

## Idle behaviour

The logger is meant to stay powered and connected. With the bus quiet, the
screen sleeps after 2 minutes and the current file is closed after 3 minutes.
When traffic returns, a new file opens, so each riding leg is its own file.

## SD card

Format the card **FAT32 with 16 KB clusters**. 64 KB clusters caused write
stalls and buffer overruns under sustained traffic; 16 KB eliminated them.
