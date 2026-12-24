# Licensing

## Firmware — GPL-3.0-or-later

Copyright (C) 2026 Cranky Nerd Rides

The firmware written for this project (everything under `firmware/` not listed
as third-party below) is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by the Free
Software Foundation, either version 3 of the License, or (at your option) any
later version. See [LICENSE](LICENSE).

This program is distributed in the hope that it will be useful, but WITHOUT
ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS
FOR A PARTICULAR PURPOSE.

### Additional permission under GNU GPL version 3 section 7

If you modify this Program, or any covered work, by linking or combining it
with the STMicroelectronics STM32Cube libraries — including the STM32 USB
Device Library distributed under ST's SLA0044 licence — (or a modified version
of those libraries), containing parts covered by the terms of those licences,
the licensors of this Program grant you additional permission to convey the
resulting work. Corresponding Source for a non-source form of such a
combination shall include the source code for the parts of those libraries
used as well as that of the covered work.

## Hardware — CERN-OHL-S-2.0

The schematic, PCB layout and related files under `hardware/` are licensed
under the CERN Open Hardware Licence Version 2 – Strongly Reciprocal. See
[hardware/LICENSE](hardware/LICENSE) and [hardware/README.md](hardware/README.md).

## Third-party components

These keep their own licences. Their licence files and headers are included
unchanged.

| Component | Location | Licence |
|---|---|---|
| CMSIS | `firmware/Drivers/CMSIS/` | Apache-2.0 (see its `LICENSE.txt`) |
| STM32F4xx HAL driver | `firmware/Drivers/STM32F4xx_HAL_Driver/` | BSD-3-Clause |
| STM32 USB Device Library | `firmware/Middlewares/ST/STM32_USB_Device_Library/` | ST SLA0044 |
| FatFs (ChaN) | `firmware/Middlewares/Third_Party/FatFs/` | FatFs licence (BSD-style, see file headers) |
| CubeMX-generated files | `firmware/Core/`, `FATFS/`, `USB_DEVICE/` | ST's licence, as stated in each file header |
| ST7735 driver and fonts | `firmware/Core/Src/custom/st7735.c`, `fonts.c`, `Core/Inc/custom/st7735.h`, `fonts.h` | MIT, Copyright (c) 2018 Aleksander Alekseev. Derived from [stm32-st7735](https://github.com/afiskon/stm32-st7735); licence in `firmware/Core/Src/custom/LICENSE-st7735.txt`. |
