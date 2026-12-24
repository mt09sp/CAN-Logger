# CAN-Logger daughter board (v1)

Copyright Cranky Nerd Rides 2026.

This source describes Open Hardware and is licensed under the CERN-OHL-S v2.

You may redistribute and modify this source and make products using it under
the terms of the CERN-OHL-S v2 (https://ohwr.org/cern_ohl_s_v2.txt).

This source is distributed WITHOUT ANY EXPRESS OR IMPLIED WARRANTY, INCLUDING
OF MERCHANTABILITY, SATISFACTORY QUALITY AND FITNESS FOR A PARTICULAR PURPOSE.
Please see the CERN-OHL-S v2 for applicable conditions.

Source location: this repository, `hardware/`.

As per CERN-OHL-S v2 section 4, should you produce hardware based on this
source, you must where practicable maintain the Source Location visible on the
external case of the product or in its documentation.

## Files

| File | What |
|---|---|
| `CAN-Logger.PrjPCB` | Altium project |
| `CAN-Logger.SchDoc` | Schematic |
| `CAN_Logger.PcbDoc` | PCB layout |
| `CAN-Logger.pdf` | Schematic, PDF |

No manufacturing outputs are included. Generate Gerbers and a BOM from the
Altium project.

The daughter board mounts on an off-the-shelf STM32F407VGT6 development board
and carries the power supply, CAN and K-line transceivers and USB pull-ups. See
[../docs/hardware.md](../docs/hardware.md).
