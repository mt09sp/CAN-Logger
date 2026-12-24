# CAN-Logger

A standalone motorcycle CAN bus and K-line logger. It sits under the seat,
stays connected, and records every frame on the bus to an SD card with
microsecond timestamps. The design goal is **zero data loss**, not an
acceptable loss rate.

Built on an STM32F407 development board with a custom daughter board.
Firmware **V0.1**.

## Features

- **Lossless CAN capture** at 500 kbit/s, 11- and 29-bit IDs, interrupt-driven
  into a ring buffer and written in 4 KB blocks.
- **Silent by default.** A DIP switch selects CAN silent mode, in which the
  hardware cannot ACK or transmit and so cannot affect the vehicle.
- **Active poll** (Yamaha profile): periodically requests a live-data block
  over ISO-TP while logging the broadcast traffic.
- **Identification scan** from the menu: OBD-II / UDS read-only discovery of
  the modules on the bus. Read-only requests only. A transmit whitelist
  refuses anything that writes, resets, unlocks or flashes.
- **K-line logging** (ISO 9141 / ISO 14230), with timing and L-line edges
  preserved.
- **Spam gate**: a single ID flooding the bus is suppressed and marked, rather
  than allowed to overrun the SD card.
- **Idle handling**: closes the file after 3 minutes of bus silence and opens a
  new one when traffic returns, so each riding leg is its own file.
- **USB mass-storage mode** to read the card without removing it.
- **Frame filter and event mode**: drop or rate-limit chosen IDs, and log
  everything around a trigger frame. Configured from a file on the card.

## Repository layout

```
firmware/    STM32CubeIDE project (open the folder in CubeIDE)
hardware/    Altium schematic and PCB, plus a PDF of the schematic
docs/        hardware.md, log-format.md, filter-format.md
```

## Building

1. Install **STM32CubeIDE** (developed on 2.1.1; GCC 14.3).
2. *File → Open Projects from File System* → select `firmware/`.
3. Build. The `.ioc` is the CubeMX configuration. Code generation preserves
   the `USER CODE` sections.

## Hardware

See [docs/hardware.md](docs/hardware.md) for the pin map, DIP switches,
buttons and LEDs. Format the SD card **FAT32 with 16 KB clusters**.

## Reading the logs

Logs are flat arrays of 48-byte records. The format, the logger's own event
records and the synthetic IDs are in [docs/log-format.md](docs/log-format.md).

## Safety

Plugging anything into a vehicle's CAN bus carries risk. In **silent** mode
(DIP_1 off) the logger is passive. In **active** mode it is a bus participant.
It ACKs frames, and the poll and scan transmit requests. Those requests are
read-only by design and checked against a whitelist, but you use this at your
own risk.

## Licence

- Firmware: **GPL-3.0-or-later**, with an additional permission to link
  against ST's libraries — see [NOTICE.md](NOTICE.md).
- Hardware: **CERN-OHL-S-2.0** — see [hardware/LICENSE](hardware/LICENSE).
- Third-party components keep their own licences — see [NOTICE.md](NOTICE.md).

© 2026 Cranky Nerd Rides
