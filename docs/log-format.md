# Log file format

Logs are written to the SD card as `NNNN.DCAN` (CAN mode) or `NNNN.KLIN`
(K-line mode). Both share one numbering sequence.

A file is a flat array of fixed **48-byte records**, little-endian, with no
file header beyond the first record. 48 was chosen so 256 records fill
exactly three 4096-byte SD writes.

The authoritative definitions are `CanLogRecord_t` in
`firmware/Core/Inc/custom/canlog.h` and the event list in
`firmware/Core/Inc/custom/canpoll.h`. Where this page and the source disagree,
the source wins.

## Record layout

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 8 | `timestamp_us` | Microseconds since boot, 64-bit. |
| 8 | 4 | `id` | CAN identifier. |
| 12 | 1 | `ext` | 1 = 29-bit extended ID. |
| 13 | 1 | `dlc` | 0–8. |
| 14 | 8 | `data` | Payload; bytes past `dlc` are undefined. |
| 22 | 2 | `write_error` | Last SD write result (diagnostic). |
| 24 | 2 | `written` | Last SD write count (diagnostic). |
| 26 | 1 | `div1` | |
| 27 | 1 | `overruns` | Ring overrun count at insert time. Non-zero means frames were lost. |
| 28 | 1 | `div2` | |
| 29 | 2 | `sync_error` | Last `f_sync()` result (diagnostic). |
| 31 | 1 | `div3` | |
| 32 | 2 | `water_mark` | Ring fill at insert time. |
| 34 | 2 | `high_water_mark` | Highest ring fill seen. |
| 36 | 12 | `reserved` | Per-record extras — see below. |

`reserved[0]`:

- K-line data records: group flags (see `kline.c`).
- CAN frames emitted late by the rate-limit filter: `0x01`. These carry their
  original timestamp, so **sort by timestamp, not by record order**.


## Synthetic record IDs

The logger writes its own records into the same stream. All sit at IDs a
normal 11-bit bike bus does not use.

| ID | Width | Meaning |
|---|---|---|
| `0x7FF` | std | Spam-gate marker. Emitted once when the gate arms; `data[0..3]` = offending ID, big-endian. |
| `0x7FE` | std | Logger event. `data[0]` = event code, rest per the table below. |
| `0x7FD` | ext | Reserved. |
| `0x7FC` | ext | Reserved. |
| `0x7FB` | ext | K-line data group: up to 8 bytes received on the K-line; inter-byte gaps in `reserved[]`. |

### Spam gate

If a single ID floods the bus (more than 50 frames within 20 ms, each gap under
~408 µs), the logger stops recording it and writes one `0x7FF` marker. This
protects the SD card from overruns and keeps file sizes sane. It is separate
from, and always active alongside, the filter.

## Logger events (`0x7FE`)

Multi-byte payload values are big-endian. `[n]` is `data[n]`.

### Housekeeping

| Code | Name | Payload |
|---|---|---|
| `0x80` | FILE_HEADER | First record of every file. `[1]` FW major `[2]` FW minor `[3]` DIP bits `[4..5]` file number. |
| `0x05` | PAUSED | |
| `0x06` | RESUMED | |
| `0x24` | BIKE_CHANGED | `[1]` bike profile ID, 0 = none. |
| `0x25` | CLOCK_RECOVERED | Timestamp clock found broken and repaired. `[1]` bits: `0x01` wrap interrupt off, `0x02` NVIC line off, `0x04` counter stopped, `0x08` stuck wrap folded in. `[2..3]` recoveries since boot. Should never appear. |
| `0x30` | COUNTERS | Periodic poll counters: `[1..2]` skipped `[3..4]` truncated `[5..6]` TX failures. |
| `0x50` | PAD | Storage padding. **Discard.** |
| `0x51` | (reserved) | Never emitted. Treat as padding if seen. |

### Active poll (Yamaha profile)

| Code | Name | Payload |
|---|---|---|
| `0x01` | PRESENCE_GAINED | `[1..2]` trigger ID. |
| `0x02` | PRESENCE_LOST | `[1..2]` trigger ID, `[3..4]` ms since it was last seen. |
| `0x03` | TX_INHIBITED | `[1]` reason: 1 presence lost, 2 ACK error, 3 bus-off, 4 silent mode. |
| `0x04` | TX_RESUMED | |
| `0x10` | ACK_ERROR | `[1]` transmit error counter. |
| `0x11` | BUSOFF_ENTERED | |
| `0x12` | BUSOFF_RECOVERED | |
| `0x20` | POLL_SKIPPED | No first frame within the gate. |
| `0x21` | RESPONSE_TRUNCATED | Consecutive frames stopped after flow control. |
| `0x22` | TX_FAIL | |
| `0x23` | TX_REFUSED | The transmit whitelist refused a frame. |

### Identification scan

| Code | Name | Payload |
|---|---|---|
| `0x40` | SCAN_START | `[1]` 0 = simple, 1 = advanced. |
| `0x41` | MODULE_FOUND | |
| `0x42` | SCAN_DONE | `[1..2]` requests `[3..4]` answered. |
| `0x43` | SCAN_ABORT | |
| `0x44` | NO_ANSWER | Request timed out. |
| `0x45` | TRUNCATED | Consecutive frames stopped after flow control. |
| `0x46` | PENDING | |
| `0x47` | READ_RESULT | |
| `0x52` | SCAN_COUNTS | |

The scan's own requests and the modules' answers are ordinary CAN records in
the same file.

### K-line mode

| Code | Name | Payload |
|---|---|---|
| `0x60` | MODE_START | `[1]` baud/100 `[2]` 1 = RX only. |
| `0x61` | PAUSED | |
| `0x62` | RESUMED | |
| `0x63` | FRAMING | Framing error: a break, or a 5-baud bit. |
| `0x64` | NOISE | |
| `0x65` | OVERRUN | UART overrun — a byte lost in the UART. |
| `0x66` | PARITY | |
| `0x67` | UART_OTHER | |
| `0x68` | L_EDGE | `[1]` L-line level after the edge. |
| `0x69` | COUNTERS_A | `[1..3]` bytes `[4..5]` groups `[6..7]` re-arms. |
| `0x6A` | COUNTERS_B | `[1..2]` framing `[3..4]` noise `[5..6]` overrun `[7]` parity+other. |
| `0x6B` | TIMING | `[1..2]` max gap ms `[3..4]` min gap 0.1 ms `[5..6]` L edges `[7]` last byte. |
| `0x6C` | BREAK | |

### Frame filter (see [filter-format.md](filter-format.md))

| Code | Name | Payload |
|---|---|---|
| `0x70` | ACTIVE | `[1]` filter ID `[2]` mfg ID `[3..4]` model ID `[5]` bike profile `[6]` bit0 saved-on, bit1 temporary override. |
| `0x71` | INACTIVE | `[1]` reason `[2]` filter ID, 0 = none. |
| `0x72` | PARAMS | `[1..2]` period ms `[3..4]` window ms `[5]` drops `[6]` rates `[7]` triggers. |
| `0x73` | RULE | `[1]` kind 1 drop / 2 rate / 3 trigger `[2]` index `[3]` 1 = extended `[4..7]` ID. |
| `0x74` | TRIGBYTES | `[1]` trigger index `[2]` part 0–3 (mask lo/hi, value lo/hi) `[3..6]` bytes. |
| `0x75` | EVSTART | `[1]` trigger index `[2]` 1 = extended `[3..6]` trigger ID. |
| `0x76` | EVEND | `[1..2]` extensions `[3..6]` duration ms. |
| `0x77` | COUNT | `[1]` kind `[2]` index `[3..6]` cumulative count. |
| `0x78` | LOADED | `[1]` filter ID `[2]` bike profile `[3]` 0 ok / 1 error `[4..5]` error line `[6]` error code. |
