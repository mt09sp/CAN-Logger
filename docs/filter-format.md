# Filter file — format v1

The logger can drop or rate-limit chosen CAN IDs, and log everything for a
short window around a trigger frame. The rules come from a text file on the SD
card, loaded through the menu into flash.

The format is small and line-based. It has to be parsed on an STM32F407 with
no heap and no JSON library, and it stays easy to write by hand or generate
from a tool.

---

## 1. File

| Property | Value |
|---|---|
| Name | `FILTER.CFG`, root of the SD card. Fixed — the logger never scans for it. |
| Encoding | 7-bit ASCII only. Any byte > 0x7E (other than CR/LF/TAB) is an error. |
| Line endings | LF or CRLF. |
| Max line length | 80 characters, excluding the line ending. |
| Max file size | 16 KB. |
| Max filters | 32 sections per file. |
| Case | Keywords and hex digits are case-insensitive. Strings are case-preserved. |

## 2. Lexical rules

- Blank lines are ignored.
- `#` starts a comment, to end of line, anywhere on the line (outside a string).
- Tokens are separated by one or more spaces or tabs.
- **Hex numbers** carry the `0x` prefix: `0x23A`, `0x18DAF110`.
- **Decimal numbers** have no prefix: `100`, `1500`.
- **8-byte fields** (masks and values) are exactly 16 hex digits, no prefix,
  no spaces: `00FF000000000000`. Byte 0 is the leftmost pair.
- **Strings** are double-quoted, printable ASCII, no `"` inside.

## 3. Structure

```
format 1

[filter 0x1E]
...statements...

[filter 0x1F]
...statements...
```

- The first non-blank, non-comment line must be `format 1`.
- A section starts with `[filter <id>]` on its own line and runs to the next
  section or end of file.
- **Filter ID:** hex, `0x01`–`0xFE`. `0x00` and `0xFF` are reserved ("none").
  Each ID appears at most once in the file.
- Every section is fully validated on load, not just the one chosen.

## 4. Identity statements — each once, all required

### `name "<text>"`

1–34 characters. Shown on the logger over up to two 17-column lines; the
logger wraps at column 17.

### `mfg <id> "<display>"`

Manufacturer. `<id>` is hex `0x01`–`0xFF`, one byte. The code list is
maintained by whatever tool generates the file; the logger only carries it.

### `model <id> "<display>"`

Model. `<id>` is hex `0x0001`–`0xFFFF`, two bytes. Maintained the same way.

### Display length rule

The manufacturer and model display names share one 17-column line:
`len(mfg display) + 1 + len(model display) <= 17`. Each must be at least 1
character.

## 5. Filter statements

### `drop <width> <id>`

Never log frames with this ID (outside an event window, §6).

### `rate <width> <id>`

Rate-limit this ID: only the latest frame per `period` is kept, emitted with
its original timestamp.

### `period <ms>` — once; required if any `rate`

Snapshot period for all `rate` IDs in the section. Decimal, 10–60000.

### `trigger <width> <id> <mask> <value>`

Start or extend an event window when a frame with this ID satisfies
`(data[i] & mask[i]) == (value[i] & mask[i])` for all eight bytes. Bytes beyond
the frame's DLC compare as `0x00`. Multiple triggers are OR'd.

### `window <ms>` — once; required if any `trigger`

Event window length. Every matching trigger frame restarts it. Decimal,
100–60000.

### Width token

`std` (11-bit) or `ext` (29-bit), always explicit. An ID is never inferred from
its numeric size: standard `0x23A` and extended `0x23A` are different frames.
`std` IDs must be <= `0x7FF`; `ext` IDs <= `0x1FFFFFFF`.

A section with identity statements and no filter statements is valid (it
filters nothing).

## 6. Semantics

- **Default is pass.** Any ID not named by `drop` or `rate` is logged normally.
- **Inside an event window everything is logged**, including `drop` and `rate`
  IDs. On trigger the logger first flushes the latched `rate` frames.
- A `trigger` ID may also be a `drop` or `rate` ID (triggers are matched before
  filtering). The same ID in both `drop` and `rate` is an error.
- **Protected IDs** cannot be filtered. `drop` or `rate` naming any of these is
  an error; they may be used as `trigger` IDs:
  - `std` and `ext` `0x7FB`–`0x7FF` (the logger's own synthetic records)
  - `std` `0x7DF`, `0x7E0`–`0x7EF` (OBD/UDS diagnostic)
  - `ext` `0x18DA0000`–`0x18DBFFFF` (29-bit diagnostic)
- Filters apply only in the logger's **active** mode.
- **The file is profile-agnostic.** The user pairs a filter with a logger bike
  profile in the logger's menu. Each logger profile holds at most one filter.

## 7. Limits per section

| Item | Max | Why |
|---|---|---|
| `drop` | 64 | RAM table |
| `rate` | 32 | bounds the burst at each period edge to 32 records |
| `trigger` | 8 | one compare each per frame in the RX interrupt |

Exceeding a limit is an error, not a truncation.

## 8. Errors

Loading is **all-or-nothing**. On the first error the logger loads nothing,
keeps whatever was already in flash, and shows the line number and a short
reason.

Errors include: bad/missing `format`; unknown keyword; malformed or reserved
filter ID; duplicate filter ID; more than 32 sections; missing or repeated
identity statement; display length rule broken; a "once" keyword repeated;
`rate` without `period`; `trigger` without `window`; value out of range;
malformed hex, string or 8-byte field; ID out of range for its width;
protected ID in `drop`/`rate`; same ID in `drop` and `rate`; limit exceeded;
line too long; non-ASCII byte; file too big.

Duplicate `drop` or `rate` lines for the same ID are allowed and collapse to
one.

## 9. What the logger writes into its logs

At the start of every log file in active mode, when a filter is in effect, the
logger records the filter ID, manufacturer ID and model ID, the full rule
table, periodic per-rule drop counts, and event-window start/end records.
Event codes `0x70`–`0x78` — see [log-format.md](log-format.md).

Rate-limited frames are written late, at the end of their period, carrying
their original timestamp, and are marked `reserved[0] = 0x01`. Sort by
timestamp, not by record order.

## 10. Example

```
format 1

[filter 0x1E]
name "TC study 1 - rate limited bus"
mfg 0x03 "Yamaha"
model 0x0101 "MT-09SP"

period 100                # one snapshot per 100 ms
rate std 0x205
rate std 0x209
rate std 0x215

drop std 0x401

window 1500               # 1.5 s after the last TC frame
trigger std 0x23E 0000000000000080 0000000000000080   # example only
```

IDs, codes and the trigger bit above are illustrative only.

## 11. Not in v1

- Per-ID periods (one `period` per section).
- Pre-trigger raw history.
