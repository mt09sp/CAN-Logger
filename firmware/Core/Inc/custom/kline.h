#ifndef KLINE_H
#define KLINE_H

#include <stdint.h>
#include <stdbool.h>
#include "modeconfig.h"

/*
 * K-line capture. DIP_2 at boot. RECEIVE ONLY — nothing is ever transmitted.
 *
 * A dedicated mode, not a CAN add-on. CAN is never initialised when this runs,
 * so nothing proven on the CAN path can be disturbed by it, and the byte stream
 * gets its own packing instead of being forced into frame shapes.
 *
 * THE PIPELINE IS THE CAN ONE, UNCHANGED. Every K-line record is an ordinary
 * CanLogRecord_t under the synthetic ID KLINE_DATA_ID, pushed through
 * CANLog_EmitRecordAt() into the same ring, drained by the same sdwriter with
 * the same padding arithmetic. That is the point: the ring and the SD path are
 * the hardest-won parts of the firmware and are reused byte for byte. The
 * desktop keeps its parser and learns one ID and a handful of event codes.
 *
 * Rate. 10400 baud is at most 1040 bytes/s, packed eight to a record: 130
 * records/s, 6.2 kB/s, against ~190 kB/s for busy CAN logging. Headroom is
 * not the constraint here — correctness of attribution is.
 *
 * Screen. Painted ONCE at mode entry and never touched while capturing. Every
 * live indication goes through LED_3 and into the log as records. The screen
 * only redraws while paused, where the user pages through the counters; each
 * page viewed is also emitted into the ring so the file holds what was seen.
 * Done this way because live repainting over SPI can stall capture.
 *
 * Wire facts this leans on (ISO 9141-2 / ISO 14230-2):
 *   - One wire, half duplex. The tester's own transmission is also received,
 *     so a sniffer sees both directions on one stream with no direction bit.
 *     Direction is desktop inference from the message format.
 *   - 10400 baud 8N1 for KWP2000 and ISO 9141-2.
 *   - P1 (ECU inter-byte) <= 20 ms, P4 (tester inter-byte) 5-20 ms,
 *     P3 (inter-message) >= 55 ms. So a 20 ms silence closes a group without
 *     ever splitting a message, and a message never spans a silence close.
 *   - Fast init: K held low 25 ms, high 25 ms, then StartCommunication. The
 *     UART sees the 25 ms low as ONE framing error with data 0x00.
 *   - 5-baud init: the tester sends an address byte at 5 bit/s — 200 ms per
 *     bit. At 10400 baud each falling edge is a start bit, the stop-bit sample
 *     is low, so every 200 ms low produces one framing error with data 0x00.
 *     The timestamps of those errors reconstruct the address on the desktop.
 *     No 5-baud decoder on the device, nothing lost.
 */

/* ---- record format -------------------------------------------------- */

/*
 * A data group: CanLogRecord_t, id = KLINE_DATA_ID, ext = 1.
 *
 *   timestamp_us   of the FIRST byte in the group
 *   dlc            1..8 bytes valid
 *   data[0..7]     the K-line bytes, in order
 *   reserved[0]    flags, KLINE_GF_*
 *   reserved[1..7] gap before data[1..7] from the previous byte, 0.1 ms units,
 *                  saturating at 25.5 ms. Zero for a byte that does not exist.
 *   reserved[8..9] gap before data[0] from the previous byte on the wire,
 *                  milliseconds, little-endian, saturating. 0xFFFF = first
 *                  byte since capture started.
 *   reserved[10]   sequence number, low byte — detects a lost record
 *   reserved[11]   0
 *
 * So packing loses nothing: every byte's timing is recoverable to 0.1 ms.
 */
#define KLINE_GF_CLOSED_GAP     0x01u   /* closed by >= KLINE_GROUP_GAP_US   */
#define KLINE_GF_CLOSED_FULL    0x02u   /* closed by the 8th byte            */
#define KLINE_GF_CLOSED_ERROR   0x04u   /* closed because an error followed  */
#define KLINE_GF_CLOSED_PAUSE   0x08u   /* closed by the user pausing        */
#define KLINE_GF_AFTER_ERROR    0x10u   /* first group after a UART error    */

/* Silence that ends a group. Under P3's 55 ms, comfortably over P1/P4's
   20 ms, and under the 25.5 ms the gap bytes can represent. */
#define KLINE_GROUP_GAP_US      20000u

/* ---- interface ------------------------------------------------------- */

/// Bring up capture. Call once, AFTER the boot log is open and the static
/// screen can be painted, INSTEAD of CANLog_Init(). Starts TIM5 (timestamps)
/// and TIM6 (gap close), arms USART1 RX, raises both to the capture priority.
void KLine_Init(const SystemMode_t *mode);

/// True once KLine_Init() has run. The TIM6 tick uses it to pick K-line over
/// the CAN poll/scan dispatch.
bool KLine_IsActive(void);

/// ISR, from HAL_UART_RxCpltCallback for USART1. One byte.
void KLine_OnRxByte(uint8_t byte);

/// ISR, from the USART1 IRQ handler BEFORE HAL_UART_IRQHandler: the raw
/// USART_SR error bits (PE/FE/NE/ORE) for this interrupt. HAL clears its own
/// ErrorCode before the error callback can see it — see stm32f4xx_it.c.
void KLine_NoteErrorFlags(uint32_t srErrorBits);

/// ISR, from HAL_UART_ErrorCallback for USART1. errorCode is huart->ErrorCode
/// and is normally 0 by now (see above) — the snapshot is what is used. raw
/// is whatever landed in the RX byte.
void KLine_OnUartError(uint32_t errorCode, uint8_t raw);

/// ISR, from HAL_GPIO_EXTI_Callback for L_LINE_Pin. Either edge.
void KLine_OnLLineEdge(void);

/// ISR, from the USART1 IRQ handler's LBD hook. Hardware break detect: the
/// line was low for >= 11 bit times. Fast-init break, or one 5-baud bit.
void KLine_OnBreak(void);

/// HAL's one-byte receive buffer for USART1. Owned here; the callback file
/// hands it back on completion.
extern uint8_t kline_rx_byte;

/// ISR, from the TIM6 tick at 4 kHz. Closes a group on silence.
void KLine_Tick(void);

/// Main loop. Buttons, LED_3 one-shot, periodic counters, pause pages.
/// Call after Buttons_Poll() and before process_sd_log_flushes().
void KLine_Service(void);

/// The K-line mode's main loop, defined in main.c beside USB_MODE_MAIN_LOOP.
/// Never returns.
void KLINE_MODE_MAIN_LOOP(const SystemMode_t *mode);

#endif
