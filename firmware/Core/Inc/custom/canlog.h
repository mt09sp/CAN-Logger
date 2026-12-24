#ifndef CANLOG_H
#define CANLOG_H

#include <stdint.h>
#include <stdbool.h>
#include "can.h"

// options are
// 512 * 40 <=> 5 * 4096 <=> 20K
// 256 * 48 <=> 3 * 4096 <=> 12K
// 512 * 48 <=> 6 * 4096 <=> 24K
#define RECORD_SIZE      48
#define TOTAL_RECORDS    512
#define BUFFER_SIZE      4096 // 4096 multiple for erase-block alignment
#define NUM_BUFFERS      6 // Informational only; size the pool via TOTAL_RECORDS
#define TOTAL_POOL_SIZE  (TOTAL_RECORDS * RECORD_SIZE) // 12288 bytes


// BUFFER CONFIG VALIDATION FLAGS
#define CANLOG_ERR_POOL_NOT_DIV_BUFFER   (1 << 0)  // TOTAL_POOL_SIZE % BUFFER_SIZE != 0
#define CANLOG_ERR_POOL_NOT_DIV_RECORD   (1 << 1)  // TOTAL_POOL_SIZE % RECORD_SIZE != 0
#define CANLOG_ERR_BUFFER_NOT_DIV_4K     (1 << 2)  // BUFFER_SIZE % 4096 != 0

// where we can insert next packet of log data into the buffer
extern volatile uint32_t buf_insert_head_pos;
// where we read from when writing to the sd card.
extern volatile uint32_t buf_read_head_pos;
// Overrun is judged by the distance from the read head to the insert head,
// accounting for wrap-around (see log_ring_buffer_push()).


extern uint8_t *raw_pool;

/**
 * @brief One logged CAN frame, fixed-size and packed so its on-disk
 * layout is exact — no compiler-inserted padding between fields.
 * 48 bytes, chosen so a whole number of records fills a whole number of
 * 4096-byte chunks (48 * 256 = 3 * 4096). Enforced by _Static_asserts in
 * canlog.c; take spare bytes from reserved[] rather than growing the struct.
 */
typedef struct __attribute__((packed)) {
	uint64_t timestamp_us;  // 8 - Continuous, absolute microseconds since boot (never overflows)
	uint32_t id;            // 4 - CAN identifier
	uint8_t  ext;           // 1 - extended -> Y/N
	// No bus field: there is only one bus. The converter sets it to zero.
	uint8_t  dlc;           // 1 - data length, 0-8
	uint8_t  data[8];       // 8 - Data payload
	// at this point it's 22 bytes
	uint16_t write_error;   // 2 -
	uint16_t written;       // 2 -
    uint8_t  div1;          // 1 -
    uint8_t  overruns;      // 1 -
    uint8_t  div2;          // 1 -
	uint16_t sync_error;    // 2 -
    uint8_t  div3;          // 1 -
    // at this point it's 32 bytes
    uint16_t water_mark;			   // 2
    uint16_t high_water_mark   ;       // 2
    // at this point it's 36 bytes
    uint8_t  reserved[12];  // still 1 spare after the 6 phase fields
} CanLogRecord_t;

void Process_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

/// Configure CAN1 to accept every frame and start it running.
///
/// @param activeMode true  = CAN_MODE_NORMAL. The logger ACKs and can transmit.
///                           Required for UDS probing; also the point at which a
///                           firmware bug can affect the bike, not just the log.
///                   false = CAN_MODE_SILENT. Cannot even ACK, so it is
///                           physically incapable of disturbing the bus.
///
/// Re-initialises the peripheral, because silent/active is the SILM bit in
/// CAN_BTR and that is only writable in initialisation mode. Must therefore be
/// called before HAL_CAN_Start(), which it does itself at the end.
uint8_t CANLog_Init(bool activeMode);

/// True if CAN1 was brought up in active (transmitting) mode.
bool CANLog_IsActiveMode(void);

uint32_t CANLog_GetOverrunCount(void);

bool CANLog_SyncRequested(void);

void CANLog_SetSDWriteResult(uint16_t error, uint16_t count );
void CANLog_SetSyncError(uint16_t error);


/// Pause capture. Real frames are still drained out of RX FIFO0 (so the
/// peripheral never blocks or overruns) but are discarded rather than
/// pushed into the ring.
///
/// No sync is forced and nothing is tracked as pending: pausing means "I
/// have enough", so a part-filled chunk left in the ring is expendable and
/// a power-off during the pause is allowed to lose it.
void CANLog_RequestPause(void);

/// Resume capture. The next frame simply appends to whatever was already in
/// the ring and logging continues as normal.
void CANLog_Resume(void);

bool CANLog_IsPaused(void);

/// Throw away anything unflushed by resetting both ring heads to zero (an
/// empty, chunk-aligned ring). Called while paused; guarded internally because
/// synthetic records can still be pushed then.
void CANLog_DiscardPending(void);

/// Insert a user marker into the stream so the PC-side converter can find
/// the point the user flagged. Stub for now.
void CANLog_InsertMarker(void);

/// The same continuous 64-bit microsecond clock every logged record is
/// stamped with. Exposed so the active poll measures its deadlines against
/// exactly the timebase the log is written in, rather than a parallel one
/// that could drift or disagree.
uint64_t CANLog_TimestampUs(void);

/// Push an arbitrary record into the ring, bypassing the spam gate.
///
/// Two users: frames we transmit ourselves (bxCAN cannot hear its own
/// transmissions, so the log only contains what we put in it), and the
/// synthetic 0x7FE state/error records.
///
/// Deliberately bypasses the spam gate. Our own frames would survive it —
/// request and flow control alternate with different payloads at 20 ms
/// spacing — but running them through flood detection would make their
/// survival depend on traffic patterns rather than on design.
///
/// Safe from any context. The ring push is wrapped in a short critical
/// section, because unlike everything else that writes to the ring this is
/// also called from thread context for the per-file header.
void CANLog_EmitRecord(uint32_t id, bool ext, uint8_t dlc, const uint8_t *data);

/// CANLog_EmitRecord() with an explicit timestamp and the 12 reserved bytes.
///
/// For records that describe something that happened EARLIER than the push —
/// a K-line group is pushed when it closes, but stamped with its first byte —
/// and that carry per-record detail the fixed fields have no room for.
/// timestampUs of 0 means "now". reserved may be NULL.
void CANLog_EmitRecordAt(uint64_t timestampUs, uint32_t id, bool ext,
                         uint8_t dlc, const uint8_t *data,
                         const uint8_t *reserved12);

/// Push one no-op padding record into the ring.
///
/// Carries nothing. Its only job is to advance the insert head so a part-filled
/// chunk reaches the card — the SD writer only emits whole BUFFER_SIZE chunks, so
/// a tail under 4096 bytes otherwise waits for traffic that may never come.
///
/// Used by SDWriter_FlushRemainder(). Logged as 0x7FE with CANPOLL_EV_PAD so
/// the desktop can discard them; they are a storage artefact, not bus traffic.
void CANLog_EmitPadRecord(void);

/// True while the key-off spam gate is suppressing a flood of identical
/// frames. Nothing acts on this yet — exposed for a display indicator.
bool CANLog_IsSpamGateActive(void);

/// Call every main loop iteration. Turns off any activity LED left lit by a
/// toggle whose partner never arrived because the events stopped. Only ever
/// switches LEDs off, never on.
void CANLog_ServiceLeds(void);

/// Milliseconds since the last frame arrived on the bus. Measures BUS activity,
/// not capture — frames discarded by a pause or the spam gate still count,
/// because the bike is awake either way. Used for idle detection.
uint32_t CANLog_MsSinceLastFrame(void);

void CANLog_SetHighWaterMark(uint32_t bytes);
uint32_t CANLog_GetHighWaterMark(void);

void Update_Tim5_CAN_MicroSeconds_Count(void);

/// TIM5 wrap: clear the update flag and count the wrap as ONE indivisible
/// step. Called first thing in TIM5_IRQHandler (stm32f4xx_it.c), before
/// HAL's handler. Safe from any context.
void CANLog_Tim5ServiceWrap(void);

/// Main-loop self-check of the 64-bit clock. Repairs a disabled interrupt,
/// stopped counter or stuck wrap flag, and logs CANPOLL_EV_CLOCK_RECOVERED.
/// Cheap: a few register reads when healthy.
void CANLog_ServiceClock(bool emitEvents);

void Update_Tim6_CAN_FakeData_Tick(void);

#endif


