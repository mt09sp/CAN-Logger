#ifndef CANPOLL_H
#define CANPOLL_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Active poll — we make the Yamaha service 0x21 requests ourselves.
 *
 * The constants below were measured on the bike; the reasoning is given
 * next to each one.
 *
 * Short version. Once the ECU is seen broadcasting, send
 *
 *     7E0   02 21 01 55 55 55 55 55
 *
 * and the ECU answers on 7E8 with an ISO-TP First Frame plus five Consecutive
 * Frames, 35 bytes total. Between the two we must send flow control
 *
 *     7E0   30 00 00 55 55 55 55 55
 *
 * or the ECU sends nothing further.
 *
 * We do NOT reassemble. Every frame is logged raw like any other traffic,
 * and the desktop decoder puts the 35 bytes back together. All this
 * module tracks is how many Consecutive Frames are still outstanding, so it
 * knows when a transaction has finished and the next request can go.
 *
 * ROBUSTNESS OVER VOLUME. This is a different objective from the rest of the
 * logger. Zero data loss still governs captured broadcast traffic; it does not
 * govern the poll. A dropped 0x21 cycle costs one sample of a signal being
 * sampled fifty times a second, so every timing constant here is deliberately
 * set wide. Do not tighten them to buy sample rate.
 */

/* ---- Bus identities -------------------------------------------------- */

/*
 * Not defined here. Request, response, functional and presence IDs are all
 * per-bike and live in the BikeDef_t table in bikeconfig.c, selected from the
 * menu or resolved by AUTO from the bus.
 *
 * Each ID is always carried with its width. A numeric ID alone is a hazard:
 * standard 0x23A and extended 0x23A compare equal as integers, so an 11-bit
 * bike's gate could be satisfied by a 29-bit one.
 */

/*
 * The ECU readiness trigger is per-bike and lives in bikeconfig.c. Two traps
 * informed picking the Yamaha's, both measured over two independent key-on
 * cycles, and both the reason it is a named value rather than "any traffic":
 *
 *   0x401 broadcasts 3.2 s BEFORE key-on and is present with the bike off, so
 *         it is not a readiness signal.
 *   ABS (0x260/0x268) leads the ECU by ~0.9 s, so "some traffic exists" does
 *         not mean the ECU is up.
 *
 * 0x23A and 0x245 come up in the same millisecond as the fast ECU frames.
 */

/// A frame we transmitted, handed back for the caller to log.
///
/// Carries its own ID and width rather than the caller assuming: the target is
/// per-bike, and a 29-bit bike's request logged as an 11-bit record would
/// be silently wrong in a way nothing downstream could detect.
typedef struct {
    uint32_t       id;
    bool           ext;
    uint8_t        dlc;
    const uint8_t *data;
} CANPollTxEcho_t;

/* ---- Timing ---------------------------------------------------------- */

/*
 * Inter-transaction breather. The poll is completion-triggered, not periodic:
 * the next request goes out this long after the previous transaction ends,
 * rather than on a fixed period. A hard fixed-period timer (20,000 us is
 * common) can fire the next request while the previous response is still
 * arriving.
 */
#define CANPOLL_GAP_US          5000u

/*
 * How long to wait for the First Frame before giving up on a request.
 *
 * Measured over 4,134 transactions: median 3,748 us, max 4,881 us, no long
 * tail. 8 ms would clear the observed maximum. Widened because our clock
 * starts at HAL_CAN_AddTxMessage() whereas the measurement started from a
 * request already on the wire, and widened again under robustness-over-volume:
 * a gate that discards a valid slow response fails systematically, while one
 * that waits longer before abandoning a dead poll costs nothing we care about.
 *
 * A wide gate cannot cause an overlap, because completion-triggered scheduling
 * means there is no next cycle until this one resolves.
 */
#define CANPOLL_FF_TIMEOUT_US   15000u

/*
 * Only applies once flow control has been sent and we are committed.
 * Measured max First Frame -> last Consecutive Frame is 28,451 us.
 */
#define CANPOLL_CF_TIMEOUT_US   35000u

/* Presence is stale after 5x the trigger's nominal 10 Hz period. Generous
   deliberately: one dropped frame must not stall the poll. */
#define CANPOLL_PRESENCE_STALE_US  500000u

/* ---- Synthetic record IDs -------------------------------------------- */

/*
 * 0x7FE carries logger state and error events, byte 0 an event code. One
 * reserved ID with a subtype byte rather than one ID per event, so this never
 * has to grow further into the ID space.
 *
 * 0x7FF is the spam-gate marker, a separate fixed-format record, and is
 * deliberately NOT folded into this scheme.
 *
 * These exist because a silent poll is ambiguous. If the request stream stops,
 * the log shows an absence, and an absence reads identically whether the ECU
 * went quiet, the presence gate closed, an ACK error inhibited us, or the
 * state machine wedged. One byte of reason code fixes that.
 */
#define CANPOLL_EVENT_ID        0x7FEu

/*
 * K-line data groups. EXTENDED, not standard, per the cross-device allocation:
 *   0x7FE std  logger events      0x7FD ext  reserved
 *   0x7FC ext  reserved             0x7FB ext  K-line data (this)
 * An extended ID this low is one no 11-bit bike bus can produce, so it cannot
 * be mistaken for a real frame even in a mixed file.
 */
#define KLINE_DATA_ID           0x7FBu

/* Firmware version lives in main.h (FW_VERSION_MAJOR/MINOR/STRING). */

typedef enum {
    CANPOLL_EV_PRESENCE_GAINED   = 0x01,  /* [1..2] trigger ID              */
    CANPOLL_EV_PRESENCE_LOST     = 0x02,  /* [1..2] trigger ID, [3..4] ms   */
    CANPOLL_EV_TX_INHIBITED      = 0x03,  /* [1] reason                     */
    CANPOLL_EV_TX_RESUMED        = 0x04,

    /*
     * Capture paused and resumed by the user.
     *
     * Not a poll concern at all — they live here because this is where the
     * 0x7FE record format is owned, and one owner beats two.
     *
     * Without them a pause is indistinguishable in the log from a bus that
     * went quiet, a card stall, or a firmware fault, and working out which
     * would take an overrun count, a water mark and the phase of the counter
     * snapshots.
     */
    CANPOLL_EV_PAUSED            = 0x05,
    CANPOLL_EV_RESUMED           = 0x06,
    CANPOLL_EV_ACK_ERROR         = 0x10,  /* [1] transmit error counter     */
    CANPOLL_EV_BUSOFF_ENTERED    = 0x11,
    CANPOLL_EV_BUSOFF_RECOVERED  = 0x12,
    CANPOLL_EV_POLL_SKIPPED      = 0x20,  /* no first frame within the gate */
    CANPOLL_EV_RESPONSE_TRUNCATED= 0x21,  /* CFs stopped after FC was sent  */

    /*
     * No free transmit mailbox. [1] 0 = request, 1 = flow control.
     *
     * The only failure in the whole design that otherwise leaves NO trace:
     * CANLog_EmitRecord() is reached only after a successful AddTxMessage(),
     * so a full mailbox produces neither an event record nor the 0x7E0 request
     * record. It presents as an unexplained gap in an otherwise metronomic
     * request stream.
     */
    CANPOLL_EV_TX_FAIL           = 0x22,

    /*
     * A frame was refused by the transmit whitelist and NOT sent.
     * [1] PCI byte, [2] service byte.
     *
     * Reaching this is a firmware bug rather than a bus condition — the
     * whitelist exists so a bad service byte is unreachable by construction —
     * so it is worth being loud about rather than silently dropping.
     */
    CANPOLL_EV_TX_REFUSED        = 0x23,

    /*
     * The effective bike definition changed. [1] BikeId_t, 0 = none.
     *
     * Covers a live menu selection and an AUTO resolution alike. Worth logging
     * because it changes which IDs everything after it refers to — without it,
     * a file spanning a change is ambiguous about what the poll was even
     * talking to.
     */
    CANPOLL_EV_BIKE_CHANGED      = 0x24,

    /*
     * The 64-bit timestamp clock was found broken and repaired in place by
     * CANLog_ServiceClock(). Should NEVER appear; it guards against the TIM5
     * wrap count silently not running (see main.c).
     *
     *   [1]    what was wrong, bits: 0x01 update interrupt disabled (UIE)
     *                                0x02 TIM5 NVIC line disabled
     *                                0x04 counter stopped (CEN)
     *                                0x08 wrap flag stuck, wrap folded in
     *   [2..3] recoveries since boot, big-endian, saturating
     *
     * Records BEFORE this one may carry wrong timestamps (2^32 us low, or a
     * frozen clock if 0x04). Records after it are right. Rate-limited to one
     * per second, so a persistent fault is visible without flooding.
     */
    CANPOLL_EV_CLOCK_RECOVERED   = 0x25,

    /*
     * Identification scan, 0x40 block. Emitted by candiag.c through
     * CANPoll_EmitEvent() so there is still one owner of the 0x7FE format.
     *
     * These are what turn a scan from a burst of unexplained traffic into
     * something readable at a desk: where it started, who answered, and what
     * the totals were. Everything else about the scan is in the raw frames.
     */
    CANDIAG_EV_SCAN_START        = 0x40,  /* [1] 0 = simple, 1 = advanced     */
    /*
     * A module, and HOW IT WAS FOUND.
     *
     *   [1..4]  response ID, big-endian
     *   [5]     discovery source bits
     *             0x01  answered 7DF 02 01 00     (OBD-II)
     *             0x02  answered 7DF 02 10 03     (UDS)
     *             0x04  answered 7E0..7E7 02 10 03 (physical probe)
     *
     * Byte 5 exists because OBD discovery alone gives a wrong answer. On the
     * Yamaha it finds one module, which is true of the question asked and false
     * of the bike: 0x7EB and 0x7EE do not implement Mode 01 and so cannot
     * answer OBD discovery, while answering 10 03 immediately.
     *
     * A module that answers only the physical probe is different again — it is
     * not listening to the functional address at all.
     *
     * A source mask of ZERO is meaningful rather than a bug: it means the module
     * answered during the physical probe but from an ID that is not the paired
     * response for the address being probed. ISO 15765 says that cannot happen.
     * Worth surfacing prominently if it ever does.
     *
     * One record per module, emitted after ALL passes have run, so the mask is
     * complete. This also means 0x41 never precedes the frame that provoked
     * it.
     */
    CANDIAG_EV_MODULE_FOUND      = 0x41,
    CANDIAG_EV_SCAN_DONE         = 0x42,  /* [1..2] requests, [3..4] answered */
    CANDIAG_EV_SCAN_ABORT        = 0x43,
    CANDIAG_EV_NO_ANSWER         = 0x44,  /* request timed out                */
    CANDIAG_EV_TRUNCATED         = 0x45,  /* CFs stopped after flow control   */

    /*
     * NRC 0x78 — the ECU asked for more time, and the deadline extended to
     * P2* as a result. Logged because it explains a multi-second gap that
     * would otherwise read as the scan having stalled.
     */
    CANDIAG_EV_PENDING           = 0x46,

    /*
     * Intermediate-read outcome, one per known 0x21/0x22 read (see
     * IntermediateRead_t). The reply frames are logged raw like everything
     * else; this is the ADDITIVE cross-check, never a filter.
     *   [1] service (0x21/0x22)
     *   [2] id low byte (local ID or DID low)
     *   [3] result: 0 = single-frame OK, 1 = multi-frame OK, 2 = refused (NRC)
     *   [4] actual payload length, or the NRC byte when refused
     *   [5] expected payload length from the ECU image (0 = unknown)
     */
    CANDIAG_EV_READ_RESULT       = 0x47,

    /*
     * Padding. Carries nothing and means nothing — its only job is to advance
     * the ring's insert head so a part-filled chunk reaches the card.
     *
     * The SD writer only ever emits whole BUFFER_SIZE chunks, so anything under
     * 4096 bytes waits for more traffic to push it out. On a bus that keeps
     * broadcasting that always arrives. On a non-broadcasting bus — or after a
     * user-initiated diagnostic run that is the last thing to happen — it never
     * does, and the results die in RAM at power-off.
     *
     * Discard these on the desktop. They are an artefact of the storage layer,
     * not bus traffic, and a run of them marks the end of a deliberate flush.
     */
    CANPOLL_EV_PAD               = 0x50,

    /*
     * RESERVED, never emitted — see SDWriter_FlushRemainder().
     *
     * There is deliberately no separate flush-outcome record. One would need a
     * second drain lap to persist itself, and would only survive when the SD
     * was healthy — i.e. when the outcome was never in doubt. In the failing
     * case it would be stranded by the same fault it was meant to warn about.
     * The pad records carry the water mark inline instead, so "did the ring
     * reach empty" is read from the stream in all cases.
     *
     * A decoder should treat 0x51 as a padding-class record to ignore.
     */
    CANPOLL_EV_FLUSH_DONE        = 0x51,

    /*
     * Scan counters at completion.
     *   [1..2] answered   [3..4] refused (negative responses)   [5] timeouts
     *
     * Separate from SCAN_DONE because together they do not fit in eight bytes,
     * and because this one exists for a different reason.
     *
     * THIS IS THE STATE MACHINE'S OWN ACCOUNT, and that is the point. The raw
     * frames say what happened on the bus; these say what candiag BELIEVED
     * happened. Where the two disagree, the bug is in the sequencer rather than
     * on the wire — and that is precisely the class of fault that is otherwise
     * invisible, because a mis-tracked transaction still logs its frames
     * perfectly.
     *
     * Timeouts are one saturating byte; if there are more than 255 of them the
     * exact number has stopped being the interesting part.
     */
    CANDIAG_EV_SCAN_COUNTS       = 0x52,

    /*
     * Periodic counter snapshot, big-endian, 16-bit saturating:
     *   [1..2] skipped   [3..4] truncated   [5..6] transmit failures
     *
     * Belt and braces. All three are derivable from the stream by counting,
     * but the onset latches deliberately discard the totals to avoid a 50 Hz
     * flood, and there is no file footer to fall back on — a ride ends with
     * the power being cut, not a clean close.
     *
     * transactionCount is deliberately absent: it is genuinely derivable by
     * counting FF+CF sequences, and it would not fit in 16 bits over a ride
     * anyway. Acknowledgement and bus-off errors are absent because they are
     * already logged individually.
     */
    CANPOLL_EV_COUNTERS          = 0x30,

    /*
     * ---- K-line mode, 0x60-0x6F. See kline.h for the data record itself. ----
     *
     * All timestamps on these are the moment of the event, same as the UART
     * delivered it; the error events in particular are timed like bytes
     * because for the init sequences they ARE the data (one framing error per
     * 200 ms low of a 5-baud address, one per 25 ms fast-init break).
     */
    KLINE_EV_MODE_START          = 0x60,  /* [1] baud/100, [2] 1 = RX only     */
    KLINE_EV_PAUSED              = 0x61,
    KLINE_EV_RESUMED             = 0x62,
    /* UART errors: [1] raw byte, [2] HAL error bits, [3..4] gap since the
       previous byte-or-error in ms LE (0xFFFF = first), [5..6] re-arm count */
    KLINE_EV_FRAMING             = 0x63,  /* FE: a break, or a 5-baud bit      */
    KLINE_EV_NOISE               = 0x64,
    KLINE_EV_OVERRUN             = 0x65,  /* UART ORE — a byte lost in the UART */
    KLINE_EV_PARITY              = 0x66,
    KLINE_EV_UART_OTHER          = 0x67,
    KLINE_EV_L_EDGE              = 0x68,  /* [1] L-line level after the edge   */
    /* Hardware LIN break detect: K low for >= 11 bits. [1..2] gap since the
       previous byte/error/break in ms LE. The framing error for the same low
       usually follows it; the break event is the authoritative one. */
    KLINE_EV_BREAK               = 0x6C,
    /* Counters. A every second while capturing; A, B, TIMING on pause pages. */
    KLINE_EV_COUNTERS_A          = 0x69,  /* [1..3] bytes, [4..5] groups, [6..7] re-arms */
    KLINE_EV_COUNTERS_B          = 0x6A,  /* [1..2] framing, [3..4] noise, [5..6] overrun, [7] parity+other */
    KLINE_EV_TIMING              = 0x6B,  /* [1..2] max gap ms, [3..4] min gap 0.1ms, [5..6] L edges, [7] last byte */

    /*
     * ---- Frame filter, 0x70-0x7F. See filter.h. ----
     * Multi-byte values big-endian.
     *
     *   0x70 ACTIVE    [1] filter id [2] mfg id [3..4] model id
     *                  [5] bike profile (BikeId) [6] flags: bit0 saved-on,
     *                  bit1 temporary override in force
     *   0x71 INACTIVE  [1] reason (FILTER_OFF_*) [2] filter id, 0 = none
     *   0x72 PARAMS    [1..2] period ms [3..4] window ms
     *                  [5] drop count [6] rate count [7] trigger count
     *   0x73 RULE      [1] kind 1 drop / 2 rate / 3 trigger [2] index
     *                  [3] 1 = extended [4..7] id
     *   0x74 TRIGBYTES [1] trigger index [2] part: 0 mask[0..3], 1 mask[4..7],
     *                  2 value[0..3], 3 value[4..7] [3..6] the four bytes
     *   0x75 EVSTART   [1] trigger index [2] 1 = extended [3..6] trigger id
     *   0x76 EVEND     [1..2] extensions (saturating) [3..6] duration ms
     *   0x77 COUNT     [1] kind 1 drop / 2 rate [2] index [3..6] cumulative
     *                  count — drop: frames dropped; rate: frames overwritten
     *                  in the latch before they could be emitted
     *   0x78 LOADED    [1] filter id [2] bike profile [3] 0 ok / 1 error
     *                  [4..5] error line [6] error code
     *
     * Rate-limited frames are NOT event records — they are the real frames,
     * emitted late from the latch with their original timestamps, marked
     * reserved[0] = 0x01. Sort by timestamp, not by record order.
     */
    FILTER_EV_ACTIVE             = 0x70,
    FILTER_EV_INACTIVE           = 0x71,
    FILTER_EV_PARAMS             = 0x72,
    FILTER_EV_RULE               = 0x73,
    FILTER_EV_TRIGBYTES          = 0x74,
    FILTER_EV_EVSTART            = 0x75,
    FILTER_EV_EVEND              = 0x76,
    FILTER_EV_COUNT              = 0x77,
    FILTER_EV_LOADED             = 0x78,

    CANPOLL_EV_FILE_HEADER       = 0x80
} CANPollEvent_t;

/* Reason codes for CANPOLL_EV_TX_INHIBITED. */
typedef enum {
    CANPOLL_INHIBIT_PRESENCE_LOST = 0x01,
    CANPOLL_INHIBIT_ACK_ERROR     = 0x02,
    CANPOLL_INHIBIT_BUSOFF        = 0x03,
    CANPOLL_INHIBIT_SILENT_MODE   = 0x04
} CANPollInhibitReason_t;

/* ---- Interface ------------------------------------------------------- */

typedef enum {
    CANPOLL_DISABLED = 0,  /* silent mode, or inhibited by an error         */
    CANPOLL_GATED,         /* presence not established                      */
    CANPOLL_IDLE,          /* waiting out the inter-transaction gap         */
    CANPOLL_AWAIT_FF,      /* request sent, waiting for the First Frame     */
    CANPOLL_AWAIT_CF       /* flow control sent, counting frames down       */
} CANPollState_t;

/// Prepare the poll. Called from CANLog_Init(), before TIM6 starts ticking and
/// before HAL_CAN_Start() — both of those can deliver an interrupt in here the
/// instant they run.
///
/// @param activeMode  DIP_1. False leaves the state machine in
///                    CANPOLL_DISABLED permanently. Silent is not "active with
///                    the transmits skipped": a silent peripheral cannot start
///                    a transmission, so a queued frame would never complete
///                    and the mailboxes would fill with no visible symptom.
///
void CANPoll_Init(bool activeMode);

/// Feed every received frame in, from the RX ISR, before any gating.
///
/// Handles three things: stamping presence, answering a First Frame with flow
/// control, and counting Consecutive Frames down. Must be called even while
/// logging is paused — pause is about capture, not about the bus, and a
/// transaction already in flight still needs its flow control.
///
/// @return The 8 bytes we transmitted in response, or NULL if we sent nothing.
///
/// The caller must log this **after** logging the received frame, so the
/// response appears after its cause. It is returned rather than logged here
/// because this function runs near the top of the RX ISR — deliberately, so
/// flow control is not queued behind record-building — which means logging it
/// on the spot puts it in the ring one row ahead of the First Frame that
/// provoked it. Correct on the wire, wrong-looking in the file.
///
/// Returning it also gets the pause rule for free: a paused ISR discards the
/// received frame and never reaches the echo, so our own transmission is
/// dropped from the log too. Pause suppresses traffic in both directions.
///
/// Points at static storage, so it needs no lifetime management. Valid until
/// the next call, which in a single ISR context means until the caller has
/// finished with it.
const CANPollTxEcho_t *CANPoll_OnRxFrame(uint32_t id, bool ext, uint8_t dlc,
                                         const uint8_t *data,
                                         uint64_t timestampUs);

/// Drive the state machine. Called from the TIM6 tick at 4 kHz, which is a
/// cadence source rather than a metronome — completion drives the poll rate,
/// not this.
void CANPoll_Tick(void);

/// Report a CAN error from HAL_CAN_ErrorCallback(). An acknowledgement error
/// means nobody is listening; the node goes error-passive (it does not reach
/// bus-off from ACK errors alone) and there is no point continuing to transmit.
/// Bus-off, when it does happen, costs RECEPTION, not just transmission, which
/// is why this path matters.
void CANPoll_OnCanError(uint32_t errorCode);

/// Put one frame on the wire, to an arbitrary target.
///
/// THE ONLY TRANSMIT PATH IN THE FIRMWARE. Everything goes through here so the
/// service whitelist is enforceable in one place — the poll, the identification
/// scan, and anything added later. Do not add a second.
///
/// Refuses anything whose service byte is not permitted: `0x01`, `0x09`,
/// `0x21`, `0x22`, `0x3E`, and `0x10` with sub-function `0x01` or `0x03` only.
/// A refusal is counted and logged as `0x7FE 0x23` and nothing reaches the bus.
///
/// @param targetId   physical or functional request ID
/// @param targetExt  true for a 29-bit identifier
/// @param payload    exactly 8 bytes, ISO-TP framed, padded 0x55
///
/// @return What was transmitted, for the caller to log, or NULL if nothing was
///         sent — refused by the whitelist, or no free mailbox.
///
/// NOTHING IS LOGGED HERE. The caller decides when, because the two existing
/// callers need the record in different places: a request can be logged the
/// moment it is enqueued, a flow control must wait until after the frame that
/// provoked it.
const CANPollTxEcho_t *CANPoll_SendTo(uint32_t targetId, bool targetExt,
                                      const uint8_t *payload);

/// Write a 0x7FE event record.
///
/// Public so canlog.c can log pause and resume through the same path, rather
/// than a second module growing its own idea of what a 0x7FE looks like.
///
/// ALWAYS logged, including while capture is paused. That is the whole point:
/// events explain the gaps, so suppressing them during a gap would defeat
/// them. Traffic — received frames and our own transmissions — is what pause
/// suppresses.
///
/// @param event      One of CANPollEvent_t.
/// @param payload    Event-specific bytes, or NULL.
/// @param payloadLen 0-7. Byte 0 of the record is always the event code.
void CANPoll_EmitEvent(uint8_t event, const uint8_t *payload, uint8_t payloadLen);

/// Emit the per-file header record. Called once per log file, from the point
/// the file is actually created, so every file explains itself with no
/// external notes.
///
/// @param logIndex  Sequential file index, big-endian in the record.
/// @param dipBits   bit0 CAN active, bit1 I2C/serial, bit2 USB drive.
///
///                  Bit 3 is reserved and always zero. Decoders should not
///                  assign it a meaning.
void CANPoll_EmitFileHeader(uint32_t logIndex, uint8_t dipBits);

CANPollState_t CANPoll_GetState(void);
uint32_t CANPoll_GetTransactionCount(void);
uint32_t CANPoll_GetSkipCount(void);
uint32_t CANPoll_GetTruncatedCount(void);
uint32_t CANPoll_GetTxFailCount(void);
uint32_t CANPoll_GetAckErrorCount(void);
uint32_t CANPoll_GetBusOffCount(void);

/// Frames the transmit whitelist refused. Non-zero means a firmware bug —
/// nothing on the bus can cause this.
uint32_t CANPoll_GetRefusedCount(void);

#endif
