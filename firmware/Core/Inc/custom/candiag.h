#ifndef CANDIAG_H
#define CANDIAG_H

#include <stdint.h>
#include <stdbool.h>
#include "canpoll.h"

/*
 * Menu-driven identification scan. READ ONLY.
 *
 * Nothing here writes, resets, actuates, clears, unlocks or flashes. That is
 * not a promise made by these tables — it is enforced by the service whitelist
 * inside CANPoll_SendTo(), which is the only transmit path in the firmware.
 * A typo in a DID table is harmless; a typo in a service byte is refused.
 *
 * Follows ISO 15765-4 / ISO 14229 (UDS) and SAE J1979 (OBD-II).
 *
 * TWO LEVELS
 *
 *   SIMPLE    OBD-II only. Mode 01 supported-PID bitmaps, then Mode 09 vehicle
 *             information. Legislated, read-only, and needs no diagnostic
 *             session at all — so it cannot change any module's state.
 *
 *   ADVANCED  Everything Simple does, plus UDS. Separate from Simple because it
 *             CAN change a module's session state, and that deserves its own
 *             menu row rather than being a flag on the first.
 *
 *             1. 7DF 02 01 00      OBD broadcast     enumerate
 *             2. 7DF 02 10 03      UDS broadcast     enumerate
 *             3. 7DF 02 10 01      everyone back to default
 *             4. per enumerated module:
 *                  Mode 01 bitmap chain
 *                  Mode 09, driven by its own bitmap
 *                  10 03, the 0x22 sweep, then 10 01 before moving on
 *             5. per address in 7E0..7E7 that answered neither broadcast:
 *                  10 03; if it answers, sweep it and close it
 *
 *             STEP 3 IS NOT HOUSEKEEPING. This ECU refuses OBD-II outright
 *             while an extended session is open — a controlled pair of
 *             captures shows 41 00 in Simple and 7F 01 11 in Advanced for the
 *             identical request. Without the reset, step 4 loses Mode 01 and
 *             Mode 09 on every module.
 *
 *             STEP 5 IS UDS ONLY. No Mode 01, no Mode 09. A module that has
 *             ignored two broadcasts is a poor bet for OBD-II, and this is
 *             already the most speculative thing the scan does. It runs last
 *             for the same reason.
 *
 * RESULTS GO TO THE LOG, NOT THE SCREEN.
 *
 * Every frame — our requests, our flow control, every response and every
 * refusal — is captured raw through the normal path and decoded on the
 * desktop, exactly like everything else this logger records. 128x160 cannot
 * hold per-module PID maps, a VIN, a calibration ID and a CVN, and building a
 * second decoder on the device to show a worse version of what the desktop
 * already does would be the wrong place to spend the flash.
 *
 * The screen shows progress and a short summary. The answer is on the card.
 *
 * NEGATIVE RESPONSES ARE DATA. A sweep across identifiers is SUPPOSED to be
 * mostly refusals — that is how the supported set gets mapped. NRC 0x31
 * "request out of range" is the normal answer, and NRC 0x33 "security access
 * denied" is materially more interesting because it means the identifier
 * exists but is locked.
 */

/* ---- Limits ---------------------------------------------------------- */

/*
 * How many responders the table can hold.
 *
 * NOTHING SEEDS THIS. moduleCount starts at zero and only AddModule()
 * increments it, only when a frame arrives answering the service the current
 * pass just asked. There is no address list behind it — three on the Yamaha
 * means three distinct IDs actually replied.
 *
 * Deliberately NOT 8, although 8 looks generous for a motorcycle. 8 is the
 * exact width of the mandated response range 0x7E8-0x7EF, so a limit of 8 is
 * unfalsifiable on an ISO 15765-4 bus and would fail silently the moment the
 * scan met any other kind.
 *
 * 32 is four of those eight-slot blocks. Four because the common references list
 * three alternative physical ranges beyond the mandated one:
 *
 *     0x7E0-0x7E7   ISO 15765-4, the only one we address today
 *     0x710-0x717   European platforms
 *     0x7A0-0x7A7   Asian and US platforms
 *     0x600-0x607   body, cabin and interior buses
 *
 * We do not scan those yet and may never on a motorcycle. Sized for them
 * anyway: capacity is preferred over reacting to an overflow. The array is
 * the cheap part — 160 bytes against 40 — and the expensive part is
 * discovering the limit later, on a car, from a truncated module list that
 * reads exactly like a complete one.
 *
 * Scan time is unaffected: it scales with what answers, not with capacity.
 *
 * Overflow still drops silently. At 32 that means either four fully populated
 * address blocks or something genuinely strange, and neither is a case worth
 * pre-judging.
 */
#define CANDIAG_MAX_MODULES     32u

/*
 * How many addresses the blind probe walks. SET BY THE ADDRESSING WIDTH, which
 * is why there are two of them.
 *
 * 11-bit: one physical block, 0x7E0..0x7E7. Eight is the whole block and the
 * scheme fixes it — this is not a capacity choice.
 *
 * 29-bit normal fixed: the target address is a whole byte in 0x18DA{TA}F1, so
 * the space is 256 wide and there is no block structure to stop at. That
 * sounds expensive and is not: at CANDIAG_PHYS_US per address the full sweep
 * is 25.6 s, which buys COMPLETE coverage of the 29-bit physical space. The
 * 11-bit probe, by contrast, only ever covers one of several plausible blocks
 * (0x7E0 but not 0x710, 0x7A0 or 0x600).
 *
 * SEPARATE FROM CANDIAG_MAX_MODULES ON PURPOSE. On 11-bit both could be 8,
 * but they mean entirely different things: these are how many slots the probe
 * walks, that one is how many responders the table holds. Sharing a literal
 * would quietly couple them, so raising the table would look like it should
 * lengthen the probe, or lengthening the probe would look like it needed a
 * bigger table. Neither is true — and note that a probe find is
 * NOT added to the module table at all, so MAX_MODULES does not bound the
 * probe's running time. See the note on the worst case in candiag.c.
 */
#define CANDIAG_PHYS_SLOTS_11    8u
#define CANDIAG_PHYS_SLOTS_29  256u

/*
 * Our own address, excluded from the 29-bit probe.
 *
 * In normal fixed addressing the tester is source 0xF1, so 0x18DAF1F1 is a
 * request from us to us. Nothing would answer it, but it would be a frame on
 * the bus claiming to be a diagnostic request to the tester, which is noise in
 * a capture whose whole purpose is working out who is who.
 */
#define CANDIAG_TESTER_SA       0xF1u

/*
 * How each module was found. A module is asked for three times, three ways, and
 * which of them it answers is architecture information in its own right.
 *
 * The Yamaha is the worked example of why this matters. OBD discovery alone
 * finds one module, 0x7E8, which reads like a fact about the bike and is not —
 * 0x7EB and 0x7EE are listening on 0x7DF the whole time and appear ZERO times
 * across 67,328 records of an OBD-only scan, because they do not implement
 * Mode 01. They answer 10 03 immediately.
 *
 * A module that answers only when addressed directly is different again: it is
 * not listening to the functional address at all, which is worth knowing before
 * anyone concludes it is absent.
 */
#define CANDIAG_SRC_OBD         0x01u   /* answered functional 02 01 00       */
#define CANDIAG_SRC_UDS         0x02u   /* answered functional 02 10 03       */
#define CANDIAG_SRC_PHYS        0x04u   /* answered a physical 02 10 03       */
/*
 * 0x08 — answered functional 02 3E 00. Based on measurement, not theory.
 *
 * In a capture of Honda's own tool, it broadcasts 02 3E 00 to 0x18DBFFF1 and
 * gets 02 7E 00 back from BOTH 0x18DAF110 and 0x18DAF11A, inside 4 ms. Nothing
 * else in that capture enumerates the second module — the functional Mode 01
 * reads on 0x18DB33F1 get no answer from 0x1A at all.
 *
 * So on that bus TesterPresent is the only proven enumerator, and it is also
 * the gentlest: 3E 00 with the suppress bit clear obliges a reply and changes
 * no state whatever, where 10 03 moves every responder into an extended
 * session. Which of the three a module answers is the architecture
 * information — "here but will not open a session" is a real category.
 */
#define CANDIAG_SRC_PRES        0x08u   /* answered functional 02 3E 00       */

/* ---- Timing ---------------------------------------------------------- */

/*
 * All deliberately slack. This is a one-shot procedure a human triggered from
 * a menu while stationary — nothing about it is rate-sensitive, and the entire
 * scan finishing a second later is invisible. Robustness over volume applies
 * here even harder than it does to the poll.
 */

/*
 * How long to listen after ONE functional request before deciding that is
 * everybody.
 *
 * Measured, on this bike, from a capture of two `7DF 02 10 03`
 * broadcasts:
 *
 *     0x7E8   +5,308 us   +3,391 us
 *     0x7EB   +6,368 us   +4,368 us
 *     0x7EE  +13,355 us  +11,826 us     <- consistently 7-8 ms behind the rest
 *
 * 200 ms is 15x the slowest observed. The margin is the point: 0x7EE is the
 * straggler, and a window sized to the fast two would silently lose exactly
 * the module we did not already know about.
 */
#define CANDIAG_DISCOVER_US     200000u

/*
 * Per address in the blind probe, which is a different shape from a broadcast:
 * one request with one possible responder, rather than one request with many.
 *
 * Shorter for that reason, and because several run back to back. 100 ms against
 * a P2 of 50 ms, and the slowest broadcast answer measured above was 16.6 ms.
 */
#define CANDIAG_PHYS_US         100000u

/* Per request, first or single frame. Generous against a UDS P2 of 50 ms —
   every measured response on the test ECU landed inside 5 ms. */
#define CANDIAG_RESPONSE_US     100000u

/*
 * P2* — the deadline once the ECU has sent NRC 0x78, "response pending".
 *
 * 5 s is the UDS default and it is not a guess. A short deadline (100 ms) has
 * been measured to fail: the ECU said "wait" to a calibration-checksum read,
 * the tester gave up 100 ms later, and the ECU was STILL working on it eight
 * seconds afterwards — repeating 0x78 twice more across two subsequent scans.
 *
 * The damage is not the one lost answer. A UDS server handles one request at a
 * time, so while it is busy it ignores everything else sent to it: the next
 * request in that scan timed out, and the entire following Advanced scan
 * managed one answer in forty-one requests. Abandoning a request the ECU has
 * not abandoned poisons every request after it.
 */
#define CANDIAG_PENDING_US     5000000u

/*
 * Gap after a timeout, rather than the usual inter-request breather.
 *
 * A timeout means the ECU did not answer, and the most likely reason is that it
 * is busy with something else. Following it immediately with the next request
 * is how one stuck transaction becomes forty. Twenty times the normal gap costs
 * nothing on a procedure that runs for seconds.
 */
#define CANDIAG_RECOVER_US      100000u

/* Consecutive frames, once flow control has been sent and we are committed. */
#define CANDIAG_CF_US           100000u

/* Breather between requests. ONE REQUEST OUTSTANDING AT A TIME is a protocol
   constraint rather than pacing: two transactions on one request/response pair
   cannot be told apart, and a captured worked example shows that
   killing an answer at the transport layer with silence rather than a
   refusal. */
#define CANDIAG_GAP_US          5000u

/* ---- Interface ------------------------------------------------------- */

typedef enum {
    CANDIAG_IDLE = 0,

    /* ---- enumeration, once per scan ---- */
    /*
     * One phase, driven by a table of (service x functional address). See
     * DISCOVERY[] and FuncAddr[] in candiag.c — the pass count is 1 for Simple,
     * 3 on an 11-bit Advanced scan, and 6 on Honda where the OBD and UDS
     * functional addresses differ.
     */
    CANDIAG_DISCOVER,
    CANDIAG_SESSION_RESET, /* functional 02 10 01, undo what discovery opened */

    /* ---- per enumerated module ---- */
    CANDIAG_MODE01,        /* chained supported-PID bitmaps                   */
    CANDIAG_MODE09,        /* vehicle information, driven by its own bitmap   */
    CANDIAG_INTERMEDIATE,  /* known per-bike 0x21/0x22 reads, ECM only, both  */
    CANDIAG_SESSION_OPEN,  /* physical 10 03, advanced only                   */
    CANDIAG_MODE22,        /* identifier reads, advanced only                 */
    CANDIAG_EVENTREAD,     /* service 0x12 saved events, advanced, ECM only   */
    CANDIAG_SESSION_CLOSE, /* physical 10 01, before moving to the next       */

    /* ---- blind probe, last, advanced only ---- */
    CANDIAG_PROBE,         /* 10 03 to addresses that answered no broadcast   */

    CANDIAG_DONE,
    CANDIAG_REFUSED        /* could not start — wrong profile, silent mode    */
} CANDiagPhase_t;

/// Begin a scan. Caller must have paused capture — the menu already has.
///
/// @param advanced false = OBD-II only, true = plus session control and 0x22.
/// @return false if it cannot run, with the reason available from
///         CANDiag_GetRefusal(). Refuses in silent mode, on a profile with no
///         diagnostic definition, and while one is already running.
bool CANDiag_Start(bool advanced);

/// Give up immediately. Any in-flight transaction is abandoned; the ECU is
/// left to time out on its own, which costs it nothing.
void CANDiag_Abort(void);

/// Drive the sequence. From the TIM6 tick, same as the poll — deadlines are
/// measured in microseconds against CANLog_TimestampUs(), so an f_sync() stall
/// in the main loop delays detection rather than corrupting it.
void CANDiag_Tick(void);

/// Feed received frames in, from the RX ISR, before any gating.
///
/// @return What we transmitted in response, for the caller to log AFTER the
///         received frame's own record, or NULL. Same contract and the same
///         reason as CANPoll_OnRxFrame().
const CANPollTxEcho_t *CANDiag_OnRxFrame(uint32_t id, bool ext, uint8_t dlc,
                                         const uint8_t *data,
                                         uint64_t timestampUs);

bool           CANDiag_IsRunning(void);
CANDiagPhase_t CANDiag_GetPhase(void);
const char    *CANDiag_GetPhaseName(void);
const char    *CANDiag_GetRefusal(void);

uint8_t  CANDiag_GetModuleCount(void);
uint8_t  CANDiag_GetModuleIndex(void);
uint16_t CANDiag_GetRequestCount(void);
uint16_t CANDiag_GetAnsweredCount(void);
uint16_t CANDiag_GetRefusedCount(void);   /* negative responses — expected    */
uint16_t CANDiag_GetTimeoutCount(void);

/// NRC 0x78s seen — "the ECU asked for more time".
///
/// For the progress display. A response-pending wait changes nothing else on
/// screen, so on a read that takes 19.8 s this is the only thing that moves,
/// and it moves once every four seconds. That is the difference between a user
/// waiting and a user pulling the power on a scan that is working.
uint16_t CANDiag_GetPendingCount(void);

/// True when something changed that the screen should show. Reading it clears
/// it. Exists so the sequencer never touches the ST7735 from an interrupt —
/// SPI writes belong in the main loop.
bool CANDiag_TakeDirty(void);

#endif
