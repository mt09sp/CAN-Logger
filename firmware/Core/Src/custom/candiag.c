#include "candiag.h"
#include "canlog.h"
#include "bikeconfig.h"
#include <string.h>

/*
 * See candiag.h for what this is, the safety argument and the standards it
 * follows.
 *
 * CONTEXT: CANDiag_Tick() runs from TIM6 and CANDiag_OnRxFrame() from CAN1_RX0,
 * both at NVIC preemption priority 1, so they serialise and need no guarding
 * against each other. CANDiag_Start() and CANDiag_Abort() run from the main
 * loop via the menu — but only while nothing is in flight, because a scan
 * cannot start while one is running and Abort only clears state.
 */

/* ------------------------------------------------------------------ */
/* Request shapes                                                      */
/* ------------------------------------------------------------------ */

/*
 * Mode 09, driven by the module's own bitmap rather than a fixed list.
 *
 * A fixed list is wrong in both directions. On the test Yamaha the bitmap
 * reads `49 00 15 40 08 00` — the supported set is 04, 06, 08, 0A and 15. A
 * typical fixed list of { 00, 02, 04, 06, 08 } spends a request on 02, which
 * this bike does not support and refuses, and never asks for 0A or 15 at all.
 *
 *     0x0A  ECU NAME. The direct answer to "what is this module", and the whole
 *           reason the unknown responders at 0x7EB and 0x7EE are worth probing.
 *     0x15  Not defined by ISO anywhere. The ECU says it exists. No fixed list
 *           could ever produce that find.
 *
 * A refusal is cheap, and "this module refused VIN" beats an inferred absence
 * — but the bitmap is not a claim we have to choose whether to trust, it is
 * the module telling us its own structure. Asking what it advertises AND
 * recording the refusals for what it does not is not available from a list
 * written on another continent.
 *
 * Layout: the bitmap at 0x00 covers InfoTypes 0x01-0x20, the one at 0x20 covers
 * 0x21-0x40, and so on. Four bytes, MSB of the first = InfoType 0x01.
 *
 * ODD INFOTYPES ARE MESSAGE COUNTS for the even one following — 0x03 says how
 * many calibration IDs exist, 0x04 returns them. We ask for both when both
 * are advertised. The counts matter on a module carrying two calibrations.
 */
#define MODE09_MAX_BLOCKS    8u

/*
 * Mode 01 supported-PID bitmaps. 0x00 covers PIDs 0x01-0x20, 0x20 covers
 * 0x21-0x40, and so on. Bit 0 of the LAST data byte of each response says
 * whether the next bitmap in the chain is supported, so we only ask for one if
 * we were told it exists.
 *
 * Eight is the whole range and the chain stops itself long before that on
 * anything real.
 */
#define MODE01_MAX_BITMAPS   8u

/*
 * The discovery matrix. Every service we know how to ask, to every functional
 * address the profile defines.
 *
 * SERVICE-MAJOR, AND THAT ORDERING IS LOAD-BEARING. The table is walked
 * service-outer, address-inner, so every 01 00 goes out before any 3E 00 and
 * every 3E 00 before any 10 03. Address-outer would send 10 03 to the first
 * functional address and then ask the second one for Mode 01 data with every
 * module already sitting in an extended session — which is precisely the fault
 * CANDIAG_SESSION_RESET exists to undo (see STEP 3 in candiag.h). Session
 * openers last, always.
 *
 * The 3E 00 row is not a theoretical addition — see the note on
 * CANDIAG_SRC_PRES in candiag.h. On the Honda it is
 * the ONLY pass in a real capture that finds the second module.
 *
 * simpleToo marks the passes a Simple scan runs. Simple is OBD-II only and
 * must not alter any module's state, which is the entire reason there are two
 * menu rows. 3E 00 alters nothing either, but it is a UDS service and letting
 * it into Simple would blur a boundary a user is choosing deliberately.
 */
typedef struct {
    uint8_t service;      /* 0x01 Mode 01, 0x3E TesterPresent, 0x10 session */
    uint8_t sub;          /* PID 0x00 / sub 0x00 / sub 0x03                 */
    uint8_t srcBit;       /* which CANDIAG_SRC_* bit an answer sets         */
    uint8_t respSid;      /* positive response SID, for attribution         */
    bool    simpleToo;
} DiscoveryPass_t;

static const DiscoveryPass_t DISCOVERY[] = {
    { 0x01u, 0x00u, CANDIAG_SRC_OBD,  0x41u, true  },
    { 0x3Eu, 0x00u, CANDIAG_SRC_PRES, 0x7Eu, false },
    { 0x10u, 0x03u, CANDIAG_SRC_UDS,  0x50u, false },
};
#define DISCOVERY_COUNT  (sizeof(DISCOVERY) / sizeof(DISCOVERY[0]))

/*
 * Mode 0x22 identifiers, advanced only.
 *
 * ONE TABLE FOR EVERY PROFILE. Not per-bike, deliberately:
 * pruning a bike's list to what we already know it supports encodes today's
 * knowledge as tomorrow's blind spot. If Honda changes what a DID means on a
 * later model, or if an 0xF4nn turns out to mean something on a Yamaha, a
 * pruned list can never find out. A refusal is a positive statement in the log;
 * an unasked question is nothing at all.
 *
 * Ranges rather than a flat list, because the Honda set clusters tightly and
 * {first,count} pairs cost 4 bytes where the members cost 2 each. The ranges
 * are drawn slightly wide on purpose, which sweeps up a few neighbours nobody
 * has ever seen answer — E601, F643, F644, the odd F8xx. Same bet: cheaper to
 * ask and be refused than to encode an assumption.
 *
 * Also deliberately INCLUDED: 0193, F605, F606, F622 and F645, which one ECU
 * is known to carry as present-but-disabled and not respond to. That is a fact
 * about one ECU, not about the model range, and it is exactly the kind of
 * thing worth re-testing on every bus.
 *
 * F800 sits at the head of the 0xF8xx group: supportedInfoTypes enumerates
 * that whole block in one request, so the range needs no guessing. F186
 * (activeDiagnosticSession — how a lapsed session gets noticed) needs no
 * special case; it arrives inside the F180 sweep.
 *
 * 126 identifiers, about 116 bytes of .rodata.
 */
typedef struct {
    uint16_t first;
    uint16_t count;
} DidRange_t;

static const DidRange_t MODE22_RANGES[] = {
    /* Honda snapshot blocks — ~56-byte packed records, open, no security. */
    { 0x0100u,  1u }, { 0x0110u,  1u }, { 0x0120u,  5u }, { 0x0130u,  1u },
    { 0x0140u,  3u }, { 0x0160u,  1u }, { 0x0180u, 21u },

    /* Configuration. */
    { 0xE190u,  1u }, { 0xE600u,  3u }, { 0xE800u,  2u },

    /* Identification. F180-F19F is the ISO-defined block: 32 identifiers with
       no enumerator, so it is swept rather than guessed. */
    { 0xF012u,  1u }, { 0xF100u,  1u }, { 0xF180u, 32u },

    /* Live data. Read ONCE, which is a structure question — does this exist
       and how long is it — not a logging one. Actual live capture is the
       logger's day job and has nothing to do with this scan. */
    { 0xF401u, 19u }, { 0xF41Cu,  2u }, { 0xF421u,  1u }, { 0xF441u,  1u },
    { 0xF44Du,  1u }, { 0xF455u,  4u }, { 0xF45Cu,  1u },
    { 0xF601u,  2u }, { 0xF605u,  2u }, { 0xF621u,  2u }, { 0xF63Du,  1u },
    { 0xF641u,  5u }, { 0xF671u,  1u },

    { 0xF800u,  1u }, { 0xF802u,  9u }, { 0xF815u,  1u },
};
#define MODE22_RANGE_COUNT  (sizeof(MODE22_RANGES) / sizeof(MODE22_RANGES[0]))

/* ------------------------------------------------------------------ */
/* State                                                              */
/* ------------------------------------------------------------------ */

static volatile CANDiagPhase_t phase = CANDIAG_IDLE;
static bool advancedMode  = false;
static const char *refusal = "";

/* Responders, by response ID. The request ID is derived rather than stored —
   ISO 15765 pairs them by clearing bit 3 of the low nibble, so 0x7E8 answers
   0x7E0 and 0x7EB answers 0x7E3. */
static uint32_t moduleRespId[CANDIAG_MAX_MODULES];
static uint8_t  moduleCount;
static uint8_t  moduleIndex;

/* Which discovery passes each module answered — CANDIAG_SRC_* bits, ORed as
   the passes run. Reported once per module at the end of discovery rather than
   on first sighting, so one record carries the complete story. */
static uint8_t  moduleSrc[CANDIAG_MAX_MODULES];

/*
 * Physical probe position. An offset from the base request address on 11-bit
 * (0..7), the target address byte itself on 29-bit (0..255).
 *
 * uint16_t, NOT uint8_t. 29-bit walks 256 slots and the loop terminates on
 * `physAddr >= PhysSlots()` — in a uint8_t that comparison can never become
 * true, because 255 wraps to 0. A free-running probe that never finishes.
 */
static uint16_t physAddr;

/*
 * The distinct functional addresses to broadcast on, and where we are in the
 * discovery matrix.
 *
 * DEDUPLICATED AT START. On 11-bit obdFunctionalId and diagFunctionalId are
 * both 0x7DF and collapse to one entry; on Honda they are 0x18DB33F1 and
 * 0x18DBFFF1 and stay two. Without the dedupe every 11-bit scan would double
 * its discovery traffic and the decoder would see pairs of identical passes to
 * reconcile.
 *
 * discIndex counts 0 .. (passes * funcCount - 1), service-major — see the
 * ordering note on DISCOVERY[].
 */
static uint32_t funcAddr[2];
static uint8_t  funcCount;
static uint16_t discIndex;

/* Whether the address currently being probed has answered. A silent slot is
   counted as a timeout, because unlike the broadcasts it is a question put to
   exactly one possible responder. */
static bool     physAnswered;

/* Where we are inside the current phase for the current module. */
/*
 * uint16_t, not uint8_t. The Mode 22 sweep is 126 identifiers today and the
 * DID table is explicitly meant to grow — at 256 entries a uint8_t counter
 * wraps to 0 and the sweep never terminates, which would present as one
 * module being queried forever rather than as an obvious fault.
 */
static uint16_t itemIndex;

/* Bit 0 of the last Mode 01 bitmap's final byte — "the next bitmap exists".
   One variable rather than per-module storage, because modules are processed
   one at a time and completely. */
static bool     chainMore;

/*
 * Mode 09 position. Same one-module-at-a-time reasoning as chainMore.
 *
 *   m09Block  which bitmap we are working through: 0 = InfoTypes 0x01-0x20.
 *   m09Mask   that bitmap, big-endian, so InfoType (block*0x20 + n) is
 *             bit (32 - n). n == 32 is the chain flag, not a data InfoType.
 *   m09Next   next n to consider, 1..31.
 *   m09Ask    the next thing to send is the block's bitmap request itself.
 */
static uint8_t  m09Block;
static uint32_t m09Mask;
static uint8_t  m09Next;
static bool     m09Ask;

/* Set by a positive 50 03 from the module currently being worked on, cleared
   when its 10 01 goes out. The close is conditional on it, so a module that
   refused the session is never asked to leave one. */
static bool     sessionOpened;

/* Intermediate-read phase position, and a copy of the read in flight so the
   RX side can emit its cross-check without re-deriving which read it was —
   intermIndex has already moved on by the time a reply lands. */
static uint8_t  intermIndex;
static uint8_t  intermCurSvc;
static uint16_t intermCurId;
static uint16_t intermCurExp;

/* Saved-event sweep (service 0x12). evtNn is the 1-based ordinal in flight;
   evtStop is set when the ECU answers 7F 12 12 (no more nonzero events);
   evtCleanupSent marks the final 12 00 01 11 that releases the capture-inhibit
   latch. */
static uint8_t  evtNn;
static bool     evtStop;
static bool     evtCleanupSent;

/* The blind probe stage: past the enumerated modules, working through the
   addresses none of them claimed. */
static bool     probing;
static bool     probeSent;

/* Transaction tracking. Same shape as the poll's, deliberately small — we
   count consecutive frames to know when an answer is complete and hold no
   payload at all. */
typedef enum {
    TX_IDLE = 0,
    TX_WAIT_FF,     /* request sent, awaiting first or single frame */
    TX_WAIT_CF      /* flow control sent, counting frames down      */
} TxState_t;

static TxState_t txState;
static uint64_t  sentUs;

/* When the current transaction gives up. Explicit rather than derived from
   sentUs, because three different things set it: a request going out, a
   flow control being sent, and the ECU asking for more time with NRC 0x78. */
static uint64_t  deadlineUs;

/* Gap before the NEXT request. Normally CANDIAG_GAP_US, lengthened after a
   timeout on the assumption that the ECU is busy rather than deaf. */
static uint64_t  gapUs;
static uint64_t  gapSinceUs;
static uint32_t  cfRemaining;
static uint32_t  awaitRespId;   /* who we are currently talking to */

static uint16_t reqCount;
static uint16_t ansCount;
static uint16_t nrcCount;
static uint16_t toCount;

/*
 * NRC 0x78s seen. Exists for the SCREEN rather than for the log — the log
 * already has one 0x46 per occurrence.
 *
 * The progress display only repaints when CANDiag marks itself dirty, and
 * during a response-pending wait every field it draws is unchanged. On the
 * CVN read, measured at 19.8 s on three occasions, that is twenty
 * seconds of a screen that is working perfectly and looks hung. This is the
 * one number that moves, once every four seconds, and it is the difference
 * between waiting and reaching for the power.
 */
static uint16_t pendCount;

static volatile bool dirty;

static const BikeDef_t *bike;

/*
 * Flow control, padded at build time per profile.
 *
 * Not a const array: the pad byte is per-bike. Yamaha and the
 * generics pad 0x55, the Honda tool pads 0xAA. Meaningless on the wire, but
 * matching whatever the manufacturer sends keeps our frames byte-identical to
 * theirs, which is worth something when a capture is read side by side with
 * one from the real tool.
 */
static uint8_t flowCtrl[8] = { 0x30, 0x00, 0x00, 0x55, 0x55, 0x55, 0x55, 0x55 };

/* Fill bytes [from..7] of a request frame with the profile pad byte. */
static void PadFrame(uint8_t *f, uint8_t from) {
    const uint8_t p = (bike != NULL) ? bike->padByte : 0x55u;
    for (uint8_t i = from; i < 8u; i++) {
        f[i] = p;
    }
}

static CANPollTxEcho_t echoCopy;

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

/*
 * Response ID back to the request ID that provoked it. The rule is completely
 * different for the two widths and getting it wrong is silent.
 *
 * 11-bit: ISO 15765-4 pairs them by bit 3 of the low nibble, so 0x7E8 answers
 * 0x7E0 and 0x7EB answers 0x7E3.
 *
 * 29-bit NORMAL FIXED: the ID is 0x18DA<target><source>, and a response simply
 * has the two address bytes swapped. 0x18DAF110 — target 0xF1 the tester,
 * source 0x10 the ECM — came from 0x18DA10F1. Masking a bit would produce a
 * plausible-looking ID addressed to nobody, which is exactly the failure that
 * leaves a scan silently talking to itself.
 */
static inline uint32_t RequestIdFor(uint32_t responseId) {

    if (bike == NULL || !bike->diagExtended) {
        return responseId & ~0x08u;
    }

    return (responseId & 0xFFFF0000u)
         | ((responseId & 0x000000FFu) << 8)
         | ((responseId & 0x0000FF00u) >> 8);
}

/*
 * The inverse. Request ID to the response ID it should provoke.
 *
 * NOT a convenience wrapper — the probe needs this direction, and computing
 * it inline as `request | 0x08` hardcodes the 11-bit rule. On 29-bit that
 * produces an ID no module will ever send, so every already-known module
 * fails the skip test and gets probed a second time, and the probe's own
 * attribution test can never match. Both failures are quiet.
 *
 * On 29-bit the swap is its own inverse, so this is the same operation as
 * RequestIdFor(); it is written out separately because the 11-bit halves are
 * genuinely different and a reader should not have to work out which direction
 * a bare call is going.
 */
static inline uint32_t ResponseIdFor(uint32_t requestId) {

    if (bike == NULL || !bike->diagExtended) {
        return requestId | 0x08u;
    }

    return (requestId & 0xFFFF0000u)
         | ((requestId & 0x000000FFu) << 8)
         | ((requestId & 0x0000FF00u) >> 8);
}

/*
 * Intermediate-read cross-check. Additive only — the reply frames are already
 * in the log by the normal path; this records what the sequencer made of the
 * one in flight. result: 0 single-frame OK, 1 multi-frame OK, 2 refused.
 * actual carries the payload length, or the NRC byte when refused.
 */
static void EmitReadResult(uint8_t result, uint16_t actual) {
    uint8_t p[5];
    p[0] = intermCurSvc;
    p[1] = (uint8_t)intermCurId;        /* local ID, or DID low byte */
    p[2] = result;
    p[3] = (uint8_t)actual;
    p[4] = (uint8_t)intermCurExp;
    CANPoll_EmitEvent(CANDIAG_EV_READ_RESULT, p, 5);
}

static void Emit(uint8_t event, const uint8_t *payload, uint8_t len) {
    CANPoll_EmitEvent(event, payload, len);
}

static void MarkDirty(void) { dirty = true; }

/*
 * Base of the physical request range, 0x7E0 on an 11-bit OBD bus.
 *
 * Derived from the profile rather than hardcoded, because the whole point of
 * the bike table is that another bus can use another range. Masking off the low
 * three bits of the profile's own request ID finds the bottom of whichever
 * eight-slot block it sits in.
 */
static inline uint32_t PhysBase(void) {
    return bike->diagRequestId & ~0x07u;
}

/*
 * Linear index into MODE22_RANGES. Returns false once past the end, which is
 * how the sweep knows it is finished without anyone maintaining a total.
 *
 * Walks the range list on every call — at most 29 compares, 126 times per
 * module. On a 168 MHz M4 the whole sweep's worth of lookup is under 50 us,
 * against a scan that takes tens of seconds. Not worth a cached total.
 */
static bool Mode22DidAt(uint16_t index, uint16_t *did) {

    for (uint8_t r = 0; r < MODE22_RANGE_COUNT; r++) {

        if (index < MODE22_RANGES[r].count) {
            *did = (uint16_t)(MODE22_RANGES[r].first + index);
            return true;
        }

        index = (uint16_t)(index - MODE22_RANGES[r].count);
    }

    return false;
}

/*
 * How many discovery passes this scan runs.
 *
 * Simple runs a LEADING RUN of the table, not a filtered subset, and the
 * difference matters: DiscPass() indexes DISCOVERY[] directly by
 * discIndex / funcCount, so a Simple-eligible row sitting after a skipped one
 * would be unreachable while still being counted. Stopping at the first row
 * that is not simpleToo keeps the count and the indexing describing the same
 * thing. Anything added to the table for Simple goes at the top.
 */
static uint8_t DiscoveryPasses(void) {

    if (advancedMode) {
        return (uint8_t)DISCOVERY_COUNT;
    }

    uint8_t n = 0;
    while (n < DISCOVERY_COUNT && DISCOVERY[n].simpleToo) {
        n++;
    }
    return n;
}

/* Service-major: all addresses for pass 0, then all for pass 1, and so on. */
static inline const DiscoveryPass_t *DiscPass(void) {
    return &DISCOVERY[discIndex / funcCount];
}

static inline uint32_t DiscAddr(void) {
    return funcAddr[discIndex % funcCount];
}

/* How many addresses the probe walks — see the note in candiag.h. */
static inline uint16_t PhysSlots(void) {
    return bike->diagExtended ? CANDIAG_PHYS_SLOTS_29 : CANDIAG_PHYS_SLOTS_11;
}

/*
 * The request ID for probe slot n.
 *
 * 11-bit: the slot IS the offset into the block, 0x7E0 + n.
 *
 * 29-bit: the slot is the TARGET ADDRESS BYTE, placed in 0x18DA<TA>F1 with our
 * own source address kept. Built from the profile's own request ID rather than
 * a literal 0x18DA00F1, so a profile using some other prefix or tester address
 * still probes its own space.
 */
static inline uint32_t PhysSlotId(uint16_t slot) {

    if (!bike->diagExtended) {
        return PhysBase() + slot;
    }

    return (bike->diagRequestId & 0xFFFF00FFu) | ((uint32_t)(slot & 0xFFu) << 8);
}

/*
 * Record a responder, or add a source bit to one already known.
 *
 * Deliberately does NOT emit here. A module can answer two or three passes, and
 * emitting on first sighting would either report an incomplete source mask or
 * produce several records per module that a reader has to reconcile. The whole
 * set goes out together once discovery is finished — see EmitModuleList().
 *
 * Overflow ignores the module rather than growing the table. A bus with more
 * than CANDIAG_MAX_MODULES distinct responders is either four fully populated
 * address blocks or something genuinely strange. See the sizing note in
 * candiag.h — capacity was chosen over reacting to an overflow.
 */
static void AddModule(uint32_t id, uint8_t src) {

    for (uint8_t i = 0; i < moduleCount; i++) {
        if (moduleRespId[i] == id) {
            moduleSrc[i] |= src;
            return;
        }
    }

    if (moduleCount < CANDIAG_MAX_MODULES) {
        moduleRespId[moduleCount] = id;
        moduleSrc[moduleCount]    = src;
        moduleCount++;
        MarkDirty();
    }
}

/*
 * One 0x41 per module, after every pass has had its say.
 *
 * Emitting here rather than on sighting has a second benefit worth noting: these
 * records never land immediately before the frame that provoked them, so 0x41
 * is free of the timestamp-versus-record-order inversion the desktop decoder
 * otherwise has to allow for.
 */
static void EmitModuleList(void) {

    for (uint8_t i = 0; i < moduleCount; i++) {
        uint8_t p[5];
        p[0] = (uint8_t)(moduleRespId[i] >> 24);
        p[1] = (uint8_t)(moduleRespId[i] >> 16);
        p[2] = (uint8_t)(moduleRespId[i] >> 8);
        p[3] = (uint8_t)(moduleRespId[i]);
        p[4] = moduleSrc[i];
        Emit(CANDIAG_EV_MODULE_FOUND, p, 5);
    }
}


/*
 * Send one request and log it.
 *
 * Goes through CANPoll_SendTo() — the single transmit path — so the service
 * whitelist applies here exactly as it does to the poll. A table of identifiers
 * cannot smuggle a dangerous service out; it would be refused, counted and
 * logged without reaching the bus.
 *
 * Logged immediately, unlike a flow control: a request is the start of a
 * transaction rather than a response to anything, so there is no ordering to
 * respect.
 */
static bool SendRequest(uint32_t targetId, const uint8_t *frame) {

    const CANPollTxEcho_t *e = CANPoll_SendTo(targetId, bike->diagExtended, frame);

    if (e == NULL) {
        /*
         * Refused by the whitelist, or no free mailbox.
         *
         * Restart the gap. Without this txState stays TX_IDLE and gapSinceUs is
         * untouched, so the tick's "gap has elapsed" test is still true and
         * IssueNext() runs again on the very next tick — burning through the
         * entire remaining sequence at 4 kHz, one skipped item per tick, with
         * nothing reaching the bus.
         *
         * A mailbox frees in microseconds, so one gap is plenty; and if it is a
         * whitelist refusal, pacing it slowly is what makes the resulting flood
         * of 0x7FE 0x23 records survivable.
         */
        gapSinceUs = CANLog_TimestampUs();
        return false;
    }

    CANLog_EmitRecord(e->id, e->ext, e->dlc, e->data);

    reqCount++;
    sentUs     = CANLog_TimestampUs();
    deadlineUs = sentUs + CANDIAG_RESPONSE_US;
    gapUs      = CANDIAG_GAP_US;   /* back to normal pacing after a success */
    txState    = TX_WAIT_FF;
    MarkDirty();
    return true;
}

/* Single-frame OBD request: 02 <service> <pid>, profile padded. */
static bool SendObd(uint32_t targetId, uint8_t service, uint8_t pid) {
    uint8_t f[8] = { 0x02u, service, pid };
    PadFrame(f, 3u);
    return SendRequest(targetId, f);
}

/*
 * Single-frame session control: 02 10 <sub>, profile padded.
 *
 * Only 0x01 (default) and 0x03 (extended) will get past the whitelist in
 * CANPoll_SendTo(); 0x02 (programming) is refused there rather than merely
 * avoided here, which is the distinction that matters.
 */
static bool SendSession(uint32_t targetId, uint8_t sub) {
    uint8_t f[8] = { 0x02u, 0x10u, sub };
    PadFrame(f, 3u);
    return SendRequest(targetId, f);
}

/*
 * One discovery broadcast: 02 <service> <sub>, profile padded.
 *
 * All three discovery services happen to share that shape — 02 01 00,
 * 02 3E 00 and 02 10 03 — so one sender covers the whole matrix. It still goes
 * through SendRequest() and therefore the whitelist, so the table cannot
 * introduce a service CANPoll_SendTo() would not already allow.
 */
static bool SendDiscovery(uint32_t targetId, const DiscoveryPass_t *p) {
    uint8_t f[8] = { 0x02u, p->service, p->sub };
    PadFrame(f, 3u);
    return SendRequest(targetId, f);
}

/* Single-frame UDS read: 03 22 <hi> <lo> and profile padding. */
static bool SendDid(uint32_t targetId, uint16_t did) {
    uint8_t f[8] = { 0x03u, 0x22u, (uint8_t)(did >> 8), (uint8_t)did };
    PadFrame(f, 4u);
    return SendRequest(targetId, f);
}

/*
 * Saved-event read: 04 12 <nn> 01 11 and profile padding. The 01 11 tail is
 * fixed — the ECU handler requires it, and the whitelist pins 0x12 to exactly
 * this shape. nn == 0 is the deterministic capture-inhibit release.
 */
static bool SendEvent(uint32_t targetId, uint8_t nn) {
    uint8_t f[8] = { 0x04u, 0x12u, nn, 0x01u, 0x11u };
    PadFrame(f, 5u);
    return SendRequest(targetId, f);
}

static void FinishTransaction(uint64_t nowUs) {
    txState    = TX_IDLE;
    gapSinceUs = nowUs;
    awaitRespId = 0;
}

/* ------------------------------------------------------------------ */
/* Start / stop                                                        */
/* ------------------------------------------------------------------ */

bool CANDiag_Start(bool advanced) {

    if (phase != CANDIAG_IDLE && phase != CANDIAG_DONE && phase != CANDIAG_REFUSED) {
        refusal = "Already running";
        return false;
    }

    /*
     * Three ways to be unable to scan, all of which the user needs told rather
     * than left watching a screen that does nothing.
     */
    if (!CANLog_IsActiveMode()) {
        refusal = "Silent mode";
        phase   = CANDIAG_REFUSED;
        MarkDirty();
        return false;
    }

    bike = BikeConfig_GetEffective();

    if (bike == NULL) {
        refusal = "No bike/unknown";
        phase   = CANDIAG_REFUSED;
        MarkDirty();
        return false;
    }

    if (!bike->diagSupported) {
        /* K-line only; 11-bit and 29-bit are both handled. Refusing with a reason
           beats a scan that silently finds nothing. */
        refusal = "Profile n/a";
        phase   = CANDIAG_REFUSED;
        MarkDirty();
        return false;
    }

    advancedMode  = advanced;
    refusal       = "";
    moduleCount   = 0;
    moduleIndex   = 0;
    physAddr      = 0;
    physAnswered  = false;
    itemIndex     = 0;
    chainMore     = false;
    sessionOpened = false;
    intermIndex   = 0;
    evtNn         = 0;
    evtStop       = false;
    evtCleanupSent = false;
    probing       = false;
    probeSent     = false;
    cfRemaining   = 0;
    awaitRespId   = 0;
    reqCount      = 0;
    ansCount      = 0;
    nrcCount      = 0;
    toCount       = 0;
    pendCount     = 0;
    txState       = TX_IDLE;

    uint64_t now = CANLog_TimestampUs();
    sentUs     = now;
    gapSinceUs = now;
    deadlineUs = now + CANDIAG_RESPONSE_US;

    /* Must be set, or a leftover 0 from a previous run makes the gap test
       "(now - gapSinceUs) >= 0" — always true, so no pacing at all. */
    gapUs      = CANDIAG_GAP_US;

    /* The flow control is a module-scope buffer, so its padding has to be
       set once the profile is resolved rather than at compile time. */
    PadFrame(flowCtrl, 3u);

    uint8_t p[1] = { advanced ? 1u : 0u };
    Emit(CANDIAG_EV_SCAN_START, p, 1);

    /*
     * DISCOVERY IS A MATRIX: EVERY SERVICE, TO EVERY FUNCTIONAL ADDRESS.
     *
     * A single pass, Mode 01 PID 00 to the functional address, finds modules
     * which implement OBD-II and nothing else — on the Yamaha it reports "one
     * module" when there are three. 0x7EB and 0x7EE listen on 0x7DF throughout
     * and produce not one frame across 67,328 records of OBD-only scanning,
     * because they are only ever asked a question they do not answer.
     *
     * Three services (DISCOVERY[]) across the distinct functional addresses,
     * which is 1 pass for Simple, 3 for an 11-bit Advanced scan and 6 on
     * Honda. The blind probe is a fourth stage and runs last.
     *
     * WHY BOTH ADDRESSES GET BOTH SERVICES. Sending Mode 01 to one address and
     * 10 03 to the other moves two variables at once. If a bus answers them differently, nothing in the capture says
     * whether the address or the service caused it. Honda is exactly that case:
     * 0x18DB33F1 and 0x18DBFFF1 are different addresses AND carry different
     * services in its own tool's traffic. Asking every service at every address
     * makes the comparison single-variable in both directions.
     *
     * Safe to send functionally because every answer here is a single frame:
     * several modules replying at once cannot tangle, since none of them owes
     * us flow control. Anything multi-frame is physically addressed, one module
     * at a time, which is why VIN is not done this way.
     */
    funcCount = 0;
    funcAddr[funcCount++] = bike->obdFunctionalId;

    if (bike->diagFunctionalId != bike->obdFunctionalId) {
        funcAddr[funcCount++] = bike->diagFunctionalId;
    }

    discIndex = 0;
    phase     = CANDIAG_DISCOVER;

    if (!SendDiscovery(DiscAddr(), DiscPass())) {
        refusal = "TX refused";
        phase   = CANDIAG_REFUSED;
        MarkDirty();
        return false;
    }

    MarkDirty();
    return true;
}

void CANDiag_Abort(void) {

    if (phase == CANDIAG_IDLE) {
        return;
    }

    /* Nothing to unwind on the bus. An abandoned request simply goes
       unanswered, and an abandoned transfer times out at the ECU's own N_Cr,
       which costs it nothing. */
    Emit(CANDIAG_EV_SCAN_ABORT, NULL, 0);
    phase   = CANDIAG_IDLE;
    txState = TX_IDLE;
    MarkDirty();
}

/* ------------------------------------------------------------------ */
/* Sequencing                                                          */
/* ------------------------------------------------------------------ */

static void AdvanceModuleOrFinish(void);

/* Issue the next request for wherever we are, or move on if the phase is
   finished. Called only with txState == TX_IDLE and the gap elapsed. */
static void IssueNext(void) {

    /*
     * Who we are talking to.
     *
     * During the probe that is the address being probed, directly — a probe
     * find is deliberately NOT appended to the module list. The list is what
     * the bus volunteered when asked; a slot that only answers when addressed
     * personally is a different kind of thing, it is reported on its own 0x41
     * with CANDIAG_SRC_PHYS, and keeping it out of the table means the sweep
     * needs no special case and the table cannot overflow mid-scan.
     */
    uint32_t target = probing ? PhysSlotId(physAddr)
                              : RequestIdFor(moduleRespId[moduleIndex]);

    switch (phase) {

    case CANDIAG_MODE01:
        /*
         * Chained bitmaps, itemIndex 0 = PID 0x00, 1 = 0x20, and so on.
         *
         * Every module is asked PID 0x00 physically even though discovery
         * already got one functionally, because chainMore is a single variable
         * and a functional answer cannot be attributed to a particular module —
         * see AdvanceModuleOrFinish(). One extra frame per module buys a chain
         * driven by that module's own bitmap.
         *
         * Continues only while the previous answer set bit 0 of its last byte,
         * which is the standard's "the next block exists".
         */
        if (itemIndex >= MODE01_MAX_BITMAPS || !chainMore) {
            phase     = CANDIAG_MODE09;
            itemIndex = 0;

            /* Mode 09 starts by asking for its own first bitmap. Initialised
               here because MODE01 always precedes MODE09, so this is the single
               place it can be done. */
            m09Block  = 0;
            m09Mask   = 0;
            m09Next   = 1u;
            m09Ask    = true;

            MarkDirty();
            return;
        }
        chainMore = false;   /* the answer will set it again if there is more */
        SendObd(target, 0x01u, (uint8_t)(itemIndex * 0x20u));
        itemIndex++;
        return;

    case CANDIAG_MODE09:
        /*
         * Ask for a block's bitmap, then ask for everything that bitmap
         * advertises, then chain if it says there is another block.
         *
         * The loop exists so that moving to the next block issues its bitmap
         * request in the SAME call rather than falling out and waiting a tick.
         * Harmless either way at 4 kHz, but it keeps the phase's exit in one
         * place instead of two.
         */
        for (;;) {

            if (m09Ask) {
                /*
                 * The answer fills m09Mask. Anything else leaves it at zero —
                 * a refusal, a timeout, or the send itself failing — and an
                 * empty mask walks no bits and chains nowhere, so the phase
                 * ends having asked one question and got nothing.
                 *
                 * That is the right outcome for a module with no Mode 09, which
                 * is what 0x7EB and 0x7EE are expected to be. It also means a
                 * failed SEND costs the module its whole Mode 09 rather than
                 * one item, which is worse than the equivalent in Mode 01 or
                 * Mode 22. Accepted rather than retried: service 0x09 cannot be
                 * refused by the whitelist, so the only way to get here is a
                 * mailbox shortage, and a scan that ends beats one that retries
                 * into a dead peripheral forever. It is loud in the log either
                 * way — see CANPOLL_EV_TX_FAIL.
                 */
                m09Ask  = false;
                m09Mask = 0;
                m09Next = 1u;
                SendObd(target, 0x09u, (uint8_t)(m09Block * 0x20u));
                return;
            }

            while (m09Next <= 31u) {
                uint8_t n = m09Next++;
                if ((m09Mask & (1uL << (32u - n))) != 0u) {
                    SendObd(target, 0x09u, (uint8_t)(m09Block * 0x20u + n));
                    return;
                }
            }

            /*
             * Bit 0 of the last byte — n == 32 — says the next block exists.
             * That bit and "InfoType 0x20 is supported" are the same statement,
             * because InfoType 0x20 IS the next block's bitmap. Identical
             * arrangement to Mode 01, and the reason n stops at 31 above.
             */
            if ((m09Mask & 1u) != 0u &&
                (uint8_t)(m09Block + 1u) < MODE09_MAX_BLOCKS) {
                m09Block++;
                m09Ask = true;
                continue;
            }

            break;
        }

        /*
         * Intermediate reads next, but only for the ECM and only on a profile
         * that has them. They go out in the DEFAULT session, before any
         * SESSION_OPEN — which is deliberate: these reads work in the default
         * session, and keeping them ahead of the per-module 10 03 stays clear
         * of the extended-session-kills-OBD-II hazard entirely.
         */
        if (bike->intermediateReads != NULL
         && bike->intermediateCount > 0u
         && moduleRespId[moduleIndex] == bike->diagResponseId) {
            phase       = CANDIAG_INTERMEDIATE;
            intermIndex = 0;
            MarkDirty();
            return;
        }

        if (advancedMode) {
            phase = CANDIAG_SESSION_OPEN;
        } else {
            AdvanceModuleOrFinish();
        }
        MarkDirty();
        return;

    case CANDIAG_INTERMEDIATE:
        if (intermIndex < bike->intermediateCount) {
            const IntermediateRead_t *r = &bike->intermediateReads[intermIndex];
            intermIndex++;

            /* Remembered for the RX cross-check — see CANDIAG_EV_READ_RESULT. */
            intermCurSvc = r->service;
            intermCurId  = r->id;
            intermCurExp = r->expectLen;

            if (r->service == 0x22u) {
                SendDid(target, r->id);
            } else {
                SendObd(target, r->service, (uint8_t)r->id);
            }
            return;
        }

        /* Done. Same split Mode 09 would have taken. */
        if (advancedMode) {
            phase = CANDIAG_SESSION_OPEN;
        } else {
            AdvanceModuleOrFinish();
        }
        MarkDirty();
        return;

    case CANDIAG_SESSION_OPEN:
        /*
         * Extended session, physically addressed, immediately before this
         * module's sweep and closed again straight after.
         *
         * UNCONDITIONAL in advanced, rather than reactive — fired only when a
         * read comes back NRC 0x7E or 0x7F. On this bike that never happens
         * in any capture: the ECU answers 0x12 and 0x22 instead, so a
         * reactive escalation would be dead code that never runs.
         *
         * This is also NOT the functional 10 03 from discovery. That one is
         * enumeration, and CANDIAG_SESSION_RESET cancels it before any
         * per-module work starts, because this ECU refuses OBD-II while a
         * session is open. This is the session the sweep actually runs in, and
         * it is opened here — after Mode 01 and Mode 09 have had their turn in
         * the default session where they work.
         *
         * Sub-function 0x02, programming, is refused by the whitelist rather
         * than merely avoided here.
         */
        phase     = CANDIAG_MODE22;
        itemIndex = 0;
        SendSession(target, 0x03u);
        return;

    case CANDIAG_SESSION_CLOSE:
        /*
         * Back to defaultSession before touching the next module.
         *
         * Only if this module actually opened one. sessionOpened is set by a
         * positive 50 03 and nothing else, so a module that refused the session
         * is not then asked to leave one.
         *
         * The flag is cleared BEFORE the send, which is what makes the advance
         * work: this case runs twice. First time it issues the close and
         * returns, and because IssueNext() is only reached with txState idle
         * and the gap elapsed, the second time cannot happen until the close
         * has completed. Advancing immediately after the send instead would
         * leave the response in flight while moduleIndex moved on — the reply
         * would then be filtered out as coming from the wrong module and cost a
         * 200 ms timeout per module for nothing.
         */
        if (sessionOpened) {
            sessionOpened = false;
            SendSession(target, 0x01u);
            return;
        }
        AdvanceModuleOrFinish();
        MarkDirty();
        return;

    case CANDIAG_MODE22:
        {
            uint16_t did;

            if (Mode22DidAt(itemIndex, &did)) {
                SendDid(target, did);
                itemIndex++;
                return;
            }
        }

        /*
         * After the DID sweep, the saved-event sweep — still in the extended
         * session SESSION_OPEN holds, ECM only, profile permitting. Same ECM
         * gate as the intermediate reads.
         */
        if (bike->eventSlots > 0u
         && moduleRespId[moduleIndex] == bike->diagResponseId) {
            phase          = CANDIAG_EVENTREAD;
            evtNn          = 1u;
            evtStop        = false;
            evtCleanupSent = false;
            MarkDirty();
            return;
        }

        phase = CANDIAG_SESSION_CLOSE;
        MarkDirty();
        return;

    case CANDIAG_EVENTREAD:
        /*
         * Sweep nn = 1..eventSlots, stopping early if the ECU says there are no
         * more nonzero events (evtStop, set by 7F 12 12 in the RX path). Then
         * one 12 00 01 11 to release the capture-inhibit latch a successful
         * read leaves set. SESSION_CLOSE
         * clears it a second time via the session transition; both on purpose.
         */
        if (!evtStop && evtNn <= bike->eventSlots) {
            intermCurSvc = 0x12u;
            intermCurId  = evtNn;
            intermCurExp = 109u;    /* 111 app bytes minus the 52 nn echo */
            SendEvent(target, evtNn);
            evtNn++;
            return;
        }

        if (!evtCleanupSent) {
            evtCleanupSent = true;
            intermCurSvc   = 0x12u;
            intermCurId    = 0u;
            intermCurExp   = 0u;
            SendEvent(target, 0u);   /* deterministic latch release */
            return;
        }

        phase = CANDIAG_SESSION_CLOSE;
        MarkDirty();
        return;

    default:
        return;
    }
}

/* Emit the totals and stop. Split out because two places finish a scan: the
   end of the module list on a Simple run, and the end of the probe on an
   Advanced one. */
static void FinishScan(void) {

    uint8_t p[5];

    p[0] = (uint8_t)(reqCount >> 8);
    p[1] = (uint8_t)(reqCount);
    p[2] = (uint8_t)(ansCount >> 8);
    p[3] = (uint8_t)(ansCount);
    Emit(CANDIAG_EV_SCAN_DONE, p, 4);

    /*
     * The sequencer's own account of the run, so the desktop can check it
     * against the frames rather than only reading the frames.
     *
     * A mis-tracked transaction still logs every frame perfectly — the failure
     * is entirely in what candiag believed, and is invisible without this. It
     * lets a sequencing bug be found by the data rather than only by
     * inspection.
     *
     * Note the identity ans + nrc + to == req does NOT hold, and that is not a
     * miscount: a functional broadcast is one request that three modules answer.
     * The excess equals the extra responders.
     */
    p[0] = (uint8_t)(ansCount >> 8);
    p[1] = (uint8_t)(ansCount);
    p[2] = (uint8_t)(nrcCount >> 8);
    p[3] = (uint8_t)(nrcCount);
    p[4] = (toCount > 255u) ? 255u : (uint8_t)toCount;
    Emit(CANDIAG_EV_SCAN_COUNTS, p, 5);

    phase = CANDIAG_DONE;
    MarkDirty();
}

/* Is this response ID already on the enumerated list? Used by the probe to skip
   slots a broadcast already accounted for. */
static bool AlreadyKnown(uint32_t respId) {
    for (uint8_t i = 0; i < moduleCount; i++) {
        if (moduleRespId[i] == respId) {
            return true;
        }
    }
    return false;
}

static void AdvanceModuleOrFinish(void) {

    /*
     * During the probe there is no module list to advance through — each
     * address is found, swept and closed on the spot. Hand back to the probe
     * and let it move to the next slot.
     */
    if (probing) {
        physAddr++;
        phase = CANDIAG_PROBE;
        MarkDirty();
        return;
    }

    moduleIndex++;

    if (moduleIndex >= moduleCount) {

        /*
         * BLIND PROBE AFTER THE KNOWN MODULES, EITHER WIDTH.
         *
         * Deliberately NOT gated on the width. PhysSlots(), PhysSlotId() and
         * ResponseIdFor() are all width-aware, and PhysSlots() decides 8 vs
         * 256. An 11-bit-only gate here would silently disable the probe on
         * 29-bit: on the Honda the known modules would be read and
         * FinishScan() run immediately, the probe never issuing a frame.
         *
         * The silent-bus entry in FinishDiscovery() takes the same view, so
         * both probe entries run the probe in advanced on any width.
         */
        if (advancedMode) {
            /*
             * Everything the bus volunteered has been read. NOW go looking for
             * what it did not volunteer.
             *
             * Last, deliberately. Blind-addressing a module that has stayed
             * silent through two broadcasts is the least predictable thing this
             * scan does, so it happens once every known module has already
             * given up everything it is going to.
             */
            probing   = true;
            probeSent = false;
            physAddr  = 0;

            /* Keep the M x/y readout on the last real module rather than
               running one past the end while the probe works. */
            moduleIndex = (moduleCount > 0u) ? (uint8_t)(moduleCount - 1u) : 0u;

            phase = CANDIAG_PROBE;
            MarkDirty();
            return;
        }

        FinishScan();
        return;
    }

    /*
     * Fresh module: back to the very start, including PID 0x00.
     *
     * Discovery has already collected PID 0x00 from every module, but starting
     * at itemIndex 1 on that basis would be wrong in two ways.
     *
     * chainMore is a single variable, and during discovery EVERY responder sets
     * it — so it ends up holding whatever the last module to answer said, and
     * module 0 would then chain or stop based on module 2's bitmap. Forcing it
     * true instead would only paper over that by always asking for PID 0x20
     * whether or not it exists.
     *
     * Re-asking PID 0x00 physically costs one frame per module and avoids both:
     * each module's chain is driven by its own answer, and the bitmap is
     * attributed to a physical address in the log rather than inferred from a
     * functional free-for-all.
     */
    phase         = CANDIAG_MODE01;
    itemIndex     = 0;
    chainMore     = true;   /* lets itemIndex 0 through; the answer sets it next */
    sessionOpened = false;
    MarkDirty();
}

/*
 * Open the next discovery collection window.
 *
 * sentUs is set UNCONDITIONALLY, not left to SendRequest().
 *
 * SendRequest() only stamps it on success, so a whitelist refusal or a full
 * mailbox would leave the previous window's timestamp in place — the elapsed
 * test would still be true on the very next tick, and the pass would walk
 * itself at tick rate with nothing reaching the bus. The physical probe is
 * eight addresses, so that failure is quiet rather than loud: it looks like a
 * probe that found nothing.
 */
static void BeginDiscoveryWindow(uint64_t nowUs) {
    sentUs       = nowUs;
    txState      = TX_IDLE;
    physAnswered = false;
    MarkDirty();
}

/*
 * Every pass has had its say. Publish the module list and start on them.
 */
static void FinishDiscovery(uint64_t nowUs) {

    EmitModuleList();

    if (moduleCount == 0u) {
        /*
         * Nobody answered either broadcast.
         *
         * ADVANCED STILL PROBES. Refusing here would skip the one pass built
         * for exactly this situation — a module that ignores the functional
         * address is invisible to both broadcasts by definition, so "no
         * broadcast answers" is the case where blind addressing has the most
         * to offer, not the least.
         *
         * Simple has no probe, so for Simple this really is the end.
         */
        if (advancedMode) {
            probing     = true;
            probeSent   = false;
            physAddr    = 0;
            moduleIndex = 0;
            phase       = CANDIAG_PROBE;
            txState     = TX_IDLE;
            gapSinceUs  = nowUs;
            MarkDirty();
            return;
        }

        refusal = "No modules";
        phase   = CANDIAG_REFUSED;
        MarkDirty();
        return;
    }

    moduleIndex = 0;
    phase       = CANDIAG_MODE01;
    itemIndex   = 0;    /* start at PID 0x00 per module — see AdvanceModuleOrFinish */
    chainMore   = true; /* must match: false here skips the whole chain */
    txState     = TX_IDLE;
    gapSinceUs  = nowUs;
    MarkDirty();
}

void CANDiag_Tick(void) {

    if (phase == CANDIAG_IDLE || phase == CANDIAG_DONE || phase == CANDIAG_REFUSED) {
        return;
    }

    uint64_t now = CANLog_TimestampUs();

    /*
     * ---- discovery ----
     *
     * Each pass is a COLLECTION WINDOW rather than a transaction: send once,
     * then listen for a fixed period and take everything that answers. We are
     * asking everybody at once and have no idea how many are out there, so
     * stopping at the first reply would find the fastest module rather than all
     * of them — and the measured straggler on this bike, 0x7EE, is 7-8 ms
     * behind the other two.
     *
     * The transaction state machine is deliberately not used here. It pairs one
     * request with one response from one known address, and none of that holds
     * during discovery.
     */

    if (phase == CANDIAG_DISCOVER) {

        if ((now - sentUs) < CANDIAG_DISCOVER_US) {
            return;
        }

        discIndex++;

        if (discIndex < (uint16_t)DiscoveryPasses() * funcCount) {
            SendDiscovery(DiscAddr(), DiscPass());
            BeginDiscoveryWindow(now);
            return;
        }

        /*
         * Matrix exhausted.
         *
         * Simple goes straight on: it never sent a session-opener, so there is
         * nothing to undo and 10 01 would be a state change on a scan whose
         * whole contract is that it makes none.
         */
        if (!advancedMode) {
            FinishDiscovery(now);
            return;
        }

        discIndex = 0;
        phase     = CANDIAG_SESSION_RESET;
        SendSession(funcAddr[0], 0x01u);
        BeginDiscoveryWindow(now);
        return;
    }

    if (phase == CANDIAG_PROBE) {
        /*
         * THE LAST STAGE. Addresses that answered neither broadcast.
         *
         * Self-contained per address: open, sweep, close, next. Nothing is
         * appended to the module list and there is no second pass over it —
         * a find is dealt with where it is found.
         *
         * UDS ONLY. No Mode 01, no Mode 09. A module that has ignored two
         * broadcasts is not a good bet for OBD-II, and this stage is already
         * the most speculative thing the scan does.
         *
         * The addresses the broadcasts already accounted for are skipped. On
         * this bike that leaves five of the eight slots, so the probe costs
         * about half a second when it finds nothing.
         */
        if (probeSent) {

            if ((now - sentUs) < CANDIAG_PHYS_US) {
                return;
            }

            probeSent = false;

            if (physAnswered) {
                /* Answered, and the probe's own 10 03 is the session — so go
                   straight to the sweep rather than opening a second one. */
                phase      = CANDIAG_MODE22;
                itemIndex  = 0;
                txState    = TX_IDLE;
                gapSinceUs = now;
                MarkDirty();
                return;
            }

            /* Nobody home. Counted as a timeout because, unlike a broadcast,
               this was a question put to exactly one possible responder —
               silence from a named address is an answer. */
            toCount++;
            Emit(CANDIAG_EV_NO_ANSWER, NULL, 0);
            physAddr++;
        }

        /*
         * Skip what a broadcast already accounted for, and skip ourselves.
         *
         * The already-known test goes through ResponseIdFor() rather than an
         * inline `| 0x08`. That literal is the 11-bit pairing rule, and on
         * 29-bit it yields an ID no module will ever transmit — so every
         * enumerated module would fail the test and be probed a second time,
         * at an address it had already answered on.
         *
         * 0xF1 is excluded only on 29-bit, where the slot IS the target
         * address byte and 0xF1 is the tester — us. On 11-bit a slot is an
         * offset within a block and the comparison is meaningless, which is
         * why it is guarded on the width rather than applied to both.
         */
        while (physAddr < PhysSlots()
               && ( AlreadyKnown(ResponseIdFor(PhysSlotId(physAddr)))
                 || (bike->diagExtended && physAddr == CANDIAG_TESTER_SA) )) {
            physAddr++;
        }

        if (physAddr >= PhysSlots()) {
            FinishScan();
            return;
        }

        physAnswered  = false;
        sessionOpened = false;
        probeSent     = true;
        SendSession(PhysSlotId(physAddr), 0x03u);
        sentUs        = now;
        txState       = TX_IDLE;
        MarkDirty();
        return;
    }

    if (phase == CANDIAG_SESSION_RESET) {
        /*
         * PUT EVERYTHING BACK TO defaultSession BEFORE THE PER-MODULE WORK.
         *
         * A controlled pair of captures shows why. Same ECU, same request:
         *
         *   Simple    7E0 02 01 00  ->  7E8 06 41 00 BE 3E B0 01
         *   Advanced  7E0 02 01 00  ->  7E8 03 7F 01 11   ServiceNotSupported
         *
         * The only difference is that Advanced had sent 10 03 first. THIS ECU
         * REFUSES OBD-II WHILE IN AN EXTENDED SESSION. Without this reset,
         * Advanced loses its entire Mode 01 chain and all of Mode 09 on every
         * module — including the ECU names, which are the point of the
         * exercise.
         *
         * Running Mode 09 before the per-module 10 03 is not enough on its
         * own: DISCOVERY ITSELF opens a session. The UDS broadcast is a
         * session-opener, and discovery takes well under S3's 5 s, so it is
         * still live when the per-module loop starts. Waiting S3 out is neither
         * fast nor deterministic; asking is both.
         *
         * Functional, so it reaches every module including any we enumerated
         * and will not query. That is the correct blast radius: it is exactly
         * undoing our own broadcast.
         *
         * SENT TO EVERY FUNCTIONAL ADDRESS THE MATRIX USED, not just one. On
         * Honda the 10 03 went to both 0x18DB33F1 and 0x18DBFFF1, and a module
         * listening only on the one we skipped would be left in an extended
         * session for the whole per-module phase — reintroducing the fault
         * this stage exists to prevent, on exactly the module hardest to
         * notice it on.
         *
         * Not sent in Simple, which never opens a session at all.
         */
        if ((now - sentUs) < CANDIAG_DISCOVER_US) {
            return;
        }

        discIndex++;

        if (discIndex < funcCount) {
            SendSession(funcAddr[discIndex], 0x01u);
            BeginDiscoveryWindow(now);
            return;
        }

        FinishDiscovery(now);
        return;
    }

    switch (txState) {

    case TX_IDLE:
        if ((now - gapSinceUs) >= gapUs) {
            IssueNext();
        }
        break;

    case TX_WAIT_FF:
        if (now >= deadlineUs) {
            /* Unanswered. Recorded and moved past — by design
               a missing answer is abandoned rather than retried, and on a sweep
               most identifiers will not exist. */
            toCount++;
            Emit(CANDIAG_EV_NO_ANSWER, NULL, 0);
            gapUs = CANDIAG_RECOVER_US;   /* it is probably busy, not deaf */
            FinishTransaction(now);
            MarkDirty();
        }
        break;

    case TX_WAIT_CF:
        if (now >= deadlineUs) {
            toCount++;
            Emit(CANDIAG_EV_TRUNCATED, NULL, 0);
            gapUs = CANDIAG_RECOVER_US;
            FinishTransaction(now);
            MarkDirty();
        }
        break;

    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
/* Receive                                                             */
/* ------------------------------------------------------------------ */

const CANPollTxEcho_t *CANDiag_OnRxFrame(uint32_t id, bool ext, uint8_t dlc,
                                         const uint8_t *data,
                                         uint64_t timestampUs) {

    if (phase == CANDIAG_IDLE || phase == CANDIAG_DONE || phase == CANDIAG_REFUSED) {
        return NULL;
    }

    if (bike == NULL || ext != bike->diagExtended || dlc < 2u) {
        return NULL;
    }

    uint8_t pci = (uint8_t)(data[0] & 0xF0u);

    /*
     * The session reset wants the state change, not the answers.
     *
     * Every module replies 50 01 and every reply is captured raw through the
     * normal path, which is all we need. Enrolling anything here would blur
     * what the source mask means — a module is discovered by the pass that
     * asked "are you there", not by the one that tidies up afterwards.
     */
    if (phase == CANDIAG_SESSION_RESET) {
        return NULL;
    }

    /* ---- the blind probe: one address, one possible responder ---- */

    if (phase == CANDIAG_PROBE) {

        bool ok = (pci == 0x00u)
               && ( (data[1] == 0x50u)
                 || (data[1] == 0x7Fu && dlc >= 3u && data[2] == 0x10u) );

        if (!ok) {
            return NULL;
        }

        /*
         * ISO 15765 says exactly one ID can answer a physically addressed
         * request: the request with bit 3 of the low nibble set. Anything else
         * arriving here is a straggler from an earlier pass, and crediting it
         * to whichever address happens to be under the probe would invent a
         * find that was never made.
         *
         * A bus capture shows that exact shape — 0x7EE answering 7 ms
         * behind the others and landing in the middle of an unrelated transfer.
         *
         * It is logged raw by the normal path regardless. Only the attribution
         * is refused, not the data.
         */
        if (id != ResponseIdFor(PhysSlotId(physAddr))) {
            return NULL;
        }

        if (data[1] == 0x7Fu) {
            nrcCount++;
        } else {
            ansCount++;
            sessionOpened = true;   /* the probe's own 10 03 IS the session */
        }

        /*
         * Reported here rather than through AddModule(), because a probe find
         * is deliberately not on the enumerated list — see IssueNext(). The
         * source mask is PHYS alone, which is the entire point of the record: a
         * module that answers only when addressed personally is a different
         * animal from one that listens to the functional address.
         *
         * Guarded on the first answer only. AddModule() deduplicates by ID and
         * this path does not, so without the guard a module that answered twice
         * inside the 100 ms window would appear twice in the module list on the
         * desktop — reading as two devices sharing one address.
         */
        if (!physAnswered) {
            uint8_t p[5];
            p[0] = (uint8_t)(id >> 24);
            p[1] = (uint8_t)(id >> 16);
            p[2] = (uint8_t)(id >> 8);
            p[3] = (uint8_t)(id);
            p[4] = CANDIAG_SRC_PHYS;
            Emit(CANDIAG_EV_MODULE_FOUND, p, 5);
        }

        /* After the emit, because the emit is guarded on it. Setting it above
           would suppress the record it is meant to gate. */
        physAnswered = true;

        MarkDirty();
        return NULL;
    }

    /* ---- discovery broadcasts: anything answering is a module ---- */

    if (phase == CANDIAG_DISCOVER) {

        const DiscoveryPass_t *p = DiscPass();
        uint8_t src = p->srcBit;
        bool    looksLikeAnswer;

        /*
         * IT MUST COME FROM A DIAGNOSTIC RESPONSE ID.
         *
         * With only the byte-pattern test below as a filter, ANY frame of the
         * right width whose first two bytes happened to read 0x 41 / 0x 7E /
         * 0x 50 during a 200 ms window would be enrolled as a module —
         * Yamaha's 0x23A broadcast, or anything on a busy car bus. Enrolment is
         * not harmless: RequestIdFor() turns that ID into a physical request ID
         * (0x23A -> 0x232) and the scan then TRANSMITS on it, an ID that may
         * belong to another ECU. The whitelist checks payloads, not IDs, so
         * nothing else stands in the way.
         *
         * Range taken from the profile rather than literals:
         *   11-bit  0x7E8..0x7EF   — the block containing diagResponseId
         *   29-bit  0x18DAF1xx     — any source answering our tester address
         */
        const uint32_t respBase = bike->diagExtended
                                ? (bike->diagResponseId & 0xFFFFFF00u)
                                : (bike->diagResponseId & ~0x07u);
        const uint32_t respMask = bike->diagExtended ? 0xFFFFFF00u : ~0x07u;

        if ((id & respMask) != respBase) {
            return NULL;
        }

        /*
         * IT MUST BE AN ANSWER TO THE SERVICE THIS PASS ASKED.
         *
         * Not pedantry. Taking any 0x7F as proof of life lets discovery "find"
         * a module on the strength of 03 7F 09 78 — a stale response-pending
         * for a Mode 09 read issued seconds earlier, in the PREVIOUS scan. A
         * conversation already abandoned would be answering a question that
         * was never asked. This has been observed on a real bus.
         *
         * A refusal still enumerates the module. NRC 0x11, 0x12, 0x22 and 0x7F
         * all mean "I am here and I heard you", which is the only thing
         * discovery is asking about. On the Yamaha, 0x7EB and 0x7EE answer the
         * UDS broadcast and refuse the OBD one, and both of those facts are
         * worth having.
         */
        looksLikeAnswer = (pci == 0x00u)
                       && ( (data[1] == p->respSid)
                         || (data[1] == 0x7Fu && dlc >= 3u
                             && data[2] == p->service) );

        if (!looksLikeAnswer) {
            return NULL;
        }

        /*
         * A Mode 01 bitmap arriving here is NOT used for chaining, deliberately.
         *
         * Every responder answers the one functional request, so a single
         * chainMore would end up holding whatever the last module to reply said,
         * and module 0 would chain or stop according to module 2's
         * capabilities. Each module is re-asked PID 0x00 physically when its
         * turn comes, so its chain is driven by its own answer.
         *
         * The response is still captured raw. It simply is not trusted to speak
         * for anyone but the module that sent it.
         */
        if (data[1] == 0x7Fu) {
            nrcCount++;
        } else {
            ansCount++;
        }

        AddModule(id, src);
        MarkDirty();
        return NULL;
    }

    /* ---- per-module phases: only the module we are addressing ---- */

    if (txState == TX_IDLE) {
        return NULL;
    }

    /*
     * Who is allowed to answer right now.
     *
     * NOT simply moduleRespId[moduleIndex]. During the probe stage the sweep is
     * running against an address that is deliberately absent from the module
     * list, and using the list here would filter out every single response to
     * it — a probe find would be discovered and then queried into silence.
     */
    const uint32_t expectRespId = probing ? ResponseIdFor(PhysSlotId(physAddr))
                                          : moduleRespId[moduleIndex];

    if (id != expectRespId) {
        return NULL;
    }

    if (txState == TX_WAIT_FF && pci == 0x00u) {

        /*
         * NRC 0x78 is "response pending" and is NOT the answer. The ECU is
         * asking for more time and the real block follows separately. Ending
         * the transaction here would turn a 17-character VIN into a four-byte
         * refusal — this has been seen on a real bus.
         *
         * So restart the deadline instead of completing anything.
         */
        if (dlc >= 4u && data[1] == 0x7Fu && data[3] == 0x78u) {
            /*
             * P2*, not another P2.
             *
             * 100 ms is a perfectly good figure for a normal response and
             * completely wrong for this one. The ECU has been measured taking
             * over eight seconds on a calibration-checksum read, repeating 0x78
             * throughout, and because a UDS server handles one request at a
             * time it ignores everything sent in the meantime. Restarting at
             * P2 lost the next read in that scan, and then forty of the
             * forty-one in the Advanced scan that followed.
             *
             * Abandoning a request the ECU has not abandoned does not cost one
             * answer. It costs every answer after it.
             */
            deadlineUs = timestampUs + CANDIAG_PENDING_US;

            /* Worth a record: it explains a multi-second gap that would
               otherwise look like the scan having stalled. */
            pendCount++;
            Emit(CANDIAG_EV_PENDING, NULL, 0);
            MarkDirty();
            return NULL;
        }

        if (dlc >= 4u && data[1] == 0x7Fu) {
            /*
             * A real refusal, and refusals are the point of a sweep rather
             * than a failure of one.
             *
             *   0x11  service not supported here at all
             *   0x31  the identifier does not exist here — the normal answer
             *   0x33  it EXISTS but is locked, which is far more interesting
             *
             * No escalation to an extended session on 0x7E/0x7F:
             * CANDIAG_SESSION_OPEN runs unconditionally on every module before
             * its sweep, so there is nothing to escalate to. This ECU answers
             * 0x11, 0x12 and 0x22, never 0x7E or 0x7F, in any capture.
             */
            nrcCount++;

            /*
             * Refused intermediate or event read. Frame is 03 7F <svc> <NRC>,
             * so the NRC is data[3] — NOT data[2], which is the echoed service.
             */
            if ((phase == CANDIAG_INTERMEDIATE || phase == CANDIAG_EVENTREAD)
                && dlc >= 4u) {
                uint8_t nrc = data[3];
                EmitReadResult(2u, nrc);

                /* 7F 12 12 means no more nonzero events — end the sweep. Other
                   NRCs (21 not-ready, 10 checksum) are per-slot; keep going. */
                if (phase == CANDIAG_EVENTREAD && nrc == 0x12u) {
                    evtStop = true;
                }
            }

        } else {
            ansCount++;

            /*
             * Positive single-frame intermediate read. 0x21 echoes as
             * 61 <id> (2 bytes), 0x22 as 62 <hi> <lo> (3 bytes); the rest of
             * the PCI length is payload.
             */
            if (phase == CANDIAG_INTERMEDIATE) {
                uint8_t len  = (uint8_t)(data[0] & 0x0Fu);
                uint8_t echo = (intermCurSvc == 0x22u) ? 3u : 2u;
                uint16_t payload = (len > echo) ? (uint16_t)(len - echo) : 0u;
                EmitReadResult(0u, payload);
            }

            /*
             * A positive 50 03 is the ONLY thing that opens a session, and it
             * is what CANDIAG_SESSION_CLOSE keys off. A module that refused the
             * session is never asked to leave one.
             */
            if (phase == CANDIAG_MODE22 && data[1] == 0x50u && dlc >= 3u
                && data[2] == 0x03u) {
                sessionOpened = true;
            }

            /*
             * Mode 01 chain continuation.
             *
             * chainMore is set true at the phase transition and cleared on
             * every send, so THIS is what keeps the chain going. Without it each
             * module gets exactly one bitmap request, PID 0x00, even when the
             * ECU answers
             *
             *     06 41 00 BE 3E B0 01
             *                       ^^ bit 0: "the 0x21-0x40 block exists"
             *
             * and PIDs 0x21 upwards are never enumerated on any module.
             *
             * The flag is set here because this is the only place the answer is
             * seen. The PCI length nibble gives the payload length, so the last
             * payload byte is data[len]; a bitmap response is 0x41 + PID + four
             * bytes, hence len == 6. Anything else is not a bitmap and ends the
             * chain by leaving chainMore false, which is the safe direction —
             * a chain that stops early loses data, a chain that runs on asks an
             * ECU for blocks it already said do not exist.
             */
            if (phase == CANDIAG_MODE01) {
                uint8_t len = (uint8_t)(data[0] & 0x0Fu);
                if (len == 6u && dlc >= 7u && data[1] == 0x41u) {
                    chainMore = ((data[6] & 0x01u) != 0u);
                }
            }

            /*
             * Mode 09 supported-InfoTypes bitmap. Same shape as the Mode 01
             * one: 49 <block> then four bytes, MSB of the first = InfoType
             * block+1.
             *
             * The block check matters. A bitmap answer for a block we are no
             * longer on — a straggler, or a response that arrived after a
             * timeout moved us along — would otherwise redirect the walk to a
             * set of InfoTypes belonging to a different part of the range.
             *
             * Left at zero by a refusal or a timeout, which ends the phase with
             * nothing asked. That is the correct outcome for a module with no
             * Mode 09 at all, which is what 0x7EB and 0x7EE are expected to be.
             */
            if (phase == CANDIAG_MODE09) {
                uint8_t len = (uint8_t)(data[0] & 0x0Fu);
                if (len == 6u && dlc >= 7u && data[1] == 0x49u
                    && data[2] == (uint8_t)(m09Block * 0x20u)) {
                    m09Mask = ((uint32_t)data[3] << 24)
                            | ((uint32_t)data[4] << 16)
                            | ((uint32_t)data[5] << 8)
                            |  (uint32_t)data[6];
                }
            }
        }

        FinishTransaction(timestampUs);
        MarkDirty();
        return NULL;
    }

    if (txState == TX_WAIT_FF && pci == 0x10u) {

        uint32_t total = ((uint32_t)(data[0] & 0x0Fu) << 8) | (uint32_t)data[1];

        if (total <= 6u) {
            return NULL;     /* malformed; let it time out */
        }

        /*
         * Multi-frame intermediate read. The first frame already carries the
         * 12-bit total, so the cross-check is emitted here rather than waiting
         * for the consecutive frames — they are logged raw regardless. echo is
         * 2 bytes for 0x61, 3 for 0x62.
         */
        if (phase == CANDIAG_INTERMEDIATE || phase == CANDIAG_EVENTREAD) {
            uint16_t echo = (intermCurSvc == 0x22u) ? 3u : 2u;
            uint16_t payload = (total > echo) ? (uint16_t)(total - echo) : 0u;
            EmitReadResult(1u, payload);
        }

        cfRemaining = ((total - 6u) + 6u) / 7u;

        const CANPollTxEcho_t *e =
            CANPoll_SendTo(RequestIdFor(id), bike->diagExtended, flowCtrl);

        if (e == NULL) {
            /* Could not answer, so nothing more is coming. Close it out rather
               than waiting for frames that will never arrive. */
            toCount++;
            FinishTransaction(timestampUs);
            MarkDirty();
            return NULL;
        }

        txState     = TX_WAIT_CF;
        awaitRespId = id;
        sentUs      = timestampUs;
        deadlineUs  = timestampUs + CANDIAG_CF_US;

        /* Copied, because CANPoll_SendTo() hands back a pointer to storage it
           reuses on its next call and the caller logs this after the frame that
           provoked it. */
        echoCopy = *e;
        MarkDirty();
        return &echoCopy;
    }

    if (txState == TX_WAIT_CF && pci == 0x20u) {

        if (cfRemaining > 0u) {
            cfRemaining--;
        }

        if (cfRemaining == 0u) {
            ansCount++;
            FinishTransaction(timestampUs);
            MarkDirty();
        }
        return NULL;
    }

    return NULL;
}

/* ------------------------------------------------------------------ */
/* Reporting                                                           */
/* ------------------------------------------------------------------ */

bool CANDiag_IsRunning(void) {
    return (phase != CANDIAG_IDLE)
        && (phase != CANDIAG_DONE)
        && (phase != CANDIAG_REFUSED);
}

CANDiagPhase_t CANDiag_GetPhase(void)  { return phase; }
const char *CANDiag_GetRefusal(void)   { return refusal; }

const char *CANDiag_GetPhaseName(void) {
    switch (phase) {
    /* Kept short deliberately — the panel is 17 columns. */
    case CANDIAG_DISCOVER:      return "Discovery";
    case CANDIAG_SESSION_RESET: return "Session reset";
    case CANDIAG_MODE01:   return "Mode 01 PIDs";
    case CANDIAG_MODE09:   return "Mode 09 info";
    case CANDIAG_INTERMEDIATE: return "Intermediate";
    case CANDIAG_SESSION_OPEN:  return "Open session";
    case CANDIAG_MODE22:   return "Mode 22 DIDs";
    case CANDIAG_EVENTREAD: return "Event reads";
    case CANDIAG_SESSION_CLOSE: return "Close session";
    case CANDIAG_PROBE:    return "Blind probe";
    case CANDIAG_DONE:     return "Complete";
    case CANDIAG_REFUSED:  return "Refused";
    default:               return "Idle";
    }
}

uint8_t  CANDiag_GetModuleCount(void)   { return moduleCount; }
uint8_t  CANDiag_GetModuleIndex(void)   { return moduleIndex; }
uint16_t CANDiag_GetRequestCount(void)  { return reqCount; }
uint16_t CANDiag_GetAnsweredCount(void) { return ansCount; }
uint16_t CANDiag_GetRefusedCount(void)  { return nrcCount; }
uint16_t CANDiag_GetTimeoutCount(void)  { return toCount; }
uint16_t CANDiag_GetPendingCount(void)  { return pendCount; }

bool CANDiag_TakeDirty(void) {
    bool d = dirty;
    dirty = false;
    return d;
}
