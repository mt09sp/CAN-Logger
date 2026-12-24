#ifndef BIKECONFIG_H
#define BIKECONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

/*
 * Which bike are we plugged into, and what does that imply.
 *
 * TWO SEPARATE THINGS, deliberately, because they have very different costs to
 * change:
 *
 *   The TABLE (BikeDef_t below) lives in .rodata and is compiled in with the
 *   firmware. Adding a field to it costs nothing, ever — there is no stored
 *   data to invalidate. So it can grow freely as the diagnostics work lands.
 *
 *   The FLASH RECORD stores only WHICH bike is selected — an id and a couple
 *   of housekeeping fields. Changing its shape means versioning and migration,
 *   so it is kept as small as it can possibly be.
 *
 * Conflating them is what creates migration pain later: store the whole
 * definition and every firmware change that touches the table invalidates what
 * is on the chip.
 */

/* Own sector. logindex.c owns 0x000000 and rewrites it on every file rotation;
   bike type changes perhaps twice in the life of the unit. Two things with
   wildly different lifetimes do not belong in one erase block, especially with
   wear-levelling still an open TODO on that sector. */
#define BIKECONFIG_FLASH_ADDR   0x001000u

/*
 * THESE ARE BUS PROFILES, NOT VEHICLES.
 *
 * The names are shorthand for the two bikes on hand, because that is what is
 * easy to type and easy to pick from a menu. What each entry actually
 * characterises is a way a bus behaves:
 *
 *   YAMAHA   11-bit, broadcasts operational data, answers service 0x21.
 *   HONDA    29-bit, broadcasts nothing, request/response only. "Honda OBD"
 *            is the more honest name and is what the menu shows.
 *
 * Anything that behaves the same way belongs on the same entry, whatever badge
 * is on it. A car plugged into this would come up in AUTO, match nothing, and
 * simply listen — which is the correct outcome, not a gap.
 *
 * MOST OF THE TABLE IS STANDARD, NOT VEHICLE-SPECIFIC. 0x7DF, 0x7E0 and 0x7E8
 * are ISO 15765 and are the same everywhere an 11-bit diagnostic bus exists.
 * Only two things are genuinely per-vehicle:
 *
 *   presenceId    what to wait for before transmitting
 *   pollRequest   and service 0x21 is the ONLY non-standard service we send
 *
 * So adding another 11-bit vehicle is two fields, not eight. Worth knowing
 * before anyone assumes it is a big job.
 */
typedef enum {
    /*
     * Identify from the bus rather than being told.
     *
     * The default, and the right default: a factory-fresh board with blank
     * flash comes up in AUTO, which is both safe — no transmission until a
     * bus is positively identified — and useful, rather than being inert
     * until someone visits the menu.
     */
    BIKE_AUTO   = 0,

    /*
     * Vehicle-specific profiles. These sit ON TOP of a generic base — the only
     * thing BIKE_YAMAHA adds to BIKE_GENERIC_OBD_11 is a presence trigger and
     * the 0x21 request.
     *
     * BIKE_HONDA differs from BIKE_GENERIC_OBD_29 in exactly one field,
     * padByte: its tool pads 0xAA where the standard says nothing and everyone
     * else uses 0x55. That is the whole delta, and it is the case for keeping
     * them separate — a vendor quirk can be recorded without first splitting
     * an alias apart.
     */
    BIKE_YAMAHA = 1,
    BIKE_HONDA  = 2,

    /*
     * Generic baselines. Standards-only, no vehicle knowledge.
     *
     * BIKE_GENERIC_OBD_11 is what a car would be, and is the base every 11-bit
     * vehicle profile is a small delta from. Neither generic entry polls: a
     * poll needs a vehicle-specific request, and by definition these have none.
     *
     * Neither can be AUTO-matched either, since presenceId is 0 — there is no
     * broadcast ID that means "generic". They are explicit selections.
     */
    BIKE_GENERIC_OBD_11 = 3,
    BIKE_GENERIC_OBD_29 = 4,

    /*
     * K-LINE IS NOT A CAN BUS AND THIS STRUCT DOES NOT DESCRIBE IT.
     *
     * Present so the menu is honest about what is planned, and so the shape
     * mismatch is visible rather than discovered later: every field below is a
     * CAN identifier or a CAN width, and K-line has neither — different
     * physical layer, different addressing, 5-baud or fast init.
     *
     * When it lands this either grows a transport field and the CAN fields
     * become conditional, or K-line gets its own table. Open question, and it
     * depends on whether K-line is a SELECTION or a parallel CAPABILITY that
     * runs alongside CAN.
     */
    BIKE_GENERIC_KLINE  = 5,

    BIKE_ID_COUNT
} BikeId_t;

typedef struct {
    BikeId_t     id;
    const char  *name;              /* menu label, <= 15 chars              */

    /*
     * 11-bit or 29-bit broadcast traffic. Also the discriminator AUTO uses,
     * and eventually what picks between canpoll11 and canpoll29.
     *
     * This exists because a numeric ID alone is ambiguous: standard 0x23A and
     * extended 0x23A are different frames on the wire that compare equal in a
     * uint32_t. Matching presence on the number alone would let a 29-bit bike
     * falsely satisfy an 11-bit bike's gate — and the consequence of that is
     * transmitting one manufacturer's requests at another's ECU.
     */
    bool         broadcastExtended;
    uint32_t     presenceId;        /* ECU readiness trigger. 0 = unknown   */

    /*
     * ISO 15765 diagnostic addressing. All three are needed by the
     * identification scan: functional for discovery, physical for the reads.
     */
    bool         diagExtended;
    uint32_t     diagRequestId;     /* physical,   e.g. 0x7E0 */
    uint32_t     diagResponseId;    /*             e.g. 0x7E8 */
    uint32_t     diagFunctionalId;  /* UDS broadcast,  e.g. 0x7DF */

    /*
     * Legacy OBD-II functional address, which is NOT always the UDS one.
     *
     * On 11-bit they are both 0x7DF and the distinction never surfaces. On the
     * Honda's 29-bit bus they differ: 0x18DB33F1 is the ISO 15765-4 OBD
     * broadcast (target 0x33), while UDS discovery goes to 0x18DBFFF1. Sending
     * Mode 01 to the UDS address would ask the wrong audience.
     */
    uint32_t     obdFunctionalId;

    /*
     * ISO-TP pad byte for unused bytes in a frame we TRANSMIT.
     *
     * Means nothing on the wire — but it is what a manufacturer's own tool
     * uses, and matching it keeps our frames byte-identical to theirs. Yamaha
     * and the generics pad 0x55; Honda's tool pads 0xAA.
     *
     * TRANSMIT ONLY, and the distinction is real rather than pedantic: padding
     * is not even consistent per bus. On the Honda the ECM at SA 0x10 answers
     * padded 0xAA while the second module at SA 0x1A answers padded 0x00, and
     * the tool's own Mode 01 requests carry stale bytes from a previous frame
     * rather than any pad value at all. Nothing should ever
     * be inferred from a received pad byte, and nothing does.
     */
    uint8_t      padByte;

    /*
     * Can the identification scan run on this profile?
     *
     * SEPARATE from pollSupported and not derivable from it. Generic OBD 11
     * has no poll — a poll needs a vehicle-specific request and it has none —
     * but it is exactly the profile diagnostics exists for. Conflating the two
     * would lock the scan out of the one place it is most useful.
     *
     * True for every CAN profile, 11-bit and 29-bit. False only for
     * K-line, which is not a CAN bus and has no handler. The menu refuses with
     * a reason rather than running a scan that silently finds nothing.
     */
    bool         diagSupported;

    bool         pollSupported;
    uint8_t      pollRequest[8];

    /*
     * Intermediate reads — known-supported diagnostic reads for THIS bike,
     * run as part of the Simple scan (and therefore Advanced, which runs
     * Simple first). Distinct from the blind Mode 22 sweep, which is Advanced
     * probing for identifiers we do NOT know exist.
     *
     * These are reverse-engineered from the ECU image: Yamaha service 0x21
     * learned/persistent reads and a couple of 0x22 DIDs. Reads only, default
     * session, nothing here changes ECU state. NULL for a profile with none,
     * which makes the phase a no-op. See IntermediateRead_t.
     */
    const struct IntermediateRead *intermediateReads;
    uint8_t      intermediateCount;

    /*
     * Saved-event / freeze-frame records readable by service 0x12
     * (12 nn 01 11). ADVANCED only — needs the extended session. This is the
     * number of event slots to sweep (Yamaha: 10); 0 = unsupported, phase is
     * a no-op. Reading sets a capture-inhibit latch in
     * the ECU, which the sweep clears deliberately — handled in candiag.c.
     */
    uint8_t      eventSlots;

} BikeDef_t;

/*
 * One intermediate read.
 *
 *   service     0x21 -> sent as 02 21 <id>      (id low byte = local ID)
 *               0x22 -> sent as 03 22 <id hi><id lo>  (id = full DID)
 *   id          local ID (0x21) or DID (0x22)
 *   expectLen   application payload length AFTER the echo, from the ECU
 *               image. Logged alongside the actual length as a cross-check;
 *               never used to drop a reply. 0 = unknown, do not flag.
 */
typedef struct IntermediateRead {
    uint8_t  service;
    uint16_t id;
    uint16_t expectLen;
} IntermediateRead_t;

/*
 * Poll timing is deliberately NOT in here. CANPOLL_GAP_US and the two timeouts
 * are measured values for the Yamaha and would be invented numbers for anything
 * else. Moving them into the table later costs nothing — see the note at the
 * top about why the table is free to grow.
 */

/// Load the saved selection from flash. Blank or corrupt flash gives BIKE_AUTO.
void BikeConfig_Init(void);

/// What the menu is showing. May be BIKE_AUTO.
BikeId_t BikeConfig_GetSelection(void);

/// Change the selection live, without touching flash.
///
/// Takes effect immediately — the poll notices the definition has changed,
/// abandons anything in flight and re-arms its presence gate against the new
/// bike. Selecting is separate from saving on purpose: trying a bike on the
/// bench should not commit it.
void BikeConfig_SetSelection(BikeId_t id);

/// Persist the current selection. Erases and rewrites its own sector.
HAL_StatusTypeDef BikeConfig_Save(void);

/// True when the live selection matches what is in flash — so the menu can say
/// whether Save would do anything.
bool BikeConfig_IsSaved(void);

/// The definition actually in force, or NULL if none is.
///
/// NULL means "do not transmit". That happens while AUTO has not yet identified
/// the bus, and it is the safe answer: an unidentified bike is exactly when you
/// do not want requests going out.
const BikeDef_t *BikeConfig_GetEffective(void);

/// Table lookup by id. NULL for BIKE_AUTO, which is a selection rather than a
/// definition, and NULL for anything out of range.
const BikeDef_t *BikeConfig_GetDef(BikeId_t id);

/// Menu label for any selection, including BIKE_AUTO. Never NULL.
const char *BikeConfig_GetName(BikeId_t id);

/// Feed received frames in while AUTO is unresolved.
///
/// Matches against every definition's presence trigger, ID and width together.
/// First match wins and becomes the effective bike until the selection changes.
/// A definition with presenceId 0 can never match — which is how an entry whose
/// IDs we do not know yet stays out of the running.
void BikeConfig_OnRxFrame(uint32_t id, bool ext);

/// True once AUTO has identified the bus. Always false for an explicit
/// selection, which needs no resolving.
bool BikeConfig_AutoResolved(void);

/// Could the CURRENT SELECTION ever poll, ignoring whether the bus has turned
/// up yet?
///
/// Deliberately about the selection rather than the live state, because it
/// answers a question asked at boot: the display has to say what this unit is
/// going to do before any frame has arrived, and BikeConfig_GetEffective() is
/// NULL at that point for AUTO whether or not the bike turns out to be
/// pollable.
///
/// AUTO answers true. It is unresolved, not unsupported, and claiming SILENT
/// on a screen that is about to start polling a Yamaha would be the worse lie.
/// Honda answers false, but NOT because 29-bit is unimplemented — the
/// identification scan runs on it. It answers false because a poll needs a
/// vehicle-specific request and we have no Honda equivalent of the Yamaha's
/// 0x21. Selecting it is a deliberate drop to capture-plus-scan, and the
/// display should say so rather than showing ACTIVE over a poll that will
/// never run.
bool BikeConfig_SelectionSupportsPoll(void);

/// True if the current selection came from flash rather than the BIKE_AUTO
/// default.
///
/// Purely diagnostic: "saved but rejected on read" and "never written" both
/// present as coming up in Auto, and this lets the screen separate them.
bool BikeConfig_LoadedFromFlash(void);

/// Diagnostic: which validation check rejected the stored selection —
/// "ok", "blank", "magic", "ver", "csum" or "range" — and the raw magic word
/// that was read.
const char *BikeConfig_LoadReject(void);
uint32_t    BikeConfig_LoadedMagic(void);

#endif
