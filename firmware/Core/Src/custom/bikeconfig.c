#include "bikeconfig.h"
#include "w25qxx.h"
#include <string.h>

/* ------------------------------------------------------------------ */
/* The table                                                           */
/* ------------------------------------------------------------------ */

/*
 * Hard-coded on purpose. There are too few vehicle definitions for loading
 * them from the SD card to be worth the complexity.
 *
 * Indexed by BikeId_t, so the order here must match the enum. BIKE_AUTO has no
 * entry: it is a selection, not a definition.
 */
/*
 * Yamaha intermediate reads. Reverse-engineered from the MT-09SP ECU image —
 * learned fuel terms, the RPM x throttle operating histogram, a tick counter
 * and a retained counter. Mask caveat: an all-0xFF payload is not necessarily
 * an erased counter. The desktop decoder applies the mask rules; the logger
 * just captures raw.
 *
 * expectLen is the application payload the ECU image says each returns, after
 * the 0x61/0x62 echo. Logged against the actual length, never used to discard.
 */
static const IntermediateRead_t yamahaIntermediate[] = {
    { 0x21u, 0x54u, 12u },   /* six learned fuel terms, 6x u16 BE */
    { 0x21u, 0x60u, 60u },   /* operating histogram, 15x u32 BE   */
    { 0x21u, 0x61u, 40u },
    { 0x21u, 0x65u, 32u },
    { 0x21u, 0x66u, 48u },
    { 0x21u, 0x67u, 44u },
    { 0x21u, 0x69u,  8u },
    { 0x21u, 0x6Bu, 60u },
    { 0x21u, 0x6Cu, 40u },
    { 0x21u, 0x6Du, 60u },
    { 0x21u, 0x6Eu, 60u },
    { 0x21u, 0x6Fu, 58u },
    { 0x21u, 0x70u, 60u },
    { 0x21u, 0x71u, 44u },
    { 0x22u, 0xF1A1u, 4u },  /* software tick counter, u32 BE     */
    { 0x22u, 0xF1A2u, 2u },  /* retained counter derivative, u16  */
};
#define YAMAHA_INTERMEDIATE_COUNT \
    (sizeof(yamahaIntermediate) / sizeof(yamahaIntermediate[0]))

static const BikeDef_t bikeTable[] = {
    {
        .id                = BIKE_YAMAHA,
        .name              = "Yamaha",

        /* Measured across two independent key-on cycles. 0x23A comes up in the
           same millisecond as the fast ECU frames, where the ABS group leads
           them by ~0.9 s and 0x401 is present with the bike off. */
        .broadcastExtended = false,
        .presenceId        = 0x23Au,

        /* ISO 15765, not a Yamaha discovery. Identical on any 11-bit
           diagnostic bus, so these three copy straight across to the next
           vehicle that turns up. */
        .diagExtended      = false,
        .diagRequestId     = 0x7E0u,
        .diagResponseId    = 0x7E8u,
        .diagFunctionalId  = 0x7DFu,
        .obdFunctionalId   = 0x7DFu,
        .padByte           = 0x55u,

        .diagSupported     = true,
        .pollSupported     = true,
        .pollRequest       = { 0x02, 0x21, 0x01, 0x55, 0x55, 0x55, 0x55, 0x55 },
        .intermediateReads = yamahaIntermediate,
        .intermediateCount = YAMAHA_INTERMEDIATE_COUNT,
        .eventSlots        = 10u,   /* 900..D80, service 0x12, Advanced */
    },
    {
        .id                = BIKE_HONDA,
        .name              = "Honda OBD",

        /*
         * CBR650R, ECM part 38770-MKY-UE3 (RH850). 29-bit, 500 kbps, ISO
         * 15765-4 normal fixed addressing. Every ID here is measured, from bus
         * captures.
         *
         *   0x18DA{TA}{SA}   physical.  Tester is SA 0xF1, ECM is TA 0x10
         *   0x18DAF110       the ECM answering us
         *   0x18DBFFF1       UDS functional broadcast
         *   0x18DB33F1       legacy OBD functional, target 0x33
         *
         * A second module answers at SA 0x1A. Its identity is unestablished.
         *
         * presenceId stays 0, the documented "cannot match" sentinel, so AUTO
         * will never resolve to Honda. That is deliberate rather than
         * unfinished: this bike broadcasts nothing to gate on, so there is no
         * readiness signal to wait for.
         *
         * pollSupported stays false FOR NOW. A poll needs a vehicle-specific
         * request and we have not worked one out here yet — which is a
         * statement about our progress, not about the bike.
         *
         * It is expected to change. The DID list carries roughly fifty
         * 0xF4xx/0xF6xx live-data identifiers, and reading them is one of the
         * things the identification scan is for. Whatever subset turns out to
         * carry Yamaha-like running data becomes the Honda poll.
         *
         * ONE THING TO SETTLE FIRST, and it is structural rather than a
         * lookup: pollRequest is a single 8-byte frame, which assumes a poll
         * is ONE request repeated. Yamaha's 0x21 01 fits that — it returns
         * everything in one multi-frame reply. If Honda's live data turns out
         * to be one value per DID across fifty identifiers, a poll there is a
         * ROTATION, not a repetition, and this field cannot express it.
         */
        .broadcastExtended = true,
        .presenceId        = 0u,

        .diagExtended      = true,
        .diagRequestId     = 0x18DA10F1u,
        .diagResponseId    = 0x18DAF110u,
        .diagFunctionalId  = 0x18DBFFF1u,
        .obdFunctionalId   = 0x18DB33F1u,

        /* Honda's own tool pads 0xAA, not 0x55. */
        .padByte           = 0xAAu,

        .diagSupported     = true,
        .pollSupported     = false,
        .pollRequest       = { 0 },
    },
    {
        /*
         * Standards-only 11-bit. What a car is, and the base every 11-bit
         * vehicle profile is a small delta from — BIKE_YAMAHA is this plus a
         * presence trigger plus one request.
         *
         * presenceId 0: there is no broadcast ID that means "generic", so AUTO
         * can never land here. Explicit selection only. It also means the poll
         * could never arm even if a request existed, which is consistent —
         * pollSupported is false because a poll needs a vehicle-specific
         * request and by definition this has none.
         */
        .id                = BIKE_GENERIC_OBD_11,
        .name              = "Generic OBD 11",

        .broadcastExtended = false,
        .presenceId        = 0u,

        .diagExtended      = false,
        .diagRequestId     = 0x7E0u,
        .diagResponseId    = 0x7E8u,
        .diagFunctionalId  = 0x7DFu,
        .obdFunctionalId   = 0x7DFu,
        .padByte           = 0x55u,

        .diagSupported     = true,   /* the profile diagnostics exists for */
        .pollSupported     = false,
        .pollRequest       = { 0 },
    },
    {
        /*
         * Standards-only 29-bit, per ISO 15765-4. READ FROM THE STANDARD, not
         * measured — no 29-bit bus has ever been connected to this logger.
         *
         *   18DB33F1   functional request  (target 0x33 = all OBD, source
         *                                   0xF1 = external tester)
         *   18DA10F1   physical request to ECU 0x10
         *   18DAF110   its response, target and source swapped
         *
         * The physical pair assumes ECU address 0x10, which is the usual engine
         * controller. The identification scan discovers real addresses from who
         * answers the functional request, so these are a starting point rather
         * than an assertion — and on 29-bit the blind probe walks all 256
         * target addresses, so a wrong guess here costs nothing.
         *
         * THE TWO FUNCTIONAL ADDRESSES DIFFER, and that is the one judgement
         * call in this entry. 0x33 is the ISO 15765-4 functional target for
         * legacy OBD specifically; 0xFF is the "all nodes" target a UDS tester
         * uses. OBD and UDS discovery are separate passes, so each gets its
         * own functional address.
         *
         * INFERRED, from the standard plus one vehicle — Honda's own tool
         * broadcasts TesterPresent to 0x18DBFFF1 in a captured session.
         * No non-Honda 29-bit bus has ever been connected to this logger. If
         * it turns out a generic bus wants 0x33 for both, the symptom is one
         * discovery pass finding nothing, which the log states plainly.
         */
        .id                = BIKE_GENERIC_OBD_29,
        .name              = "Generic OBD 29",

        .broadcastExtended = true,
        .presenceId        = 0u,

        .diagExtended      = true,
        .diagRequestId     = 0x18DA10F1u,
        .diagResponseId    = 0x18DAF110u,
        .diagFunctionalId  = 0x18DBFFF1u,   /* UDS, all nodes */
        .obdFunctionalId   = 0x18DB33F1u,   /* legacy OBD     */
        .padByte           = 0x55u,

        /*
         * ENABLED. The 29-bit handler is the generic one — width-aware
         * addressing, per-profile padding and a 256-wide probe all live in
         * candiag.c and none of it is Honda-specific.
         */
        .diagSupported     = true,
        .pollSupported     = false,
        .pollRequest       = { 0 },
    },
    {
        /*
         * NOT A CAN BUS. Every field here is meaningless and set to zero to say
         * so — see the note on BIKE_GENERIC_KLINE in bikeconfig.h.
         *
         * It is in the table so the menu is honest about what is planned and so
         * the shape mismatch is visible now rather than discovered later. All
         * zeros means it can never AUTO-match and can never poll, which is
         * exactly right for something with no implementation behind it.
         */
        .id                = BIKE_GENERIC_KLINE,
        .name              = "Generic K-Line",

        .broadcastExtended = false,
        .presenceId        = 0u,

        .diagExtended      = false,
        .diagRequestId     = 0u,
        .diagResponseId    = 0u,
        .diagFunctionalId  = 0u,
        .obdFunctionalId   = 0u,
        .padByte           = 0u,

        .diagSupported     = false,  /* not a CAN bus at all */
        .pollSupported     = false,
        .pollRequest       = { 0 },
    },
};

#define BIKE_TABLE_COUNT  (sizeof(bikeTable) / sizeof(bikeTable[0]))

/* ------------------------------------------------------------------ */
/* Flash record                                                        */
/* ------------------------------------------------------------------ */

#define BIKECONFIG_MAGIC    0x424B4931u   /* "BKI1" */
#define BIKECONFIG_VERSION  1u

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t bikeId;
    uint32_t checksum;
} BikeStore_t;

/* Deliberately trivial. This guards against a half-finished write and against
   an erased sector reading as 0xFF, not against a determined attacker. */
static uint32_t BikeConfig_Checksum(const BikeStore_t *s) {
    return s->magic + (uint32_t)s->version + (uint32_t)s->bikeId + 0xA5A5A5A5u;
}

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

static BikeId_t selection   = BIKE_AUTO;
static BikeId_t storedId    = BIKE_AUTO;
static bool     storedValid = false;

/* Diagnostic only — why the stored selection was not used, and the raw magic
   that was actually read. */
static const char *loadReject = "init";
static uint32_t    loadedMagic = 0;

/* Resolved by AUTO from bus traffic. NULL until it identifies something. */
static const BikeDef_t *autoMatch = NULL;

void BikeConfig_Init(void) {

    BikeStore_t s = { 0 };

    W25QXX_ReadBytes(BIKECONFIG_FLASH_ADDR, (uint8_t *)&s, sizeof(s));

    selection   = BIKE_AUTO;
    storedId    = BIKE_AUTO;
    storedValid = false;
    autoMatch   = NULL;

    /*
     * Which check failed, kept for the display.
     *
     * A save can report success — the write-back read matches — and the next
     * boot still come up in Auto. Four conditions have to pass, so the
     * rejection names itself rather than leaving it to guesswork and a flash
     * cycle per guess.
     *
     * loadedMagic is kept raw: 0xFFFFFFFF says the sector is erased and nothing
     * was ever written there, which is a completely different fault from a
     * value that arrived but failed validation.
     */
    loadedMagic = s.magic;

    if (s.magic == 0xFFFFFFFFu) {
        loadReject = "blank";
    }
    else if (s.magic != BIKECONFIG_MAGIC) {
        loadReject = "magic";
    }
    else if (s.version != BIKECONFIG_VERSION) {
        loadReject = "ver";
    }
    else if (s.checksum != BikeConfig_Checksum(&s)) {
        loadReject = "csum";
    }
    else if (s.bikeId >= (uint16_t)BIKE_ID_COUNT) {
        loadReject = "range";
    }
    else {
        loadReject  = "ok";
        selection   = (BikeId_t)s.bikeId;
        storedId    = selection;
        storedValid = true;
    }

    /*
     * Anything else — erased sector, older version, corrupt write — falls
     * through to BIKE_AUTO. Which is the safe answer AND the useful one: no
     * transmission until a bike is positively identified, but it will identify
     * itself without a menu visit.
     */
}

BikeId_t BikeConfig_GetSelection(void) {
    return selection;
}

void BikeConfig_SetSelection(BikeId_t id) {

    if (id >= BIKE_ID_COUNT) {
        return;
    }

    if (id == selection) {
        return;
    }

    selection = id;

    /*
     * Any AUTO match is discarded, including when switching TO auto. A stale
     * match from the last bike is worse than no match — it would let the poll
     * arm against a definition the user has just moved away from.
     *
     * canpoll notices the effective definition has changed on its next tick,
     * abandons anything in flight and re-arms its gate. No notification
     * plumbing, and it self-heals if this is ever called from somewhere new.
     */
    autoMatch = NULL;
}

HAL_StatusTypeDef BikeConfig_Save(void) {

    BikeStore_t s;

    s.magic    = BIKECONFIG_MAGIC;
    s.version  = BIKECONFIG_VERSION;
    s.bikeId   = (uint16_t)selection;
    s.checksum = BikeConfig_Checksum(&s);

    W25QXX_EraseSector(BIKECONFIG_FLASH_ADDR);
    W25QXX_WritePage(BIKECONFIG_FLASH_ADDR, (uint8_t *)&s, sizeof(s));

    /* Read back rather than trusting the write. This is the only place the
       sector is touched, so a failure here is silent for the rest of the
       unit's life if it is not checked now. */
    BikeStore_t check = { 0 };
    W25QXX_ReadBytes(BIKECONFIG_FLASH_ADDR, (uint8_t *)&check, sizeof(check));

    if (memcmp(&s, &check, sizeof(s)) != 0) {
        return HAL_ERROR;
    }

    storedId    = selection;
    storedValid = true;
    return HAL_OK;
}

bool BikeConfig_IsSaved(void) {
    return storedValid && (storedId == selection);
}

/* ------------------------------------------------------------------ */
/* Lookup and resolution                                               */
/* ------------------------------------------------------------------ */

const BikeDef_t *BikeConfig_GetDef(BikeId_t id) {

    for (uint32_t i = 0; i < BIKE_TABLE_COUNT; i++) {
        if (bikeTable[i].id == id) {
            return &bikeTable[i];
        }
    }
    return NULL;   /* BIKE_AUTO, or out of range */
}

const char *BikeConfig_GetName(BikeId_t id) {

    if (id == BIKE_AUTO) {
        return "Auto";
    }

    const BikeDef_t *d = BikeConfig_GetDef(id);
    return (d != NULL) ? d->name : "?";
}

const BikeDef_t *BikeConfig_GetEffective(void) {

    if (selection == BIKE_AUTO) {
        return autoMatch;          /* NULL until the bus identifies itself */
    }
    return BikeConfig_GetDef(selection);
}

bool BikeConfig_AutoResolved(void) {
    return (selection == BIKE_AUTO) && (autoMatch != NULL);
}

const char *BikeConfig_LoadReject(void) { return loadReject; }
uint32_t    BikeConfig_LoadedMagic(void) { return loadedMagic; }

bool BikeConfig_LoadedFromFlash(void) {
    return storedValid;
}

bool BikeConfig_SelectionSupportsPoll(void) {

    /* Unresolved, not unsupported. Whatever AUTO lands on decides, and until it
       does the honest answer is "as far as we know, yes". */
    if (selection == BIKE_AUTO) {
        return true;
    }

    const BikeDef_t *d = BikeConfig_GetDef(selection);
    return (d != NULL) && d->pollSupported;
}

void BikeConfig_OnRxFrame(uint32_t id, bool ext) {

    if (selection != BIKE_AUTO || autoMatch != NULL) {
        return;                    /* nothing to resolve */
    }

    for (uint32_t i = 0; i < BIKE_TABLE_COUNT; i++) {

        /* 0 is the "IDs unknown" sentinel and must never match, or an entry we
           have not characterised yet would claim the bus. */
        if (bikeTable[i].presenceId == 0u) {
            continue;
        }

        /*
         * ID and width together. Matching on the number alone is the bug this
         * whole field exists for: standard 0x23A and extended 0x23A are
         * different frames that compare equal as integers.
         */
        if (bikeTable[i].presenceId == id
         && bikeTable[i].broadcastExtended == ext) {

            autoMatch = &bikeTable[i];
            return;
        }
    }
}
