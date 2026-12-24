// filter.c — frame filter and event mode. See filter.h.
#include "filter.h"
#include "canlog.h"
#include "canpoll.h"
#include "bikeconfig.h"
#include "w25qxx.h"
#include "fatfs.h"
#include "st7735.h"
#include "display.h"     /* ST7735_ORANGE */
#include <string.h>
#include <stdio.h>
#include <stddef.h>

/* ------------------------------------------------------------------ */
/* Stored form                                                         */
/* ------------------------------------------------------------------ */

#define FILTER_MAGIC    0x464C5431u     /* "FLT1" */
#define FILTER_LAYOUT   1u              /* bump on ANY change to FilterSlot_t */

/* Bit 31 marks an extended ID. A std ID is <= 0x7FF and an ext ID <= 0x1FFFFFFF,
   so bit 31 is free in both — and standard 0x23A and extended 0x23A, which
   compare equal as plain numbers, stay different keys. */
#define KEY_EXT         0x80000000u
#define KEY_ID_MASK     0x1FFFFFFFu

/* reserved[0] on a frame emitted late from the rate-limit latch. */
#define REC_FLAG_LATCHED  0x01u

typedef struct {
    uint32_t key;
    uint8_t  mask[8];
    uint8_t  value[8];
} FilterTrig_t;

/*
 * One profile's filter, exactly as it sits in its flash sector and as the ISR
 * uses it. Zero-filled before being populated so padding is deterministic and
 * the checksum is stable across a write and a read-back.
 */
typedef struct {
    uint32_t     magic;
    uint16_t     layout;
    uint8_t      bikeId;        /* which profile this slot belongs to */
    uint8_t      savedOn;       /* persistent on/off                        */
    uint8_t      filterId;
    uint8_t      mfgId;
    uint16_t     modelId;
    char         name[FILTER_NAME_MAX + 1u];
    char         mfgName[FILTER_LINE_CHARS + 1u];
    char         modelName[FILTER_LINE_CHARS + 1u];
    uint16_t     periodMs;
    uint16_t     windowMs;
    uint8_t      nDrop;
    uint8_t      nRate;
    uint8_t      nTrig;
    uint8_t      spare;
    uint32_t     drop[FILTER_MAX_DROP];
    uint32_t     rate[FILTER_MAX_RATE];
    FilterTrig_t trig[FILTER_MAX_TRIG];
    uint32_t     checksum;
} FilterSlot_t;

_Static_assert(sizeof(FilterSlot_t) <= FILTER_FLASH_STRIDE,
               "a filter slot must fit its own flash sector");

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

static bool                inited  = false;
static const SystemMode_t *sysMode = NULL;

/*
 * Four slot-sized buffers, each with one job:
 *   active   what the ISR and tick read. Only rewritten with interrupts masked.
 *   staging  the effective profile's slot as last read from flash.
 *   loadBuf  output of a menu load / toggle, before it is written to flash.
 *   scratch  the section the parser is currently accumulating.
 * Keeping them apart is what stops a failed parse corrupting the slot in use.
 */
static FilterSlot_t active;
static FilterSlot_t staging;
static FilterSlot_t loadBuf;
static FilterSlot_t scratch;

static volatile bool activeOn = false;

/* Rate-limit latch, index-aligned with active.rate[]. */
typedef struct {
    uint64_t ts;
    uint8_t  dlc;
    uint8_t  fresh;     /* arrived since last emission */
    uint8_t  data[8];
} Latch_t;

static Latch_t  latch[FILTER_MAX_RATE];
static uint64_t nextPeriodUs = 0;

/* Event window. ISR opens/extends, tick closes. */
static bool     winOpen  = false;
static uint64_t winStart = 0;
static uint64_t winEnd   = 0;
static uint16_t winExt   = 0;

/* Counters: ISR writes, main loop reads (aligned u32 reads are atomic). */
static volatile uint32_t dropCount[FILTER_MAX_DROP];
static volatile uint32_t rateOver[FILTER_MAX_RATE];
static uint32_t          dropSent[FILTER_MAX_DROP];
static uint32_t          rateSent[FILTER_MAX_RATE];

/* What is applied, and why. */
typedef enum { TEMP_NONE = 0, TEMP_OFF, TEMP_ON } TempOverride_t;

static uint8_t        loadedBike   = 0;      /* staging belongs to this one */
static bool           slotValid    = false;
static bool           appliedOn    = false;
static uint8_t        appliedReason = 0;
static bool           forceRefresh = true;
static TempOverride_t temp         = TEMP_NONE;

/* Rule-table spool into the current file. */
typedef enum { SP_IDLE = 0, SP_PARAMS, SP_DROP, SP_RATE, SP_TRIG, SP_BYTES } Spool_t;
static Spool_t spool    = SP_IDLE;
static uint8_t spoolIdx = 0;
#define SPOOL_PER_PASS  4u

/* Periodic counts. */
#define COUNT_PERIOD_MS 60000u
static uint32_t lastCountMs = 0;
static bool     counting    = false;
static uint8_t  countIdx    = 0;

/* Menu pick list. */
static uint8_t listCount = 0;
static uint8_t listId[FILTER_MAX_LIST];
static char    listLabel[FILTER_MAX_LIST][16];

/* Errors. */
static char     lastErr[18] = "";
static uint16_t errLine = 0;
static uint8_t  errCode = 0;

/* ------------------------------------------------------------------ */
/* Small helpers                                                       */
/* ------------------------------------------------------------------ */

static void Put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

static void Put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;
}

static uint32_t SlotChecksum(const FilterSlot_t *s) {
    /* FNV-1a over everything before the checksum field. A guard against a
       half-written or erased sector, not against tampering. */
    const uint8_t *p = (const uint8_t *)s;
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < offsetof(FilterSlot_t, checksum); i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static bool IsCanProfile(uint8_t bike) {
    return bike >= (uint8_t)BIKE_YAMAHA && bike <= (uint8_t)BIKE_GENERIC_OBD_29;
}

static uint32_t SlotAddr(uint8_t bike) {
    return FILTER_FLASH_BASE + (uint32_t)(bike - (uint8_t)BIKE_YAMAHA) * FILTER_FLASH_STRIDE;
}

/* Diagnostic traffic and our own synthetic records are never filterable. */
static bool IsProtected(uint32_t key) {
    const bool     ext = (key & KEY_EXT) != 0u;
    const uint32_t id  = key & KEY_ID_MASK;

    if (id >= 0x7FBu && id <= 0x7FFu)                       return true;
    if (!ext && (id == 0x7DFu || (id >= 0x7E0u && id <= 0x7EFu))) return true;
    if (ext && id >= 0x18DA0000u && id <= 0x18DBFFFFu)       return true;
    return false;
}

/* ------------------------------------------------------------------ */
/* Flash slots                                                         */
/* ------------------------------------------------------------------ */

static bool SlotLooksValid(const FilterSlot_t *s, uint8_t bike) {
    if (s->magic != FILTER_MAGIC)        return false;
    if (s->layout != FILTER_LAYOUT)      return false;
    if (s->bikeId != bike)               return false;
    if (s->checksum != SlotChecksum(s))  return false;
    if (s->nDrop > FILTER_MAX_DROP || s->nRate > FILTER_MAX_RATE
     || s->nTrig > FILTER_MAX_TRIG)      return false;
    if (s->name[FILTER_NAME_MAX] != '\0') return false;
    return true;
}

static bool ReadSlot(uint8_t bike, FilterSlot_t *out) {
    if (!IsCanProfile(bike)) return false;
    W25QXX_ReadBytes(SlotAddr(bike), (uint8_t *)out, sizeof(*out));
    return SlotLooksValid(out, bike);
}

/* Erase the profile's own sector and write it. Only that profile is touched.
   Verified by reading back. */
static bool WriteSlot(uint8_t bike, FilterSlot_t *s) {
    s->magic    = FILTER_MAGIC;
    s->layout   = FILTER_LAYOUT;
    s->bikeId   = bike;
    s->checksum = SlotChecksum(s);

    W25QXX_EraseSector(SlotAddr(bike));
    W25QXX_WriteBuffer(SlotAddr(bike), (const uint8_t *)s, sizeof(*s));

    return ReadSlot(bike, &scratch) && (memcmp(&scratch, s, sizeof(*s)) == 0);
}

/* ------------------------------------------------------------------ */
/* Records into the log                                                */
/* ------------------------------------------------------------------ */

/* Latched frames out, oldest-captured first is not guaranteed — each carries
   its own original timestamp. Caller holds the ISR-equivalent context. */
static void FlushLatchesLocked(void) {
    uint8_t res[12] = { 0 };
    res[0] = REC_FLAG_LATCHED;

    for (uint8_t i = 0; i < active.nRate; i++) {
        if (latch[i].fresh) {
            const uint32_t k = active.rate[i];
            CANLog_EmitRecordAt(latch[i].ts, k & KEY_ID_MASK, (k & KEY_EXT) != 0u,
                                latch[i].dlc, latch[i].data, res);
            latch[i].fresh = 0;
        }
    }
}

static void EmitEvEnd(void) {
    uint8_t p[6];
    uint64_t durMs = (winEnd - winStart) / 1000u;
    Put16(&p[0], winExt);
    Put32(&p[2], (durMs > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (uint32_t)durMs);
    CANPoll_EmitEvent(FILTER_EV_EVEND, p, 6);
}

static void EmitState(void) {
    if (appliedOn) {
        uint8_t p[6];
        p[0] = active.filterId;
        p[1] = active.mfgId;
        Put16(&p[2], active.modelId);
        p[4] = active.bikeId;
        p[5] = (uint8_t)((active.savedOn ? 0x01u : 0u) | (temp != TEMP_NONE ? 0x02u : 0u));
        CANPoll_EmitEvent(FILTER_EV_ACTIVE, p, 6);
    } else {
        uint8_t p[2];
        p[0] = appliedReason;
        p[1] = slotValid ? staging.filterId : 0u;
        CANPoll_EmitEvent(FILTER_EV_INACTIVE, p, 2);
    }
}

static void StartSpool(void) {
    spool    = SP_PARAMS;
    spoolIdx = 0;
}

/* A few rule records per main-loop pass, so a new file never takes the whole
   table as one burst. */
static void ServiceSpool(void) {

    for (uint8_t n = 0; n < SPOOL_PER_PASS && spool != SP_IDLE; n++) {

        uint8_t p[7];

        switch (spool) {

        case SP_PARAMS:
            Put16(&p[0], active.periodMs);
            Put16(&p[2], active.windowMs);
            p[4] = active.nDrop; p[5] = active.nRate; p[6] = active.nTrig;
            CANPoll_EmitEvent(FILTER_EV_PARAMS, p, 7);
            spool = SP_DROP; spoolIdx = 0;
            break;

        case SP_DROP:
        case SP_RATE:
        case SP_TRIG: {
            const uint8_t  kind  = (spool == SP_DROP) ? 1u : (spool == SP_RATE) ? 2u : 3u;
            const uint8_t  count = (spool == SP_DROP) ? active.nDrop
                                 : (spool == SP_RATE) ? active.nRate : active.nTrig;
            if (spoolIdx >= count) {
                spool = (spool == SP_DROP) ? SP_RATE : (spool == SP_RATE) ? SP_TRIG : SP_BYTES;
                spoolIdx = 0;
                n--;            /* a phase change emitted nothing */
                break;
            }
            const uint32_t k = (spool == SP_DROP) ? active.drop[spoolIdx]
                             : (spool == SP_RATE) ? active.rate[spoolIdx]
                             : active.trig[spoolIdx].key;
            p[0] = kind;
            p[1] = spoolIdx;
            p[2] = (k & KEY_EXT) ? 1u : 0u;
            Put32(&p[3], k & KEY_ID_MASK);
            CANPoll_EmitEvent(FILTER_EV_RULE, p, 7);
            spoolIdx++;
            break;
        }

        case SP_BYTES: {
            /* Four records per trigger: mask lo/hi, value lo/hi. */
            const uint8_t t    = (uint8_t)(spoolIdx / 4u);
            const uint8_t part = (uint8_t)(spoolIdx % 4u);
            if (t >= active.nTrig) {
                spool = SP_IDLE;
                break;
            }
            const uint8_t *src = (part < 2u) ? active.trig[t].mask : active.trig[t].value;
            p[0] = t;
            p[1] = part;
            memcpy(&p[2], &src[(part & 1u) * 4u], 4);
            CANPoll_EmitEvent(FILTER_EV_TRIGBYTES, p, 6);
            spoolIdx++;
            break;
        }

        default:
            spool = SP_IDLE;
            break;
        }
    }
}

/* Per-rule cumulative counts, only for rules that changed, a few per pass. */
static void ServiceCounts(void) {

    const uint32_t now = HAL_GetTick();

    if (!counting) {
        if (!appliedOn || (now - lastCountMs) < COUNT_PERIOD_MS) {
            return;
        }
        lastCountMs = now;
        counting    = true;
        countIdx    = 0;
    }

    const uint8_t total = (uint8_t)(active.nDrop + active.nRate);

    for (uint8_t n = 0; n < SPOOL_PER_PASS && countIdx < total; countIdx++) {
        const bool    isDrop = countIdx < active.nDrop;
        const uint8_t i      = isDrop ? countIdx : (uint8_t)(countIdx - active.nDrop);
        const uint32_t c     = isDrop ? dropCount[i] : rateOver[i];
        uint32_t *sent       = isDrop ? &dropSent[i] : &rateSent[i];

        if (c != *sent) {
            uint8_t p[6];
            p[0] = isDrop ? 1u : 2u;
            p[1] = i;
            Put32(&p[2], c);
            CANPoll_EmitEvent(FILTER_EV_COUNT, p, 6);
            *sent = c;
            n++;
        }
    }

    if (countIdx >= total) {
        counting = false;
    }
}

/* ------------------------------------------------------------------ */
/* Applying a state                                                    */
/* ------------------------------------------------------------------ */

/* Swap what the ISR sees. Everything held for the OLD filter is written out
   first — its latched frames and an open window — so nothing captured under it
   is lost or mislabelled. */
static void Apply(bool on) {

    const uint32_t pm = __get_PRIMASK();
    __disable_irq();

    if (activeOn) {
        FlushLatchesLocked();
        if (winOpen) {
            winOpen = false;
            EmitEvEnd();
        }
    }

    if (on) {
        memcpy(&active, &staging, sizeof(active));
    }

    memset(latch, 0, sizeof(latch));
    for (uint8_t i = 0; i < FILTER_MAX_DROP; i++) { dropCount[i] = 0; dropSent[i] = 0; }
    for (uint8_t i = 0; i < FILTER_MAX_RATE; i++) { rateOver[i] = 0;  rateSent[i] = 0; }
    winOpen      = false;
    nextPeriodUs = CANLog_TimestampUs() + (uint64_t)active.periodMs * 1000u;
    activeOn     = on;

    __set_PRIMASK(pm);

    /* Whatever was being written out described the previous filter. A new one
       restarts the spool in Refresh(); switching off just stops it. */
    spool    = SP_IDLE;
    counting = false;
}

/* Work out what should be in force, and change it if it isn't. emit = record
   the change into the log (false only at init, before any file is open). */
static void Refresh(bool emit) {

    uint8_t reason = 0;
    uint8_t bike   = 0;

    /* The bike is looked up even in silent mode, so the menu can still show
       and toggle that profile's slot — silent only stops it being APPLIED. */
    const BikeDef_t *d = BikeConfig_GetEffective();
    if (d == NULL) {
        reason = FILTER_OFF_UNRESOLVED;
    } else {
        bike = (uint8_t)d->id;
        if (!IsCanProfile(bike)) {
            reason = FILTER_OFF_NOT_CAN;
            bike   = 0;
        }
    }

    if (!sysMode->can_active) {
        reason = FILTER_OFF_SILENT;     /* outranks everything else */
    }

    bool slotChanged = false;

    if (bike != loadedBike || forceRefresh) {
        if (bike != loadedBike) {
            temp = TEMP_NONE;       /* an override belongs to the bike it was set on */
        }
        loadedBike   = bike;
        slotValid    = (bike != 0u) && ReadSlot(bike, &staging);
        forceRefresh = false;
        slotChanged  = true;
    }

    bool on = false;

    if (reason == 0u) {
        if (!slotValid) {
            reason = FILTER_OFF_NONE;
        } else {
            on = (staging.savedOn != 0u);
            if (temp == TEMP_OFF) on = false;
            if (temp == TEMP_ON)  on = true;
            if (!on) {
                reason = (temp == TEMP_OFF) ? FILTER_OFF_TEMP : FILTER_OFF_DISABLED;
            }
        }
    }

    if (on != appliedOn || reason != appliedReason || (slotChanged && on)) {
        Apply(on);
        appliedOn     = on;
        appliedReason = reason;
        if (emit) {
            EmitState();
            if (on) {
                StartSpool();
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Lifecycle                                                           */
/* ------------------------------------------------------------------ */

void Filter_Init(const SystemMode_t *mode) {
    sysMode      = mode;
    inited       = true;
    forceRefresh = true;
    lastCountMs  = HAL_GetTick();
    Refresh(false);
}

void Filter_Service(void) {
    if (!inited) return;
    Refresh(true);
    ServiceSpool();
    ServiceCounts();
}

void Filter_OnFileOpened(void) {
    if (!inited) return;
    EmitState();
    if (appliedOn) {
        StartSpool();
    }
}

void Filter_FlushLatches(void) {
    if (!inited || !activeOn) return;
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    FlushLatchesLocked();
    __set_PRIMASK(pm);
}

/* ------------------------------------------------------------------ */
/* Hot path                                                            */
/* ------------------------------------------------------------------ */

bool Filter_OnRxFrame(uint32_t id, bool ext, uint8_t dlc,
                      const uint8_t *data, uint64_t nowUs) {

    if (!activeOn) {
        return true;
    }

    const uint32_t key = id | (ext ? KEY_EXT : 0u);

    /* Triggers first, before any filtering. */
    for (uint8_t t = 0; t < active.nTrig; t++) {
        if (active.trig[t].key != key) {
            continue;
        }
        bool match = true;
        for (uint8_t b = 0; b < 8u; b++) {
            const uint8_t v = (b < dlc) ? data[b] : 0u;   /* past DLC compares as 0 */
            if ((v & active.trig[t].mask[b]) != (active.trig[t].value[b] & active.trig[t].mask[b])) {
                match = false;
                break;
            }
        }
        if (!match) {
            continue;
        }

        if (!winOpen) {
            /* The latch is the "before" picture: flush it, then open. */
            FlushLatchesLocked();
            winOpen  = true;
            winStart = nowUs;
            winExt   = 0;

            uint8_t p[6];
            p[0] = t;
            p[1] = ext ? 1u : 0u;
            Put32(&p[2], id);
            CANPoll_EmitEvent(FILTER_EV_EVSTART, p, 6);
        } else if (winExt < 0xFFFFu) {
            winExt++;
        }
        winEnd = nowUs + (uint64_t)active.windowMs * 1000u;
        break;
    }

    if (winOpen && nowUs < winEnd) {
        return true;        /* inside the window, everything is logged */
    }

    for (uint8_t i = 0; i < active.nDrop; i++) {
        if (active.drop[i] == key) {
            dropCount[i]++;
            return false;
        }
    }

    for (uint8_t i = 0; i < active.nRate; i++) {
        if (active.rate[i] == key) {
            if (latch[i].fresh) {
                rateOver[i]++;      /* the previous one never made it out */
            }
            latch[i].ts    = nowUs;
            latch[i].dlc   = dlc;
            memcpy(latch[i].data, data, 8);
            latch[i].fresh = 1;
            return false;
        }
    }

    return true;
}

void Filter_Tick(void) {

    if (!inited || !activeOn) {
        return;
    }

    const uint64_t now = CANLog_TimestampUs();

    if (winOpen && now >= winEnd) {
        winOpen = false;
        EmitEvEnd();
    }

    if (!winOpen && active.nRate > 0u && now >= nextPeriodUs) {
        FlushLatchesLocked();
        nextPeriodUs = now + (uint64_t)active.periodMs * 1000u;
    }
}

/* ------------------------------------------------------------------ */
/* Screen                                                              */
/* ------------------------------------------------------------------ */

const char *Filter_StatusText(uint16_t *colour) {
    static char s[18];

    if (!inited) {
        s[0] = '\0';
        return s;
    }

    *colour = ST7735_WHITE;

    if (appliedOn) {
        snprintf(s, sizeof(s), "Filter %02X on%s", active.filterId,
                 (temp != TEMP_NONE) ? "(t)" : "");
        *colour = ST7735_GREEN;
    } else {
        switch (appliedReason) {
        case FILTER_OFF_SILENT:     snprintf(s, sizeof(s), "Filter: silent");   break;
        case FILTER_OFF_UNRESOLVED: snprintf(s, sizeof(s), "Filter: no bike");  break;
        case FILTER_OFF_NONE:       snprintf(s, sizeof(s), "Filter: none");     break;
        case FILTER_OFF_TEMP:
            snprintf(s, sizeof(s), "Filter %02X off(t)", staging.filterId);
            *colour = ST7735_ORANGE;
            break;
        default:
            snprintf(s, sizeof(s), "Filter %02X off", staging.filterId);
            break;
        }
    }
    return s;
}

const char *Filter_ContextText(void) {
    static char s[18];

    if (!inited) {
        snprintf(s, sizeof(s), "K-line: n/a");
    } else if (loadedBike == 0u) {
        snprintf(s, sizeof(s), "No bike yet");
    } else if (!slotValid) {
        snprintf(s, sizeof(s), "%s: none", BikeConfig_GetName((BikeId_t)loadedBike));
    } else {
        snprintf(s, sizeof(s), "%02X %s %s", staging.filterId,
                 appliedOn ? "on" : "off", BikeConfig_GetName((BikeId_t)loadedBike));
    }
    return s;
}

/* ------------------------------------------------------------------ */
/* Parser — FILTER.CFG format v1                                       */
/* ------------------------------------------------------------------ */

#define CFG_NAME        "FILTER.CFG"
#define CFG_MAX_BYTES   16384u
#define CFG_LINE_MAX    80u

/* LOADED [6] error codes. */
enum {
    E_NONE = 0, E_OPEN, E_SIZE, E_READ, E_LONG, E_ASCII, E_FORMAT, E_KEYWORD,
    E_SECTION, E_DUPID, E_TOOMANY, E_HEX, E_DEC, E_RANGE, E_STRING, E_BYTES,
    E_WIDTH, E_ONCE, E_MISSING, E_DISPLAY, E_NEEDPERIOD, E_NEEDWINDOW,
    E_PROTECTED, E_OVERLAP, E_LIMIT, E_TRAILING, E_NOSECTION, E_IDGONE,
    E_NOTCAN, E_FLASH
};

static void SetErr(uint16_t line, uint8_t code, const char *msg) {
    errLine = line;
    errCode = code;
    if (line > 0u) {
        snprintf(lastErr, sizeof(lastErr), "L%u %s", (unsigned)line, msg);
    } else {
        snprintf(lastErr, sizeof(lastErr), "%s", msg);
    }
}

const char *Filter_LastError(void) { return lastErr; }

static char Lower(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static bool IEq(const char *a, const char *b) {
    while (*a && *b) {
        if (Lower(*a) != Lower(*b)) return false;
        a++; b++;
    }
    return *a == *b;
}

static char *SkipWs(char *p) {
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

/* Next whitespace-delimited word. Empty or overlong = false. */
static bool Word(char **pp, char *out, size_t cap) {
    char *p = SkipWs(*pp);
    size_t n = 0;
    while (*p && *p != ' ' && *p != '\t') {
        if (n + 1u >= cap) return false;
        out[n++] = *p++;
    }
    out[n] = '\0';
    *pp = p;
    return n > 0u;
}

/* "quoted string", 1..maxLen printable chars, no embedded quote. */
static bool QString(char **pp, char *out, size_t maxLen) {
    char *p = SkipWs(*pp);
    if (*p != '"') return false;
    p++;
    size_t n = 0;
    while (*p && *p != '"') {
        if (n >= maxLen) return false;
        out[n++] = *p++;
    }
    if (*p != '"' || n == 0u) return false;
    out[n] = '\0';
    *pp = p + 1;
    return true;
}

static bool AtEnd(char *p) {
    return *SkipWs(p) == '\0';
}

static int HexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    c = Lower(c);
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* 0x-prefixed, 1..8 digits, <= max. */
static bool ParseHex(const char *w, uint32_t max, uint32_t *v) {
    if (w[0] != '0' || Lower(w[1]) != 'x') return false;
    w += 2;
    uint32_t acc = 0;
    size_t n = 0;
    while (*w) {
        int h = HexVal(*w++);
        if (h < 0 || ++n > 8u) return false;
        acc = (acc << 4) | (uint32_t)h;
    }
    if (n == 0u || acc > max) return false;
    *v = acc;
    return true;
}

static bool ParseDec(const char *w, uint32_t min, uint32_t max, uint32_t *v) {
    uint32_t acc = 0;
    size_t n = 0;
    while (*w) {
        if (*w < '0' || *w > '9' || ++n > 5u) return false;
        acc = acc * 10u + (uint32_t)(*w++ - '0');
    }
    if (n == 0u || acc < min || acc > max) return false;
    *v = acc;
    return true;
}

static bool ParseBytes8(const char *w, uint8_t out[8]) {
    if (strlen(w) != 16u) return false;
    for (size_t i = 0; i < 8u; i++) {
        int hi = HexVal(w[2u * i]), lo = HexVal(w[2u * i + 1u]);
        if (hi < 0 || lo < 0) return false;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

/* "std"/"ext" then an ID in range for that width -> key. */
static bool ParseWidthId(char **pp, uint32_t *key, uint16_t line) {
    char w[12];
    if (!Word(pp, w, sizeof(w))) { SetErr(line, E_WIDTH, "need std/ext"); return false; }
    bool ext;
    if (IEq(w, "std"))      ext = false;
    else if (IEq(w, "ext")) ext = true;
    else { SetErr(line, E_WIDTH, "need std/ext"); return false; }

    uint32_t id;
    if (!Word(pp, w, sizeof(w)) || !ParseHex(w, ext ? 0x1FFFFFFFu : 0x7FFu, &id)) {
        SetErr(line, E_HEX, "bad ID");
        return false;
    }
    *key = id | (ext ? KEY_EXT : 0u);
    return true;
}

/* Add once; a repeat collapses (format §8). false = full. */
static bool AddKey(uint32_t *arr, uint8_t *n, uint8_t max, uint32_t key) {
    for (uint8_t i = 0; i < *n; i++) {
        if (arr[i] == key) return true;
    }
    if (*n >= max) return false;
    arr[(*n)++] = key;
    return true;
}

/* Section bookkeeping. */
#define HAVE_NAME    0x01u
#define HAVE_MFG     0x02u
#define HAVE_MODEL   0x04u
#define HAVE_PERIOD  0x08u
#define HAVE_WINDOW  0x10u

typedef struct {
    bool          inSection;
    uint8_t       have;
    uint16_t      headerLine;
    uint8_t       wantId;
    bool          found;
    FilterSlot_t *out;
} ParseCtx_t;

static bool FinishSection(ParseCtx_t *c) {

    if (!c->inSection) return true;

    const uint16_t L = c->headerLine;
    const uint8_t need = HAVE_NAME | HAVE_MFG | HAVE_MODEL;

    if ((c->have & need) != need)                         { SetErr(L, E_MISSING, "need name/mfg/mdl"); return false; }
    if (scratch.nRate > 0u && !(c->have & HAVE_PERIOD))   { SetErr(L, E_NEEDPERIOD, "rate w/o period"); return false; }
    if (scratch.nTrig > 0u && !(c->have & HAVE_WINDOW))   { SetErr(L, E_NEEDWINDOW, "trig w/o window"); return false; }

    if (strlen(scratch.mfgName) + 1u + strlen(scratch.modelName) > FILTER_LINE_CHARS) {
        SetErr(L, E_DISPLAY, "mfg+model >17");
        return false;
    }

    for (uint8_t i = 0; i < scratch.nDrop; i++) {
        for (uint8_t j = 0; j < scratch.nRate; j++) {
            if (scratch.drop[i] == scratch.rate[j]) { SetErr(L, E_OVERLAP, "drop+rate same"); return false; }
        }
    }

    if (listCount < FILTER_MAX_LIST) {
        listId[listCount] = scratch.filterId;
        snprintf(listLabel[listCount], sizeof(listLabel[0]), "%.15s", scratch.name);
        listCount++;
    }

    if (scratch.filterId == c->wantId && c->out != NULL) {
        memcpy(c->out, &scratch, sizeof(*c->out));
        c->found = true;
    }

    c->inSection = false;
    return true;
}

static bool ParseLine(ParseCtx_t *c, char *p, uint16_t L, bool *seenFormat) {

    char w[24];
    p = SkipWs(p);
    if (*p == '\0') return true;

    if (!*seenFormat) {
        uint32_t v;
        if (!Word(&p, w, sizeof(w)) || !IEq(w, "format")
         || !Word(&p, w, sizeof(w)) || !ParseDec(w, 1, 1, &v) || !AtEnd(p)) {
            SetErr(L, E_FORMAT, "need format 1");
            return false;
        }
        *seenFormat = true;
        return true;
    }

    /* [filter 0xNN] */
    if (*p == '[') {
        if (!FinishSection(c)) return false;

        char *q = strchr(p, ']');
        if (q == NULL || !AtEnd(q + 1)) { SetErr(L, E_SECTION, "bad [filter]"); return false; }
        *q = '\0';
        p++;

        uint32_t id;
        if (!Word(&p, w, sizeof(w)) || !IEq(w, "filter")
         || !Word(&p, w, sizeof(w)) || !ParseHex(w, 0xFEu, &id) || id == 0u || !AtEnd(p)) {
            SetErr(L, E_SECTION, "bad [filter]");
            return false;
        }
        for (uint8_t i = 0; i < listCount; i++) {
            if (listId[i] == (uint8_t)id) { SetErr(L, E_DUPID, "dup filter ID"); return false; }
        }
        if (listCount >= FILTER_MAX_LIST) { SetErr(L, E_TOOMANY, ">32 filters"); return false; }

        memset(&scratch, 0, sizeof(scratch));
        scratch.filterId = (uint8_t)id;
        c->inSection  = true;
        c->have       = 0;
        c->headerLine = L;
        return true;
    }

    if (!c->inSection) { SetErr(L, E_NOSECTION, "outside section"); return false; }

    if (!Word(&p, w, sizeof(w))) { SetErr(L, E_KEYWORD, "keyword?"); return false; }

    uint32_t v;

    if (IEq(w, "name")) {
        if (c->have & HAVE_NAME) { SetErr(L, E_ONCE, "name twice"); return false; }
        if (!QString(&p, scratch.name, FILTER_NAME_MAX) || !AtEnd(p)) { SetErr(L, E_STRING, "bad name"); return false; }
        c->have |= HAVE_NAME;
    }
    else if (IEq(w, "mfg") || IEq(w, "model")) {
        const bool isMfg = IEq(w, "mfg");
        if (c->have & (isMfg ? HAVE_MFG : HAVE_MODEL)) { SetErr(L, E_ONCE, isMfg ? "mfg twice" : "model twice"); return false; }
        if (!Word(&p, w, sizeof(w)) || !ParseHex(w, isMfg ? 0xFFu : 0xFFFFu, &v) || v == 0u) {
            SetErr(L, E_HEX, isMfg ? "bad mfg id" : "bad model id");
            return false;
        }
        if (!QString(&p, isMfg ? scratch.mfgName : scratch.modelName, FILTER_LINE_CHARS - 2u) || !AtEnd(p)) {
            SetErr(L, E_STRING, "bad display");
            return false;
        }
        if (isMfg) { scratch.mfgId = (uint8_t)v;    c->have |= HAVE_MFG; }
        else       { scratch.modelId = (uint16_t)v; c->have |= HAVE_MODEL; }
    }
    else if (IEq(w, "drop") || IEq(w, "rate")) {
        const bool isDrop = IEq(w, "drop");
        uint32_t key;
        if (!ParseWidthId(&p, &key, L)) return false;
        if (!AtEnd(p)) { SetErr(L, E_TRAILING, "extra text"); return false; }
        if (IsProtected(key)) { SetErr(L, E_PROTECTED, "protected ID"); return false; }
        bool ok = isDrop ? AddKey(scratch.drop, &scratch.nDrop, FILTER_MAX_DROP, key)
                         : AddKey(scratch.rate, &scratch.nRate, FILTER_MAX_RATE, key);
        if (!ok) { SetErr(L, E_LIMIT, isDrop ? ">64 drops" : ">32 rates"); return false; }
    }
    else if (IEq(w, "period") || IEq(w, "window")) {
        const bool isPeriod = IEq(w, "period");
        const uint8_t bit   = isPeriod ? HAVE_PERIOD : HAVE_WINDOW;
        if (c->have & bit) { SetErr(L, E_ONCE, isPeriod ? "period twice" : "window twice"); return false; }
        if (!Word(&p, w, sizeof(w)) || !ParseDec(w, isPeriod ? 10u : 100u, 60000u, &v) || !AtEnd(p)) {
            SetErr(L, E_DEC, isPeriod ? "bad period" : "bad window");
            return false;
        }
        if (isPeriod) scratch.periodMs = (uint16_t)v; else scratch.windowMs = (uint16_t)v;
        c->have |= bit;
    }
    else if (IEq(w, "trigger")) {
        uint32_t key;
        if (!ParseWidthId(&p, &key, L)) return false;
        if (scratch.nTrig >= FILTER_MAX_TRIG) { SetErr(L, E_LIMIT, ">8 triggers"); return false; }
        FilterTrig_t *t = &scratch.trig[scratch.nTrig];
        char b[20];
        if (!Word(&p, b, sizeof(b)) || !ParseBytes8(b, t->mask)
         || !Word(&p, b, sizeof(b)) || !ParseBytes8(b, t->value) || !AtEnd(p)) {
            SetErr(L, E_BYTES, "bad mask/value");
            return false;
        }
        t->key = key;
        scratch.nTrig++;
    }
    else {
        SetErr(L, E_KEYWORD, "unknown keyword");
        return false;
    }

    return true;
}

/*
 * Read and FULLY validate the file — every section, not just the wanted one —
 * so a broken file is caught whichever filter is picked. Rebuilds the pick
 * list. If wantId is found its section is copied to out. All-or-nothing:
 * nothing outside this function changes unless the whole file is good.
 */
static bool ParseFile(uint8_t wantId, FilterSlot_t *out, bool *found) {

    static FIL fil;
    static char line[CFG_LINE_MAX + 16u];

    listCount = 0;
    *found    = false;
    lastErr[0] = '\0';
    errLine = 0;
    errCode = 0;

    if (f_open(&fil, CFG_NAME, FA_READ) != FR_OK) {
        SetErr(0, E_OPEN, "No FILTER.CFG");
        return false;
    }

    bool ok = true;

    if (f_size(&fil) > CFG_MAX_BYTES) {
        SetErr(0, E_SIZE, "file > 16KB");
        ok = false;
    }

    ParseCtx_t c = { false, 0, 0, wantId, false, out };
    bool     seenFormat = false;
    uint16_t L = 0;

    while (ok && f_gets(line, sizeof(line), &fil) != NULL) {
        L++;
        size_t n = strlen(line);

        if (n > 0u && line[n - 1u] == '\n') {
            line[--n] = '\0';
        } else if (!f_eof(&fil)) {
            SetErr(L, E_LONG, "line too long");
            ok = false;
            break;
        }
        if (n > 0u && line[n - 1u] == '\r') {
            line[--n] = '\0';
        }
        if (n > CFG_LINE_MAX) {
            SetErr(L, E_LONG, "line too long");
            ok = false;
            break;
        }

        /* ASCII check, and strip a comment that is outside a string. */
        bool inStr = false;
        for (size_t i = 0; i < n; i++) {
            const unsigned char ch = (unsigned char)line[i];
            if ((ch < 0x20u && ch != '\t') || ch > 0x7Eu) {
                SetErr(L, E_ASCII, "non-ASCII");
                ok = false;
                break;
            }
            if (ch == '"') inStr = !inStr;
            if (ch == '#' && !inStr) { line[i] = '\0'; break; }
        }
        if (!ok) break;

        ok = ParseLine(&c, line, L, &seenFormat);
    }

    if (ok && f_error(&fil)) { SetErr(L, E_READ, "read error"); ok = false; }
    if (ok && !seenFormat)   { SetErr(0, E_FORMAT, "need format 1"); ok = false; }
    if (ok)                  { ok = FinishSection(&c); }

    f_close(&fil);

    if (!ok) {
        listCount = 0;
        return false;
    }

    *found = c.found;
    return true;
}

/* ------------------------------------------------------------------ */
/* Menu actions                                                        */
/* ------------------------------------------------------------------ */

bool Filter_SelectionCanLoad(void) {
    return inited && IsCanProfile((uint8_t)BikeConfig_GetSelection());
}

int Filter_ScanFile(void) {
    bool found;
    if (!inited) { SetErr(0, E_NOTCAN, "K-line: n/a"); return -1; }
    return ParseFile(0xFFu, NULL, &found) ? (int)listCount : -1;
}

uint8_t     Filter_ListCount(void)         { return listCount; }
uint8_t     Filter_ListId(uint8_t i)       { return (i < listCount) ? listId[i] : 0u; }
const char *Filter_ListLabel(uint8_t i)    { return (i < listCount) ? listLabel[i] : ""; }

static void EmitLoaded(uint8_t filterId, uint8_t bike, bool ok) {
    uint8_t p[6];
    p[0] = filterId;
    p[1] = bike;
    p[2] = ok ? 0u : 1u;
    Put16(&p[3], errLine);
    p[5] = errCode;
    CANPoll_EmitEvent(FILTER_EV_LOADED, p, 6);
}

bool Filter_LoadById(uint8_t filterId) {

    const uint8_t bike = (uint8_t)BikeConfig_GetSelection();

    if (!Filter_SelectionCanLoad()) {
        SetErr(0, E_NOTCAN, "Pick bike first");
        return false;
    }

    /* Pass 2 re-reads and re-validates everything: the card may have been
       swapped since the list was built. */
    bool found;
    if (!ParseFile(filterId, &loadBuf, &found)) {
        EmitLoaded(filterId, bike, false);
        return false;
    }
    if (!found) {
        SetErr(0, E_IDGONE, "ID gone");
        EmitLoaded(filterId, bike, false);
        return false;
    }

    loadBuf.savedOn = 1u;

    if (!WriteSlot(bike, &loadBuf)) {
        SetErr(0, E_FLASH, "Flash write fail");
        EmitLoaded(filterId, bike, false);
        return false;
    }

    EmitLoaded(filterId, bike, true);
    forceRefresh = true;
    temp         = TEMP_NONE;
    Refresh(true);
    return true;
}

bool Filter_ToggleSaved(void) {
    if (!inited || loadedBike == 0u) { SetErr(0, E_NOTCAN, "No bike yet"); return false; }
    if (!slotValid)                  { SetErr(0, E_NONE, "No filter");      return false; }

    memcpy(&loadBuf, &staging, sizeof(loadBuf));
    loadBuf.savedOn = loadBuf.savedOn ? 0u : 1u;

    if (!WriteSlot(loadedBike, &loadBuf)) {
        SetErr(0, E_FLASH, "Flash write fail");
        return false;
    }

    temp         = TEMP_NONE;
    forceRefresh = true;
    Refresh(true);
    return true;
}

bool Filter_ToggleTemp(void) {
    if (!inited || loadedBike == 0u) { SetErr(0, E_NOTCAN, "No bike yet"); return false; }
    if (!slotValid)                  { SetErr(0, E_NONE, "No filter");      return false; }
    if (!sysMode->can_active)        { SetErr(0, E_NONE, "Silent mode");    return false; }

    const bool saved   = (staging.savedOn != 0u);
    const bool desired = !appliedOn;

    temp = (desired == saved) ? TEMP_NONE : (desired ? TEMP_ON : TEMP_OFF);
    Refresh(true);
    return true;
}

bool Filter_ClearSlot(void) {
    if (!inited || loadedBike == 0u) { SetErr(0, E_NOTCAN, "No bike yet"); return false; }

    W25QXX_EraseSector(SlotAddr(loadedBike));
    temp         = TEMP_NONE;
    forceRefresh = true;
    Refresh(true);
    return true;
}
