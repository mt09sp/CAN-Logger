#include "display.h"
#include "st7735.h"
#include "bikeconfig.h"
#include "main.h"        /* FW_VERSION_STRING — single version source */
#include "filter.h"      /* Filter_StatusText */
#include "fonts.h"
#include <stdio.h>

void Display_ShowStartup(const SystemMode_t *mode, const char *filename)
{

    ST7735_Init();

    ST7735_FillScreen(ST7735_BLACK);

    ST7735_WriteString(5, GetDisplayLine(0), "CAN-Logger V" FW_VERSION_STRING, Font_7x10, ST7735_WHITE, ST7735_BLACK);

    Display_Mode(mode);

    Display_FileName(filename);
}

void Display_ShowLogging(const SystemMode_t *mode, const char *filename)
{
    /*
     * Same screen as startup, minus ST7735_Init(). Used to restore the logging
     * view after the menu has repurposed the panel — re-initialising the
     * controller for a redraw costs time for nothing, and this runs on the way
     * back to capturing.
     */
    ST7735_FillScreen(ST7735_BLACK);

    ST7735_WriteString(5, GetDisplayLine(0), "CAN-Logger V" FW_VERSION_STRING, Font_7x10, ST7735_WHITE, ST7735_BLACK);

    Display_Mode(mode);

    Display_FileName(filename);
}

void Display_ShowUsbMode(void)
{
    ST7735_Init();

    ST7735_FillScreen(ST7735_BLACK);

    /*
     * Diagnostic-first layout. This screen has to be readable as a single
     * photograph after the fact, not watched live, so every line that isn't a
     * number is wasted space.
     *
     * Owned here:      0, 11
     * Owned by main.c: 2 card size, 3 sector probe, 5 R/W, 6 error breakdown,
     *                  7 total + USB state, 8 last card state
     */
    ST7735_WriteString(5, GetDisplayLine(0), "USB DRIVE MODE", Font_7x10, ST7735_CYAN, ST7735_BLACK);

    ST7735_WriteString(5, GetDisplayLine(11), "DIP3 off to log", Font_7x10, ST7735_WHITE, ST7735_BLACK);
}

void Display_FileName(const char *filename)
{
    ST7735_WriteString(5,  GetDisplayLine(4), "File:", Font_7x10, ST7735_YELLOW, ST7735_BLACK);
    ST7735_WriteString(5,  GetDisplayLine(5), filename, Font_7x10, ST7735_YELLOW, ST7735_BLACK);
}

/*
 * Write a line, blanking it first so a shorter string fully covers a longer
 * one underneath.
 *
 * ST7735_WriteString only paints the glyphs it is given — it does not clear the
 * rest of the row. Display_Mode() is called twice during boot, once before
 * the bike config is loaded and once after, so every line here can be
 * overwritten by something shorter.
 *
 * Without the blanking, "Auto ok" painted over "Auto init" reads "Auto okit",
 * with the tail of the old string left showing. Same trap for "CAN: ACTIVE"
 * being replaced by "CAN: SILENT".
 *
 * appmode.c has its own Line() doing exactly this for the same reason.
 */
static void ModeLine(uint8_t line, const char *msg, uint16_t colour)
{
    /* 17 blanks — the panel is 128px and Font_7x10 from x=5 gives 17 columns. */
    ST7735_WriteString(5, GetDisplayLine(line), "                 ",
                       Font_7x10, ST7735_BLACK, ST7735_BLACK);

    ST7735_WriteString(5, GetDisplayLine(line), msg, Font_7x10, colour, ST7735_BLACK);
}

void Display_Mode(const SystemMode_t *mode)
{
    char line[32];

    /*
     * ACTIVE is called out in red, and that isn't decoration.
     *
     * Silent means the peripheral cannot even ACK, so the logger is physically
     * incapable of affecting the bike. Active makes it a bus participant. The
     * difference matters enough that "which one am I in" should be answerable
     * from across the garage, not by reading a word.
     */
    const char *canText;
    uint16_t    canColour;

    /*
     * THIS LINE TRACKS DIP_1 AND NOTHING ELSE.
     *
     * It must not also read SILENT when the selected bike has no poll. "No
     * poll" does not mean "nothing is transmitted": the identification scan
     * runs on profiles that have no poll — Honda and both generics — and puts
     * a six-pass discovery matrix, 126 identifier reads per module and a
     * 256-address probe on the bus. Green here means "physically cannot
     * disturb the bike", and folding the poll into it would make that claim
     * false. It would also make DIP_1 up with a no-poll profile selected look
     * exactly like a failed DIP switch.
     *
     * Three independent things, kept separate:
     *
     *   silent / active   can the peripheral transmit or ACK      DIP_1
     *   poll              a repeating request during logging      profile
     *   diagnostic scan   one-shot, from the menu, stationary     profile
     *
     * The poll is the bike line below, greyed when the selection has none.
     * Polling is automatic on a Yamaha, so there is nothing here for a user to
     * set and nothing this line needs to say about it.
     */
    if (!mode->can_active) {
        canText   = "SILENT";
        canColour = ST7735_GREEN;
    } else {
        canText   = "ACTIVE";
        canColour = ST7735_RED;
    }

    snprintf(line, sizeof(line), "CAN: %s", canText);
    ModeLine(1, line, canColour);

    /* DIP_2. In K-line mode this whole screen is replaced by kline.c's own a
       moment later, so the line only ever reads OFF in practice — kept so the
       boot screen still states every switch. */
    snprintf(line, sizeof(line), "K-LINE: %s", mode->kline_mode ? "ON" : "OFF");
    ModeLine(2, line, mode->kline_mode ? ST7735_CYAN : ST7735_WHITE);

    /*
     * Which bike, on the line below, and it carries the poll on its own.
     *
     * Orange means "no poll DEFINED for this profile", and this is the only
     * place that fact appears. Orange does NOT mean the logger is quiet — the
     * identification scan transmits on these profiles — it means nothing is
     * sent during ordinary logging.
     *
     * Not a property of the bike. Only Yamaha is white because Yamaha's 0x21
     * is the only vehicle-specific request worked out so far, and the
     * identification scan exists precisely to work out more. A profile goes
     * white once its live-data identifiers are known — so this colour tracks
     * how far the reverse engineering has got, not what the vehicle is
     * capable of.
     */
    /*
     * No "Bike: " prefix — "Bike: Generic OBD 11" is 20 characters against 17
     * columns and would be silently truncated on the panel. The name alone is
     * unambiguous anyway.
     *
     * The tail is a load diagnostic: it says why the saved bike selection was
     * or was not accepted at boot. Four conditions have to pass; this names
     * the one that failed:
     *
     *   ok     loaded from flash — a saved selection survived the power cycle
     *   blank  0xFFFFFFFF, sector erased, nothing was ever written there
     *   magic  something is there, but it is not ours
     *   ver    written by a version we do not recognise
     *   csum   arrived intact-looking but the checksum disagrees
     *   range  a bike id outside the table
     *
     * "blank" versus anything else is the important split: it separates "the
     * write did not persist" from "it persisted and validation rejected it",
     * which a save that reports success cannot tell apart on its own.
     *
     * Longest is "Generic OBD 11 blank" at 20 characters against 17 columns, so
     * that one truncates — acceptable for a diagnostic that only matters while
     * a generic profile is not the one being saved.
     */
    snprintf(line, sizeof(line), "%s %s",
             BikeConfig_GetName(BikeConfig_GetSelection()),
             BikeConfig_LoadReject());

    ModeLine(3, line,
             BikeConfig_SelectionSupportsPoll() ? ST7735_WHITE : ST7735_ORANGE);

    /*
     * Frame filter state, line 8. Lines 4-5 are the filename, 6-7 the boot
     * flash/SD results, 9+ the logging state — 8 is free on both the boot and
     * the logging screen. Repainted every time the mode block is, i.e. on menu
     * exit, which is when a toggle could have changed it. Empty (not drawn) in
     * K-line mode.
     */
    {
        uint16_t fc = ST7735_WHITE;
        const char *ft = Filter_StatusText(&fc);
        if (ft[0] != '\0') {
            ModeLine(8, ft, fc);
        }
    }
}

uint8_t GetDisplayLine(uint8_t lineNum)
{
	uint8_t topPixel = 2 + (lineNum * 12);
	if(topPixel > 144)
	{
		topPixel = 144;
	}
	return topPixel;
}
