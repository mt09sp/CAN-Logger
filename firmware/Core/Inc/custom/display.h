#ifndef DISPLAY_H
#define DISPLAY_H

#include "modeconfig.h"
#include "st7735.h"

/* st7735.h has no orange. Defined here because it is a general-purpose colour
   for any state that is neither green nor red, and more than one screen
   module may want it. */
#define ST7735_ORANGE     ST7735_COLOR565(255, 165, 0)

void Display_ShowStartup(const SystemMode_t *mode, const char *filename);

/**
 * @brief Redraw the logging screen without re-initialising the controller.
 *
 * Restores the view after the menu has repurposed the panel. Separate from
 * Display_ShowStartup() only because that calls ST7735_Init(), which is wasted
 * time on the path back to capturing.
 */
void Display_ShowLogging(const SystemMode_t *mode, const char *filename);

/**
 * @brief Startup screen for USB mass-storage mode.
 *
 * A separate screen rather than a line bolted onto the logging one: USB mode
 * shares almost nothing with logging, so CAN mode, I2C state and the filename
 * are all meaningless here and only invite a misread.
 */
void Display_ShowUsbMode(void);
void Display_FileName(const char *filename);
void Display_Mode(const SystemMode_t *mode);

uint8_t GetDisplayLine(uint8_t);

#endif
