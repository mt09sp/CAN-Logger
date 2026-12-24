#ifndef BUTTONS_H
#define BUTTONS_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * Button detection layer.
 *
 * This module knows nothing about logging, modes or actions — it only
 * decides whether a clean press happened. Dispatch lives in appmode.c.
 *
 * Debounce scheme (no timers, nothing blocks):
 *
 *   ISR   - first falling edge latches 'pressed' and stamps 'press_time'.
 *           Further edges while already latched are ignored and, critically,
 *           must NOT restamp the time — that is what stops a bouncing
 *           switch pushing the settle window forward indefinitely.
 *
 *   Poll  - once BTN_SETTLE_MS has elapsed AND the pin reads released,
 *           the press is accepted, hold duration is recorded, and the
 *           latch is cleared. Holding the button simply delays acceptance,
 *           which is what makes long-press support fall out for free.
 *
 * Cost is roughly 100-200ns per button per poll, against f_sync() stalls
 * measured in tens of milliseconds. Poll it every main loop iteration.
 */

typedef enum {
	BTN_PB2 = 0,   /* S2 on the PCB - start / stop */
	BTN_PB3,       /* S3 on the PCB - marker / file rotate */
	BTN_COUNT
} ButtonId_t;

/*
 * Minimum time from first edge before a press can be accepted. Also the
 * window that swallows press bounce.
 *
 * THIS IS A FLOOR, NOT A DEBOUNCE REQUIREMENT. A press released after 80 ms
 * still waits here until the window expires, so this value alone sets how fast
 * the menu can be walked — together with the release lockout below it is the
 * full click cycle.
 *
 *   500 + 200 = 700 ms   ~1.4 clicks/sec   ~6 s to walk the 8-row bike menu
 *   450 + 180 = 630 ms   ~1.6 clicks/sec   ~5 s
 *
 * The values in use are the second row. They were tuned on hardware for
 * comfortable menu navigation; bounce itself has not been measured against
 * them.
 *
 * If it still feels slow, this is the number to change and there is a lot of
 * room in it — tactile switch bounce is typically 1-5 ms and rarely past 20 ms,
 * so even 450 is around 20x margin. Going materially faster means dropping
 * toward 200-250, which is a real change rather than a nudge and should be
 * checked for double-registers before it goes near the bike.
 */
#define BTN_SETTLE_MS            450u

/* After a release is accepted, new edges are ignored for this long so that
   release bounce cannot open a fresh press. */
#define BTN_RELEASE_DEBOUNCE_MS  180u

void Buttons_Init(void);

/* Call from HAL_GPIO_EXTI_Callback. Safe to call for any pin — non-button
   pins are ignored. */
void Buttons_IsrNotify(uint16_t GPIO_Pin);

/* Call once per main loop iteration. */
void Buttons_Poll(void);

/* Consumes a pending press. Returns true exactly once per accepted press.
   held_ms may be NULL if the hold duration isn't wanted. */
bool Buttons_TakeEvent(ButtonId_t id, uint32_t *held_ms);

/* How long the button has been held RIGHT NOW, in ms, or 0 if it is not
   down. For actions that should fire while the finger is still on the
   button — hold-to-rotate — rather than on release, so the screen can say
   "now" and the user can let go. Main loop only. The release that follows
   still produces a TakeEvent(); the caller is expected to swallow it. */
uint32_t Buttons_HeldMs(ButtonId_t id);

#endif
