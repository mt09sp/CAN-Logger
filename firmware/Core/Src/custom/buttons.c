// buttons.c — detection only. No action logic lives here.
#include "buttons.h"

typedef struct {
	GPIO_TypeDef     *port;
	uint16_t          pin;

	volatile bool     pressed;       /* ISR sets, Poll clears */
	volatile uint32_t press_time;    /* stamped by ISR on the first edge only */
	volatile uint32_t release_time;  /* stamped by Poll when a release is seen */

	volatile bool     event;         /* Poll sets, TakeEvent clears */
	uint32_t          event_held_ms;
} ButtonState_t;

static ButtonState_t buttons[BTN_COUNT];

void Buttons_Init(void) {
	buttons[BTN_PB2].port = PB_2_GPIO_Port;
	buttons[BTN_PB2].pin  = PB_2_Pin;

	buttons[BTN_PB3].port = PB_3_GPIO_Port;
	buttons[BTN_PB3].pin  = PB_3_Pin;

	for (int i = 0; i < BTN_COUNT; i++) {
		buttons[i].pressed       = false;
		buttons[i].event         = false;
		buttons[i].press_time    = 0;
		buttons[i].release_time  = 0;
		buttons[i].event_held_ms = 0;
	}
}

void Buttons_IsrNotify(uint16_t GPIO_Pin) {
	// Never HAL_Delay(xxx) in here. Flag only — all timing decisions are
	// made in Buttons_Poll() from the main loop.

	uint32_t now = HAL_GetTick();

	for (int i = 0; i < BTN_COUNT; i++) {
		ButtonState_t *b = &buttons[i];

		if (b->pin != GPIO_Pin) continue;

		// Already latched: this edge is bounce. Return without touching
		// press_time — restamping here would let a bouncing contact hold
		// the settle window open forever.
		if (b->pressed) return;

		// A previous release bounces too, and the pin is falling-edge
		// triggered, so those bounces arrive here as fresh presses.
		// Ignore anything inside the release window.
		if ((now - b->release_time) < BTN_RELEASE_DEBOUNCE_MS) return;

		b->press_time = now;
		b->pressed    = true;
		return;
	}
}

void Buttons_Poll(void) {
	uint32_t now = HAL_GetTick();

	for (int i = 0; i < BTN_COUNT; i++) {
		ButtonState_t *b = &buttons[i];

		if (!b->pressed) continue;

		// Subtract, never compare against an addition — HAL_GetTick() wraps
		// at 49.7 days and unsigned subtraction still yields the right delta.
		if ((now - b->press_time) < BTN_SETTLE_MS) continue;

		// Pins are pulled up, so LOW means still held. Waiting for a clean
		// release is what allows hold duration to be measured later.
		if (HAL_GPIO_ReadPin(b->port, b->pin) == GPIO_PIN_RESET) continue;

		b->event_held_ms = now - b->press_time;
		b->release_time  = now;
		b->event         = true;

		// Cleared last, on purpose: this is the write that reopens the ISR,
		// and release_time is already armed by the time it can fire.
		b->pressed       = false;
	}
}

uint32_t Buttons_HeldMs(ButtonId_t id) {
	if (id >= BTN_COUNT) return 0;

	ButtonState_t *b = &buttons[id];

	/* Latched by the ISR AND still physically low. The pin check is what
	   stops a bounce on release reading as a continuing hold. */
	if (!b->pressed) return 0;
	if (HAL_GPIO_ReadPin(b->port, b->pin) != GPIO_PIN_RESET) return 0;

	return HAL_GetTick() - b->press_time;
}

bool Buttons_TakeEvent(ButtonId_t id, uint32_t *held_ms) {
	if (id >= BTN_COUNT) return false;

	ButtonState_t *b = &buttons[id];

	if (!b->event) return false;

	if (held_ms) *held_ms = b->event_held_ms;
	b->event = false;
	return true;
}
