/* -----------------------------------------------------------------------------
 * buttons.h - the four keys on the OLED module, polled.
 *
 * WHY POLLING AND NOT EXTI
 * ------------------------
 * board_pins.h section 9 says it plainly: "every extra EXTI IRQ is another
 * chance to violate the priority rule".  A menu is a human-time interface: this
 * module is polled from the 50 ms display slot, so a press is recognised at
 * 50-100 ms, which is invisible to a person and costs no interrupt at all.
 *
 * The polling period IS the debounce window: contact bounce lasts well under
 * 10 ms, so requiring one identical sample on top of the previous one (>= 40 ms
 * of agreement) is more than enough and needs no timer.
 *
 * LOGICAL keys, not silk labels: PREV/NEXT change the selected value, SEL moves
 * to the next field, OK confirms (long OK cancels).  Which physical pad is which
 * is decided by BOARD_KEY_* in board_pins.h; the 'k' probe mode prints the raw
 * state of all four so the real order can be found without a meter.
 * -------------------------------------------------------------------------- */

#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdint.h>

typedef enum
{
  BTN_PREV = 0,   /* value -           */
  BTN_NEXT,       /* value +           */
  BTN_SEL,        /* next field        */
  BTN_OK,         /* confirm / cancel  */
  BTN_COUNT
} btn_id_t;

/* Events.  A short press produces DOWN at the moment it is accepted; holding it
 * past BUTTON_LONG_MS produces LONG once (no repeat). */
#define BTN_EV_DOWN   0U
#define BTN_EV_LONG   1U

#define BUTTON_STABLE_MS   40U    /* agreement needed before a state is taken */
#define BUTTON_LONG_MS    600U    /* hold time that counts as "long"          */
#define BUTTON_EVENT_DEPTH 8U

void buttons_init(void);

/* Sample all four keys.  Call at a fixed cadence (the display slot, 50 ms);
 * `now_ms` is HAL_GetTick(). */
void buttons_poll(uint32_t now_ms);

/* Take one event out of the queue.  Returns 1 if one was returned. */
uint8_t buttons_pop(btn_id_t *out_key, uint8_t *out_ev);

/* Debounced state: 1 while the key is down. */
uint8_t buttons_down(btn_id_t key);

/* Instantaneous state, for the probe mode: 1 = pressed.  No debounce. */
uint8_t buttons_raw(btn_id_t key);

/* Probe mode: print the raw state of all four keys on the console every time
 * buttons_probe_report() is called after PROBE_PERIOD_MS.  Exists so the wiring
 * can be identified by pressing each key instead of buzzing out a module that is
 * already screwed to the car. */
void buttons_set_probe(uint8_t on);
uint8_t buttons_get_probe(void);
void buttons_probe_report(uint32_t now_ms);

const char *buttons_key_name(btn_id_t key);

/* How many events were dropped because the queue was full (diagnostic). */
uint32_t buttons_dropped(void);

#endif /* BUTTONS_H */
