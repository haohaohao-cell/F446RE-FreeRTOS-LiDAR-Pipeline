/* -----------------------------------------------------------------------------
 * buttons.c - four polled keys with a tiny event queue.  See buttons.h.
 *
 * The only file that knows how a key is wired.  If the module turns out to be a
 * resistor ladder instead of four switches, this file changes and nothing above
 * it does - that is the whole reason the menu was written HAL-free.
 * -------------------------------------------------------------------------- */

#include "buttons.h"

#include "app.h"
#include "board_pins.h"
#include "main.h"

#include <string.h>

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
} button_pin_t;

/* Logical key -> physical pin.  Order is the menu's, not the silkscreen's;
 * swap these four lines if the probe shows a different arrangement. */
static const button_pin_t s_pins[BTN_COUNT] =
{
  { BOARD_KEY_PREV_PORT, BOARD_KEY_PREV_PIN },
  { BOARD_KEY_NEXT_PORT, BOARD_KEY_NEXT_PIN },
  { BOARD_KEY_SEL_PORT,  BOARD_KEY_SEL_PIN  },
  { BOARD_KEY_OK_PORT,   BOARD_KEY_OK_PIN   }
};

static const char *const s_names[BTN_COUNT] =
{
  "PREV", "NEXT", "SEL", "OK"
};

typedef struct
{
  uint8_t  down;          /* debounced state                         */
  uint8_t  candidate;     /* sample waiting for agreement            */
  uint32_t candidate_ms;  /* when that sample was first seen         */
  uint32_t pressed_ms;    /* when the accepted press started         */
  uint8_t  long_sent;     /* LONG already queued for this press      */
} button_state_t;

static button_state_t s_state[BTN_COUNT];

typedef struct
{
  uint8_t key;
  uint8_t ev;
} button_event_t;

static button_event_t s_queue[BUTTON_EVENT_DEPTH];
static uint8_t  s_head;
static uint8_t  s_tail;
static uint32_t s_dropped;
static uint8_t  s_probe;
static uint32_t s_probe_ms;
static uint8_t  s_ready;

static void buttons_queue(uint8_t key, uint8_t ev)
{
  uint8_t next = (uint8_t)((s_head + 1U) % BUTTON_EVENT_DEPTH);

  if (next == s_tail)
  {
    s_dropped++;      /* full: drop the newest, but never silently */
    return;
  }
  s_queue[s_head].key = key;
  s_queue[s_head].ev = ev;
  s_head = next;
}

void buttons_init(void)
{
  GPIO_InitTypeDef g;
  uint8_t i;

  memset(s_state, 0, sizeof(s_state));
  memset(&g, 0, sizeof(g));
  s_head = 0U;
  s_tail = 0U;
  s_dropped = 0U;
  s_probe = 0U;
  s_probe_ms = 0U;

  /* All four keys are on GPIOB today; enabling the clock here is harmless if
   * main.c already did it and keeps this file self-contained if a key moves to
   * another port later. */
  __HAL_RCC_GPIOB_CLK_ENABLE();

  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;

  for (i = 0U; i < (uint8_t)BTN_COUNT; i++)
  {
    g.Pin = s_pins[i].pin;
    HAL_GPIO_Init(s_pins[i].port, &g);

    /* Start from the real level, otherwise the first poll would report a
     * phantom press on a key that happens to be held at boot. */
    s_state[i].down = buttons_raw((btn_id_t)i);
    s_state[i].candidate = s_state[i].down;
    s_state[i].candidate_ms = 0U;
  }

  s_ready = 1U;
}

uint8_t buttons_raw(btn_id_t key)
{
  GPIO_PinState level;

  if ((uint8_t)key >= (uint8_t)BTN_COUNT)
  {
    return 0U;
  }

  level = HAL_GPIO_ReadPin(s_pins[key].port, s_pins[key].pin);

#if (BOARD_KEY_ACTIVE_LOW != 0)
  return (level == GPIO_PIN_RESET) ? 1U : 0U;
#else
  return (level == GPIO_PIN_SET) ? 1U : 0U;
#endif
}

void buttons_poll(uint32_t now_ms)
{
  uint8_t i;

  if (s_ready == 0U)
  {
    return;
  }

  for (i = 0U; i < (uint8_t)BTN_COUNT; i++)
  {
    button_state_t *st = &s_state[i];
    uint8_t raw = buttons_raw((btn_id_t)i);

    if (raw != st->candidate)
    {
      /* New candidate state: remember when it first appeared. */
      st->candidate = raw;
      st->candidate_ms = now_ms;
      continue;
    }

    if ((uint32_t)(now_ms - st->candidate_ms) < BUTTON_STABLE_MS)
    {
      continue;   /* not stable long enough yet */
    }

    if (raw != st->down)
    {
      st->down = raw;

      if (raw != 0U)
      {
        st->pressed_ms = now_ms;
        st->long_sent = 0U;
        buttons_queue(i, BTN_EV_DOWN);
      }
      /* Release produces no event: the menu acts on press. */
    }

    if ((st->down != 0U) && (st->long_sent == 0U) &&
        ((uint32_t)(now_ms - st->pressed_ms) >= BUTTON_LONG_MS))
    {
      st->long_sent = 1U;
      buttons_queue(i, BTN_EV_LONG);
    }
  }
}

uint8_t buttons_pop(btn_id_t *out_key, uint8_t *out_ev)
{
  if (s_head == s_tail)
  {
    return 0U;
  }
  if (out_key != NULL)
  {
    *out_key = (btn_id_t)s_queue[s_tail].key;
  }
  if (out_ev != NULL)
  {
    *out_ev = s_queue[s_tail].ev;
  }
  s_tail = (uint8_t)((s_tail + 1U) % BUTTON_EVENT_DEPTH);
  return 1U;
}

uint8_t buttons_down(btn_id_t key)
{
  if ((uint8_t)key >= (uint8_t)BTN_COUNT)
  {
    return 0U;
  }
  return s_state[key].down;
}

void buttons_set_probe(uint8_t on)
{
  s_probe = (on != 0U) ? 1U : 0U;
  s_probe_ms = 0U;
}

uint8_t buttons_get_probe(void)
{
  return s_probe;
}

void buttons_probe_report(uint32_t now_ms)
{
  if (s_probe == 0U)
  {
    return;
  }
  if ((s_probe_ms != 0U) && ((uint32_t)(now_ms - s_probe_ms) < 250U))
  {
    return;
  }
  s_probe_ms = now_ms;

  /* Bit pattern first (easy to diff between presses), then the names, so a
   * single line identifies the key that was just pressed. */
  dbg_printf("[btn] raw %u%u%u%u  pressed:",
             (unsigned)buttons_raw(BTN_PREV),
             (unsigned)buttons_raw(BTN_NEXT),
             (unsigned)buttons_raw(BTN_SEL),
             (unsigned)buttons_raw(BTN_OK));

  {
    uint8_t i;
    uint8_t any = 0U;

    for (i = 0U; i < (uint8_t)BTN_COUNT; i++)
    {
      if (buttons_raw((btn_id_t)i) != 0U)
      {
        dbg_printf("%s%s", (any != 0U) ? "," : " ", s_names[i]);
        any = 1U;
      }
    }
    if (any == 0U)
    {
      dbg_printf(" none");
    }
  }

  /* The debounced view too: if raw and debounced disagree, the wiring is
   * bouncing (or the pull-up is missing). */
  dbg_printf(" | stable %u%u%u%u\r\n",
             (unsigned)buttons_down(BTN_PREV),
             (unsigned)buttons_down(BTN_NEXT),
             (unsigned)buttons_down(BTN_SEL),
             (unsigned)buttons_down(BTN_OK));
}

const char *buttons_key_name(btn_id_t key)
{
  if ((uint8_t)key >= (uint8_t)BTN_COUNT)
  {
    return "?";
  }
  return s_names[key];
}

uint32_t buttons_dropped(void)
{
  return s_dropped;
}
