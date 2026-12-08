/* -----------------------------------------------------------------------------
 * wdg.c - see wdg.h.  REFACTOR A4 (2026-12-07).
 *
 * The IWDG is driven through its four registers directly (KR/PR/RLR/SR): the
 * HAL IWDG module is not enabled in this project and four register writes do
 * not need it.  Building with WDG_HOST_TEST replaces them with counters so the
 * check-in logic can be tested on the PC.
 * -------------------------------------------------------------------------- */
#include "wdg.h"

#include <stddef.h>
#include <string.h>

#ifndef WDG_HOST_TEST
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#endif

static volatile uint32_t s_checked;     /* bits of tasks seen this round   */
static volatile uint32_t s_round_start; /* ms when the current round began */
static volatile uint8_t  s_started;
static volatile uint8_t  s_long_stall;
static volatile uint32_t s_feeds;

/* ---- hardware access ------------------------------------------------------- */
#ifdef WDG_HOST_TEST
static void hw_start(void)  { }
static void hw_feed(void)   { s_feeds++; }
static void hw_timing(uint32_t pr, uint32_t rlr) { (void)pr; (void)rlr; }
#else
static void hw_feed(void)
{
  IWDG->KR = 0xAAAAU;
  s_feeds++;
}

static void hw_timing(uint32_t pr, uint32_t rlr)
{
  uint32_t guard = 0U;

  IWDG->KR = 0x5555U;                 /* unlock PR/RLR */
  /* Wait for any previous PR/RLR update to land (a few LSI cycles). */
  while (((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) && (guard < 100000U))
  {
    guard++;
  }
  IWDG->PR = pr;
  IWDG->RLR = rlr;
  guard = 0U;
  while (((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) && (guard < 100000U))
  {
    guard++;
  }
  hw_feed();                          /* reload with the new value */
}

static void hw_start(void)
{
  /* Freeze the IWDG while the core is halted by the debugger, otherwise every
   * breakpoint becomes a reset. */
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
  IWDG->KR = 0xCCCCU;                 /* start (also starts the LSI) */
  hw_timing(WDG_IWDG_PR, WDG_IWDG_RLR);
}
#endif

/* ---- reset trace (wdg.h) ------------------------------------------------------ */
#ifdef WDG_HOST_TEST
static wdg_trace_t s_trace;
static uint32_t    s_host_now;
void wdg_host_set_now(uint32_t now_ms) { s_host_now = now_ms; }
static uint32_t trace_now(void) { return s_host_now; }
#else
static volatile wdg_trace_t s_trace __attribute__((section(".noinit")));
static uint32_t trace_now(void) { return (uint32_t)xTaskGetTickCount(); }
#endif

/* ---- logic ------------------------------------------------------------------ */
void wdg_checkin(wdg_task_t task)
{
  if ((uint32_t)task < (uint32_t)WDG_TASK_COUNT)
  {
    s_trace.checkin_ms[task] = trace_now();   /* only this task writes this slot */
#ifndef WDG_HOST_TEST
    taskENTER_CRITICAL();
#endif
    s_checked |= (1UL << (uint32_t)task);
#ifndef WDG_HOST_TEST
    taskEXIT_CRITICAL();
#endif
  }
}

uint8_t wdg_ready(uint32_t checked_in_mask)
{
  return ((checked_in_mask & WDG_ALL_TASKS) == WDG_ALL_TASKS) ? 1U : 0U;
}

void wdg_start(void)
{
  if (s_started == 0U)
  {
    uint32_t i;
    uint32_t now = trace_now();

    /* Fresh record for this run (the boot code has already taken the old one). */
    s_trace.last_feed_ms = now;
    s_trace.last_pid_ms = now;
    for (i = 0U; i < (uint32_t)WDG_TASK_COUNT; i++)
    {
      s_trace.checkin_ms[i] = now;
    }
    s_trace.nav_run = 0U;
    s_trace.nav_state = '-';
    s_trace.x_mm = 0;
    s_trace.y_mm = 0;
    s_trace.h_cdeg = 0;
    s_trace.magic = WDG_TRACE_MAGIC;
    s_started = 1U;
    hw_start();
  }
}

void wdg_trace_nav(uint8_t run, char state, float x_mm, float y_mm, float h_deg)
{
  float hc = h_deg * 100.0f;

  s_trace.nav_run = run;
  s_trace.nav_state = state;
  s_trace.x_mm = (int16_t)((x_mm > 32767.0f) ? 32767.0f : ((x_mm < -32768.0f) ? -32768.0f : x_mm));
  s_trace.y_mm = (int16_t)((y_mm > 32767.0f) ? 32767.0f : ((y_mm < -32768.0f) ? -32768.0f : y_mm));
  s_trace.h_cdeg = (int16_t)((hc > 32767.0f) ? 32767.0f : ((hc < -32768.0f) ? -32768.0f : hc));
}

uint8_t wdg_trace_take(wdg_trace_t *out)
{
  uint8_t ok = (s_trace.magic == WDG_TRACE_MAGIC) ? 1U : 0U;

  if (out != NULL)
  {
    uint32_t i;

    out->magic = s_trace.magic;
    out->last_feed_ms = s_trace.last_feed_ms;
    out->last_pid_ms = s_trace.last_pid_ms;
    for (i = 0U; i < (uint32_t)WDG_TASK_COUNT; i++)
    {
      out->checkin_ms[i] = s_trace.checkin_ms[i];
    }
    out->nav_run = s_trace.nav_run;
    out->nav_state = s_trace.nav_state;
    out->x_mm = s_trace.x_mm;
    out->y_mm = s_trace.y_mm;
    out->h_cdeg = s_trace.h_cdeg;
  }
  s_trace.magic = 0U;
  return ok;
}

uint8_t wdg_service(uint32_t now_ms)
{
  uint8_t fed = 0U;

  if (s_started == 0U)
  {
    return 0U;
  }
  s_trace.last_pid_ms = now_ms;
  if (s_round_start == 0U)
  {
    s_round_start = now_ms;
  }
  if (wdg_ready(s_checked) != 0U)
  {
    hw_feed();
    s_trace.last_feed_ms = now_ms;
#ifndef WDG_HOST_TEST
    taskENTER_CRITICAL();
#endif
    s_checked = 0U;
    s_round_start = now_ms;
#ifndef WDG_HOST_TEST
    taskEXIT_CRITICAL();
#endif
    fed = 1U;
  }
  return fed;
}

uint32_t wdg_missing(void)
{
  return WDG_ALL_TASKS & ~s_checked;
}

uint32_t wdg_round_age_ms(uint32_t now_ms)
{
  int32_t d = (int32_t)(now_ms - s_round_start);

  return (d < 0) ? 0U : (uint32_t)d;
}

void wdg_long_stall_begin(void)
{
  if ((s_started != 0U) && (s_long_stall == 0U))
  {
    s_long_stall = 1U;
    hw_timing(WDG_IWDG_PR_LONG, WDG_IWDG_RLR_LONG);
  }
}

void wdg_long_stall_end(void)
{
  if ((s_started != 0U) && (s_long_stall != 0U))
  {
    s_long_stall = 0U;
    hw_timing(WDG_IWDG_PR, WDG_IWDG_RLR);
  }
}

uint32_t wdg_feeds(void)
{
  return s_feeds;
}

void wdg_reset_state(void)
{
  s_checked = 0U;
  s_round_start = 0U;
  s_started = 0U;
  s_long_stall = 0U;
  s_feeds = 0U;
#ifdef WDG_HOST_TEST
  memset(&s_trace, 0, sizeof(s_trace));
  s_host_now = 0U;
#endif
}
