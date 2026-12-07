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

#ifndef WDG_HOST_TEST
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#endif

static volatile uint32_t s_checked;     /* bits of tasks seen this round   */
static volatile uint32_t s_round_start; /* ms when the current round began */
static volatile uint8_t  s_started;
static volatile uint8_t  s_long_stall;
static uint32_t          s_feeds;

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

/* ---- logic ------------------------------------------------------------------ */
void wdg_checkin(wdg_task_t task)
{
  if ((uint32_t)task < (uint32_t)WDG_TASK_COUNT)
  {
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
    s_started = 1U;
    hw_start();
  }
}

uint8_t wdg_service(uint32_t now_ms)
{
  uint8_t fed = 0U;

  if (s_started == 0U)
  {
    return 0U;
  }
  if (s_round_start == 0U)
  {
    s_round_start = now_ms;
  }
  if (wdg_ready(s_checked) != 0U)
  {
    hw_feed();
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
}
