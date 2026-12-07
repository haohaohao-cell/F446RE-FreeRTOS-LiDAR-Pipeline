/* Host test for wdg.c (REFACTOR A4): the check-in / feed decision.
 * Built with -DWDG_HOST_TEST, which replaces the IWDG registers by a counter. */
#include <stdio.h>

#include "wdg.h"

static int failures;
static int checks;

static void check(int cond, const char *what)
{
  checks++;
  if (!cond)
  {
    printf("FAIL  %s\n", what);
    failures++;
  }
}

static void checkin_all(void)
{
  int t;
  for (t = 0; t < (int)WDG_TASK_COUNT; t++)
  {
    wdg_checkin((wdg_task_t)t);
  }
}

int main(void)
{
  uint32_t t;
  uint32_t feeds;

  /* Not started: never feeds, whatever checks in. */
  wdg_reset_state();
  checkin_all();
  check(wdg_service(10U) == 0U, "not started: no feed");
  check(wdg_feeds() == 0U, "not started: no IWDG access");

  /* Started: feeds only when EVERY monitored task has checked in. */
  wdg_reset_state();
  wdg_start();
  feeds = wdg_feeds();
  check(wdg_service(10U) == 0U, "started, nobody checked in: no feed");
  wdg_checkin(WDG_TASK_POSE);
  wdg_checkin(WDG_TASK_IMU);
  check(wdg_service(20U) == 0U, "two of six checked in: no feed");
  check((wdg_missing() & (1UL << WDG_TASK_BT_RX)) != 0U, "BT RX reported missing");
  check((wdg_missing() & (1UL << WDG_TASK_POSE)) == 0U, "POSE not reported missing");
  checkin_all();
  check(wdg_service(30U) == 1U, "all six checked in: feed");
  check(wdg_feeds() == feeds + 1U, "exactly one IWDG refresh");
  check(wdg_missing() == WDG_ALL_TASKS, "after a feed the round starts empty");
  check(wdg_service(40U) == 0U, "no double feed without new check-ins");

  /* One starving task (BT RX, the STOP parser) blocks every feed. */
  feeds = wdg_feeds();
  for (t = 50U; t <= 2000U; t += 10U)
  {
    wdg_checkin(WDG_TASK_POSE);
    wdg_checkin(WDG_TASK_IMU);
    wdg_checkin(WDG_TASK_LIDAR);
    wdg_checkin(WDG_TASK_BT_TX);
    wdg_checkin(WDG_TASK_OLED);
    (void)wdg_service(t);
  }
  check(wdg_feeds() == feeds, "a starving BT RX withholds every feed (IWDG will reset)");
  check(wdg_missing() == (1UL << WDG_TASK_BT_RX), "missing mask names exactly BT RX");
  check(wdg_round_age_ms(2000U) >= 1900U, "the open round is ~2 s old");
  check(wdg_round_age_ms(0U) == 0U, "a round start in the future reads as age 0");

  /* Recovery. */
  wdg_checkin(WDG_TASK_BT_RX);
  check(wdg_service(2010U) == 1U, "the late task checks in: feed again");

  /* Long stall bracketing is harmless when not started / nested. */
  wdg_reset_state();
  wdg_long_stall_begin();
  wdg_long_stall_end();
  check(wdg_feeds() == 0U, "long-stall calls do nothing before start");

  /* Out-of-range task id is ignored. */
  wdg_reset_state();
  wdg_start();
  wdg_checkin((wdg_task_t)WDG_TASK_COUNT);
  check(wdg_missing() == WDG_ALL_TASKS, "invalid task id does not check anybody in");
  check(wdg_ready(WDG_ALL_TASKS) == 1U && wdg_ready(WDG_ALL_TASKS >> 1) == 0U,
        "wdg_ready needs the full mask");

  printf("\nPASS: %d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
