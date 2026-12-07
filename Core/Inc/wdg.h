/* -----------------------------------------------------------------------------
 * wdg.h - independent watchdog (IWDG) with task check-ins.  REFACTOR A4.
 *
 * 【中文】看门狗：只有 PID 任务（最高优先级、唯一写电机的任务）喂狗，而且只在
 * "被监视的每个任务最近都报到过"时才喂。任何一个任务卡死/被饿死/系统进了
 * 故障钩子，喂狗就停，约 1.5 s 后单片机复位，PWM 引脚回到复位态，电机停。
 *
 * WHY THIS SHAPE
 * --------------
 * The 12-07 field run lost its downlink and seven STOPs went unanswered.  One
 * explanation the review could not rule out (H4): a high-priority task spinning
 * (e.g. the IMU task busy-waiting on a wedged I2C bus) starves BT RX (which
 * parses STOP) and BT TX, while the PID task above them keeps driving.  A
 * watchdog fed blindly from the PID task would not catch that; one fed from a
 * low task would reset on harmless load.  So: every monitored task checks in
 * from its own loop, and the PID task feeds only when all of them have.
 *
 * Independent of safety.c on purpose (A2 decoupled the supervisor): this module
 * never stops a run, never touches a motor - it only withholds the feed.
 *
 * NOT monitored: PathGen (waits forever for a command when idle, by design),
 * the priority-inheritance demo threads (event driven, idle most of the time).
 *
 * LONG STALLS THAT ARE NOT FAULTS
 *   - flash sector erase (ui_config_store.c): the core is frozen 1-2 s.  Call
 *     wdg_long_stall_begin()/_end() around it.
 *   - debugger halt: the IWDG is frozen with the core (DBGMCU).
 * -------------------------------------------------------------------------- */
#ifndef WDG_H
#define WDG_H

#include <stdint.h>

/* Monitored tasks: one bit each. */
typedef enum
{
  WDG_TASK_POSE = 0,
  WDG_TASK_IMU,
  WDG_TASK_LIDAR,
  WDG_TASK_BT_RX,
  WDG_TASK_BT_TX,
  WDG_TASK_OLED,
  WDG_TASK_COUNT
} wdg_task_t;

#define WDG_ALL_TASKS   ((1UL << WDG_TASK_COUNT) - 1UL)

/* IWDG timing.  LSI is 32 kHz nominal but 17..47 kHz across parts and
 * temperature, so the timeout is chosen for the FAST end: /32, reload 1500 =
 * 1.5 s nominal, >= 1.02 s at 47 kHz, <= 2.8 s at 17 kHz.  The slowest monitored
 * loop wakes at least every 100 ms (the queue/semaphore guard timeouts). */
#define WDG_IWDG_PR         3U      /* prescaler /32                         */
#define WDG_IWDG_RLR        1500U
#define WDG_IWDG_PR_LONG    6U      /* /256, reload 4095: ~32 s, for erases  */
#define WDG_IWDG_RLR_LONG   4095U

/* A check-in round that has not completed for this long is reported as
 * starving (diagnostic only; the IWDG does the actual reset). */
#define WDG_WARN_MS         700U

/* ---- task side ----------------------------------------------------------- */
/* Called by each monitored task once per loop iteration.  Any context but an
 * ISR; one atomic OR. */
void wdg_checkin(wdg_task_t task);

/* ---- PID task side -------------------------------------------------------- */
/* Start the IWDG (first call of the PID task, after the scheduler runs - the
 * boot sequence has multi-second HAL_Delay()s that must not be watched). */
void wdg_start(void);

/* Every PID period: feed when all monitored tasks have checked in since the
 * last feed.  Returns 1 when it fed this call. */
uint8_t wdg_service(uint32_t now_ms);

/* Bits of the tasks that have NOT checked in since the last feed, and how long
 * the current round has been open.  For the starving report (A5). */
uint32_t wdg_missing(void);
uint32_t wdg_round_age_ms(uint32_t now_ms);

/* ---- known long stalls ------------------------------------------------------ */
void wdg_long_stall_begin(void);
void wdg_long_stall_end(void);

/* ---- host test helpers ------------------------------------------------------- */
/* Pure decision, no hardware: given the check-in mask, may we feed? */
uint8_t wdg_ready(uint32_t checked_in_mask);
/* Number of IWDG refreshes issued (incl. long-stall reloads). */
uint32_t wdg_feeds(void);
void wdg_reset_state(void);

#endif /* WDG_H */
