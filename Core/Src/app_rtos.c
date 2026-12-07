/* =============================================================================
 * 【中文导读】app_rtos.c —— 整车的"骨架"：8 个任务、3 条队列、事件位
 *
 * 这个文件不实现算法，它决定"谁在什么优先级、以什么节奏、通过什么通道"
 * 调用那些算法。理解了这张图，就理解了整辆车：
 *
 *   感知：USART3+DMA --> LiDAR 任务(lidar.c) --> 360 格地图
 *         TIM6 中断  --> 信号量 --> IMU 任务(imu.c) --> 陀螺角度
 *         编码器 QEP --> Pose 任务(pose.c) 每 10 ms 更新 (x,y,θ)
 *
 *   决策：蓝牙/按键 --> Q_Cmd --> PathGen 任务
 *         PathGen 里跑 maze_run(): 观测 -> flood_nav 规划 -> Q_Path
 *
 *   执行：PID+Motor 任务 每 10 ms 从 Q_Path 取航点 -> path.c 算 rpm
 *         -> motor.c 的 PID -> TIM4/TIM2 PWM
 *
 *   人机：BT TX 任务 50 ms 发遥测；OLED 任务 50 ms 刷屏 + 1 Hz 状态块
 *
 * 三条队列（都是"定长消息、值拷贝"，不传指针）：
 *   Q_Lidar  ISR -> LiDAR 任务   满了丢块（宁可丢数据，不能卡中断）
 *   Q_Cmd    蓝牙 -> PathGen     满了覆盖最旧（命令要最新的）
 *   Q_Path   PathGen -> PID      满了生产方阻塞（航点少一个车就停错地方）
 *
 * 优先级从高到低：PID(40) > IMU(37) > Pose(36) > LiDAR(34) > PathGen(30)
 *                > BT RX(28) > BT TX(22) > OLED(20)
 * 这个顺序由 app_rtos.h 里的编译期断言锁死，改错顺序编译就过不去。
 *
 * 两个贯穿全文件的设计原则：
 *   1. 中断里只做"搬数据 + 释放信号量"，解析/积分/规划全在任务里做；
 *   2. 每个资源只有一个写者；跨任务读快照时用临界区或"先值后时间戳"。
 * ========================================================================== */

/* -----------------------------------------------------------------------------
 * app_rtos.c - the 8-thread architecture (see app_rtos.h for the table).
 *
 * DATA FLOW
 * ---------
 *   USART3/DMA1_S1 ISR --Q_Lidar--> LiDAR task --> lidar.c 360-bin map
 *   UART5/DMA1_S0 ISR  --sem-----> BT RX task  --sink--> Q_Cmd
 *   Q_Cmd --> PathGen task --Q_Path--> PID+Motor task --> motor.c --> TIM4/TIM2
 *   TIM6 ISR --sem--> IMU task --> i2c_bus --> MPU-6500
 *   Pose task (10 ms) samples TIM1/TIM8 + the IMU heading -> pose.c
 *   BT TX task (50 ms) pushes the binary telemetry frame the PC viewer needs
 *   OLED task (50 ms) draws one page per slot and prints the 1 Hz status block
 *
 * WHY THE 1 Hz BLOCK IS PRINTED FROM THE OLED TASK: it is the lowest-priority
 * task in the system, so formatting and queueing those characters can never
 * delay a control deadline (CODING_STANDARDS 5.4).  The output itself is
 * non-blocking (log.c: ring + DMA), so even there it does not stall.
 *
 * NO QUEUE FOR ENCODER DATA AND NONE FOR SETPOINTS: the encoders are hardware
 * QEP counters read by the Pose task, and the PID/motor pair shares one task so
 * the setpoint is a local variable.  That is what "Q_Enc / Q_Set are not
 * introduced" means in practice (CODING_STANDARDS 1.2).
 * -------------------------------------------------------------------------- */

#include "app_rtos.h"
#include "app.h"
#include "main.h"
#include "board_pins.h"

#include "lidar.h"
#include "imu.h"
#include "telemetry.h"
#include "wdg.h"
#include "oled.h"
#include "bt_rx.h"
#include "bt_protocol.h"
#include "i2c_bus.h"
#include "pose.h"
#include "path.h"
#include "maze.h"
#include "ogm.h"
#include "astar.h"
#include "icp.h"
#include "sensor_filter.h"
#include "ui_config.h"
#include "menu.h"
#include "buttons.h"
#include "motor.h"
#include "encoder.h"
#include "log.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart2;   /* debug console, polled for 's' / 'g' */

/* ========================================================================== */
/* RTOS objects                                                               */
/* ========================================================================== */
static osMessageQueueId_t q_lidar;   /* ISR      -> LiDAR task              */
static osMessageQueueId_t q_cmd;     /* BT RX    -> PathGen                 */
static osMessageQueueId_t q_path;    /* PathGen  -> PID + Motor             */
static osSemaphoreId_t    sem_imu;   /* TIM6 ISR -> IMU task                */
static osSemaphoreId_t    sem_bt_rx; /* UART5 ISR -> BT RX task             */
static osEventFlagsId_t   evt_nav;   /* STOP / NEW_PATH notifications       */

static osThreadId_t t_pid;
static osThreadId_t t_imu;
static osThreadId_t t_pose;
static osThreadId_t t_lidar;
static osThreadId_t t_path;
static osThreadId_t t_bt_rx;
static osThreadId_t t_bt_tx;
static osThreadId_t t_oled;

/* Defined with the demo itself, near the bottom of this file; the console
 * handler lives above it and only needs the prototype. */
static void demo_prio_start(void);

static app_rtos_stats_t rtos_stats;

/* Zero the pose + both encoder totals.  Set by the 'c' console key, by 'Z' over
 * Bluetooth (cmd_sink, i.e. before PathGen may ever see it) and by the PathGen
 * task; consumed by the Pose task, the only owner of the encoder counters. */
static volatile uint8_t g_pose_reset_req;

/* Timing state is kept separate from the published copy so a 1 Hz snapshot can
 * never tear a value that a task is updating. */
typedef struct
{
  uint32_t last_cyc;
  uint32_t start_cyc;
} timing_int_t;

static timing_int_t   timing_int[APP_TIMING_COUNT];
static app_timing_t   timing_pub[APP_TIMING_COUNT];

/* Snapshot of the rolling 360-bin scan, assembled by the BT TX task. */
static uint16_t scan_frame[LIDAR_BINS];
static uint8_t  qual_frame[LIDAR_BINS];

/* ---- maze mode: two snapshot buffers, one owner each ---------------------- */
/* The guard runs in the LiDAR task and the observation runs in PathGen, so they
 * must NOT share a buffer: PathGen is preemptible by the LiDAR task, and a
 * half-overwritten snapshot is exactly the kind of silent corruption the
 * "one owner per resource" rule exists to prevent.  2 x 2520 bytes of .bss is
 * the honest price; the scan itself is never copied into a task stack. */
static uint16_t guard_dist[LIDAR_BINS];
static uint32_t guard_age[LIDAR_BINS];
static uint8_t  guard_ret[LIDAR_BINS];
static uint16_t obs_dist[LIDAR_BINS];
static uint32_t obs_age[LIDAR_BINS];
static uint8_t  obs_ret[LIDAR_BINS];

/* ---- ICP tracker (brief 5b: odometry refined by ICP), 2026-12-06 ---------
 * Runs in the LiDAR task every APP_ICP_PERIOD_MS on the raw guard_* snapshot
 * (consecutive scans, odometry seed, icp_track_step).  icp_apply = 0 is the
 * default SHADOW mode: matched, counted and printed, the pose is NOT touched,
 * so the proven dead-reckoning runs behave exactly as before.  Console 'j'
 * toggles the correction (pose_correct, applied by the Pose task). */
#define APP_ICP_PERIOD_MS   200U
static volatile uint8_t  icp_apply;        /* 0 shadow, 1 correct the pose  */
static volatile uint8_t  icp_reset_req;    /* pose origin moved ('Z' / 'c') */
static uint32_t          icp_last_ms;
static volatile uint32_t icp_us_last;
static volatile uint32_t icp_us_max;

/* ---- OGM feed ------------------------------------------------------------
 * The map does NOT get the raw scan: sensor_filter removes one-bin phantom
 * obstacles and fills one-bin dropouts, and the OGM integrates the result.
 * The collision guard keeps guard_* (raw) on purpose - a safety gate must not
 * erase a real one-bin obstacle.  Owned by the LiDAR task, like guard_*. */
static uint16_t map_dist[LIDAR_BINS];
static uint8_t  map_ret[LIDAR_BINS];
static uint8_t  map_qual[LIDAR_BINS];
static scan_filter_stats_t map_filter_stats;
/* The OGM update measured 10-24 ms for a full 360-ray sweep on the board
 * (2026-12-06), which preempted the 50 ms tasks.  The sweep is now split into
 * four 90-ray slices, one per block: each block pays ~1/4, a full sweep still
 * finishes in ~165 ms (20 mm of travel at 120 mm/s). */
static uint8_t map_slice;

/* Motion the PID task is asking for, in the units the guard speaks.  Written by
 * PID+Motor, read by the LiDAR task.  Two aligned 32-bit stores: a mismatched
 * pair can only mean "the request changed between two reads", which is true. */
static volatile float guard_req_v_mm_s;
static volatile float guard_req_w_dps;

/* Set once per block while the guard is vetoing, so the planner is told once
 * instead of every 10 ms. */
static uint8_t guard_block_reported;

/* Who armed the collision guard: 0 = nothing running, 1 = maze_run().
 *
 * WHY THIS EXISTS (2026-11-28)
 * ----------------------------
 * 'G' used to run entirely outside the LiDAR guard, and that hole is what let
 * a 1.4 m run drive into a wall: the guard would have stopped the car about
 * 275 mm short.  'G' now arms the same guard, so the control task can no
 * longer assume "guard armed" means "a maze run is in progress" - and it must
 * NOT disarm on going idle while a maze run is merely between two legs.
 * One owner (this variable) tells the two cases apart. */
static volatile uint8_t guard_run_owner;

/* FOR BENCH AND FIELD DEBUGGING ONLY: while this is set the collision guard is
 * not armed, which means the car will drive into walls.
 *
 * It exists because on 2026-11-28 the guard refused every motion - it was
 * seeing the robot's own bracket at 81-94 mm - which left no way to exercise
 * anything else in the pipeline (planning, tracking, observation, replanning).
 *
 * Deliberately NOT a silent bypass:
 *   - defaults to 0 and lives in .bss, so every reset clears it;
 *   - toggled by an explicit console key ('u') that prints a loud warning;
 *   - reported in the 1 Hz block, so a log always shows which mode it ran in;
 *   - with the gate off the leg timeout is the only protection, so a leg that
 *     makes no progress is abandoned and replanned (see maze_run) instead of
 *     the car sitting against a wall until the battery dies. */
static volatile uint8_t guard_bypass;

/* For the Bluetooth NAV frame (telemetry.h): values owned by other tasks,
 * published as single aligned words (atomic on Cortex-M4). */
static volatile uint32_t nav_pivot_holds;    /* PID task: pivots held for a stop */
static volatile uint32_t cont_scale_pct = 100U; /* PathGen: continuous governor  */
static volatile uint8_t  nav_run_active;     /* PathGen: a maze run is going    */
static char maze_state_letter(uint8_t state);

/* ---- STOP: a generation counter, not a consumable flag (REFACTOR A3) ------- *
 * STOP used to be the event flag APP_NAV_EVT_STOP alone, and BOTH the PID task
 * (osEventFlagsWait, clear-on-read) and PathGen (waits on it) consumed it.
 * Whoever read it first cleared it for the other: if the PID task took it while
 * PathGen was planning, PathGen emitted a fresh horizon/leg right after the
 * STOP and the car drove on.
 * Now every STOP increments nav_stop_gen, and each consumer compares it with
 * the value it last saw - nobody can "use up" a STOP for anybody else.  The
 * event flag is still set, but only as a WAKE-UP for PathGen's waits; nobody
 * draws a conclusion from the flag itself. */
static volatile uint32_t nav_stop_gen;

static void nav_raise_stop(void)
{
  taskENTER_CRITICAL();
  nav_stop_gen++;
  taskEXIT_CRITICAL();
  (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_STOP);
}

static uint32_t nav_stop_snapshot(void)
{
  return nav_stop_gen;   /* aligned 32-bit read: atomic */
}

/* 1 when a STOP was raised since `snap` was taken. */
static uint8_t nav_stopped_since(uint32_t snap)
{
  return (nav_stop_gen != snap) ? 1U : 0U;
}

/* PathGen only: the STOP generation at the start of the current maze run.  A
 * run ends as soon as nav_stop_gen moves past it - checked before every plan,
 * before every emit and after every wait, so no horizon or leg can be sent
 * after a STOP that arrived while the planner was busy. */
static uint32_t run_stop_snap;

static uint8_t run_stop_requested(void)
{
  /* The flag is only a wake-up: drop it so the next wait does not return at
   * once on a STOP that has already been accounted for. */
  (void)osEventFlagsClear(evt_nav, (uint32_t)APP_NAV_EVT_STOP);
  return nav_stopped_since(run_stop_snap);
}

/* Block until the LiDAR has published a verdict at least once, or give up
 * after MAZE_GUARD_WARMUP_MS.  Shared by maze_run() and the 'G' path so both
 * modes start from the same state: without it the control task's very first
 * cycle sees "no verdict since arming" (age = never) and vetoes before the
 * sensor had any chance to speak.  Runs in the PathGen task, which is below
 * the 100 ms LiDAR cadence and does nothing else while a path is being
 * accepted. */
static void guard_wait_first_verdict(const char *what)
{
  uint32_t warm_start = osKernelGetTickCount();
  uint32_t verdict_age = 0xFFFFFFFFU;

  while (verdict_age > MAZE_GUARD_MAX_AGE_MS)
  {
    if ((uint32_t)(osKernelGetTickCount() - warm_start) > MAZE_GUARD_WARMUP_MS)
    {
      dbg_printf("[guard] no LiDAR verdict after %lu ms: %s will be refused\r\n",
                 (unsigned long)MAZE_GUARD_WARMUP_MS, what);
      break;
    }
    osDelay(APP_PERIOD_SLOW_MS);
    (void)maze_guard_last(HAL_GetTick(), &verdict_age);
  }
}

/* ========================================================================== */
/* task attributes                                                            */
/* ========================================================================== */
static const osThreadAttr_t pid_motor_attr = {
  .name = "pidMotor", .stack_size = APP_STK_PID_MOTOR, .priority = (osPriority_t)APP_PRIO_PID_MOTOR,
};
static const osThreadAttr_t imu_attr = {
  .name = "imuAcq", .stack_size = APP_STK_IMU, .priority = (osPriority_t)APP_PRIO_IMU,
};
static const osThreadAttr_t pose_attr = {
  .name = "pose", .stack_size = APP_STK_POSE, .priority = (osPriority_t)APP_PRIO_POSE,
};
static const osThreadAttr_t lidar_attr = {
  .name = "lidarProc", .stack_size = APP_STK_LIDAR, .priority = (osPriority_t)APP_PRIO_LIDAR,
};
static const osThreadAttr_t path_attr = {
  .name = "pathGen", .stack_size = APP_STK_PATH, .priority = (osPriority_t)APP_PRIO_PATH,
};
static const osThreadAttr_t bt_rx_attr = {
  .name = "btRx", .stack_size = APP_STK_BT_RX, .priority = (osPriority_t)APP_PRIO_BT_RX,
};
static const osThreadAttr_t bt_tx_attr = {
  .name = "btTx", .stack_size = APP_STK_BT_TX, .priority = (osPriority_t)APP_PRIO_BT_TX,
};
static const osThreadAttr_t oled_attr = {
  .name = "oled", .stack_size = APP_STK_OLED, .priority = (osPriority_t)APP_PRIO_OLED,
};

static const osMessageQueueAttr_t q_lidar_attr = { .name = "qLidar" };
static const osMessageQueueAttr_t q_cmd_attr   = { .name = "qCmd"   };
static const osMessageQueueAttr_t q_path_attr  = { .name = "qPath"  };
static const osSemaphoreAttr_t    sem_imu_attr = { .name = "semImu"    };
static const osSemaphoreAttr_t    sem_bt_attr  = { .name = "semBtRx"   };
static const osEventFlagsAttr_t   evt_nav_attr = { .name = "evtNav"    };

/* ========================================================================== */
/* timing helpers (DWT, 纰宻 resolution)                                        */
/* ========================================================================== */
static uint32_t cyc_to_us(uint32_t cycles)
{
  return (uint32_t)(((uint64_t)cycles * 1000000ULL) / (uint64_t)SystemCoreClock);
}

/* Call at the top of a periodic task, before doing the work. */
static void timing_begin(uint32_t slot, uint32_t nominal_us)
{
  app_timing_t *t = &timing_pub[slot];
  timing_int_t *s = &timing_int[slot];
  uint32_t now = DWT->CYCCNT;

  if (t->activations != 0U)
  {
    uint32_t period_us = cyc_to_us(now - s->last_cyc);
    uint32_t jitter_us;

    if ((t->period_us_min == 0U) || (period_us < t->period_us_min))
    {
      t->period_us_min = period_us;
    }
    if (period_us > t->period_us_max)
    {
      t->period_us_max = period_us;
    }

    jitter_us = (period_us > nominal_us) ? (period_us - nominal_us)
                                         : (nominal_us - period_us);
    if (jitter_us > t->jitter_us_max)
    {
      t->jitter_us_max = jitter_us;
    }
  }

  s->last_cyc = now;
  s->start_cyc = now;
  t->activations++;
}

/* Call after the work, before osDelayUntil(). */
static void timing_end(uint32_t slot)
{
  uint32_t wcet_us = cyc_to_us(DWT->CYCCNT - timing_int[slot].start_cyc);

  if (wcet_us > timing_pub[slot].wcet_us_max)
  {
    timing_pub[slot].wcet_us_max = wcet_us;
  }
}

/* CODING_STANDARDS 1.3: a wake-up more than one period late is an overrun and
 * must be visible, never silently absorbed by osDelayUntil(). */
static void timing_check_late(uint32_t slot, uint32_t target_tick, uint32_t period_ms)
{
  if ((uint32_t)(osKernelGetTickCount() - target_tick) >= period_ms)
  {
    timing_pub[slot].overruns++;
  }
}

/* ========================================================================== */
/* small display helper                                                       */
/* ========================================================================== */
/* Fixed 6x8 cells, 21 columns.  A longer string is clipped by oled.c, which is
 * the behaviour we want for a status screen (no wrapping onto the next row). */
static void oled_row(uint8_t row, const char *fmt, ...)
{
  char buf[24];
  va_list ap;

  va_start(ap, fmt);
  (void)vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  (void)oled_show_text(row, 0U, buf);
}

/* ========================================================================== */
/* Q_Cmd sink (installed into bt_rx by app_rtos_init)                         */
/* ========================================================================== */
/* Collision-gate bypass, shared by the USB console key 'u' and the Bluetooth
 * command 'U' (CMD_TYPE_BYPASS).  It is deliberately loud: two lines now, and
 * " BP" on every 1 Hz line, so no log can be mistaken for a guarded run. */
static void guard_toggle_bypass(void)
{
  guard_bypass = (guard_bypass != 0U) ? 0U : 1U;

  if (guard_bypass != 0U)
  {
    maze_guard_arm(0U);
    dbg_printf("[guard] *** BYPASS ON - THE CAR WILL NOT STOP FOR OBSTACLES ***\r\n");
    dbg_printf("[guard] *** send 'U' again to restore, or reset the board    ***\r\n");
  }
  else
  {
    dbg_printf("[guard] bypass off - the collision gate is active again\r\n");
  }
}

/* Overflow policy for Q_Cmd: overwrite the OLDEST command, because when a user
 * taps "go" twice the newest target is the one they mean
 * (CODING_STANDARDS 2.2).  The overwrite is counted, never silent. */
static int cmd_sink(const cmd_msg_t *msg)
{
  uint32_t depth;

  if (msg == NULL)
  {
    return BT_ERR_SYNTAX;
  }

  /* The bypass toggle is applied here, in the BT RX task, not queued: it must
   * work even while PathGen is parked inside a maze leg. */
  if (msg->type == (uint8_t)CMD_TYPE_BYPASS)
  {
    if ((msg->y_mm == 0) || ((msg->x_mm != 0) != (guard_bypass != 0U)))
    {
      guard_toggle_bypass();   /* bare U toggles; U 0/1 only acts on a change */
    }
    return BT_OK;
  }

  /* Planner mode: one byte, read by PathGen at the start of the next run. */
  if (msg->type == (uint8_t)CMD_TYPE_PLANNER)
  {
    maze_set_planner((uint8_t)msg->x_mm);
    dbg_printf("[plan] %c (next run)\r\n", (char)maze_planner_letter());
    return BT_OK;
  }

  /* ---- emergency shortcut for S / Z -------------------------------------
   * Normally PathGen interprets a command, but a maze run parks PathGen inside
   * a legitimate 5 s wait for the end of a leg.  Rather than let an emergency
   * stop wait for that, STOP/ZERO are applied here as well: clear the waypoint
   * queue, raise STOP (which wakes both the controller and the planner), and
   * for Z ask the Pose task to zero.  The command still goes into Q_Cmd, so
   * PathGen later performs the same, idempotent, bookkeeping and the operator
   * still gets the "[nav] STOP: ..." line.
   *
   * This runs in the BT RX task, i.e. from a task, not from an ISR: the queue
   * and the event-flag calls are legal here. */
  if ((msg->type == (uint8_t)CMD_TYPE_STOP) || (msg->type == (uint8_t)CMD_TYPE_ZERO))
  {
    (void)osMessageQueueReset(q_path);
    nav_raise_stop();

    if (msg->type == (uint8_t)CMD_TYPE_ZERO)
    {
      g_pose_reset_req = 1U;
      icp_reset_req = 1U;   /* the ICP reference is in the old frame */
    }
  }

  /* A NEW TARGET during a maze run must cancel the run at once: PathGen is
   * parked waiting for the end of a leg and cannot see the command until then.
   * Setting STOP makes both the controller (already handles STOP) and the
   * planner (maze_run waits on it) drop the old plan immediately; the new
   * command is then executed from Q_Cmd as usual.  A plain 'G' -> 'G' retarget
   * does NOT do this, because the existing behaviour (NEW_PATH only, the car
   * keeps rolling) is deliberate and already documented. */
  if (((msg->type == (uint8_t)CMD_TYPE_GO) || (msg->type == (uint8_t)CMD_TYPE_MAZE)) &&
      (maze_guard_armed() != 0U))
  {
    nav_raise_stop();
  }

  if (osMessageQueuePut(q_cmd, msg, 0U, 0U) != osOK)
  {
    cmd_msg_t discarded;

    if (osMessageQueueGet(q_cmd, &discarded, 0U, 0U) != osOK)
    {
      return BT_ERR_BUSY;
    }
    rtos_stats.q_cmd_overwrite++;

    if (osMessageQueuePut(q_cmd, msg, 0U, 0U) != osOK)
    {
      return BT_ERR_BUSY;
    }
  }

  depth = osMessageQueueGetCount(q_cmd);
  if (depth > rtos_stats.q_cmd_peak)
  {
    rtos_stats.q_cmd_peak = depth;
  }
  return BT_OK;
}

/* ========================================================================== */
/* ISR-side entry points                                                      */
/* ========================================================================== */
int app_rtos_post_block(const lidar_block_desc_t *desc)
{
  if (osMessageQueuePut(q_lidar, desc, 0U, 0U) != osOK)
  {
    rtos_stats.blocks_dropped++;
    return -1;
  }
  rtos_stats.blocks_posted++;
  return 0;
}

int app_rtos_imu_tick(void)
{
  /* osSemaphoreRelease() from an ISR is legal: ST's cmsis_os2.c detects the
   * context itself (CODING_STANDARDS 2.3).  A full semaphore means the IMU task
   * has not consumed the previous tick - that is an overrun, reported upward. */
  if (osSemaphoreRelease(sem_imu) != osOK)
  {
    rtos_stats.imu_ticks_unused++;
    return -1;
  }
  return 0;
}

void app_rtos_bt_rx_event(void)
{
  (void)osSemaphoreRelease(sem_bt_rx);
}

/* ---- bench (open-loop) mode, for hardware bring-up only ------------------- */
/* 'f' / 'b' apply a fixed duty to both wheels for one short burst; 'x' stops.
 * Only ever used with the wheels OFF the ground.
 *
 * Why a timeout: the console is a single keypress.  If the byte is dropped, the
 * terminal window is closed or the operator's hand slips, a duty left applied
 * would drive the car away.  BENCH_HOLD_MS bounds that to 1.5 s.
 *
 * Why the PID task applies it: the motor has exactly one owner
 * (CODING_STANDARDS 0.3).  While a burst is active the task forces
 * have_wp = 0 and stopped = 1, which makes both branches of the tracking code
 * no-ops, so the open-loop write is the only motor write in that cycle.  On the
 * cycle the burst ends, bench_latched makes the task call motor_stop() once -
 * without it the last CCR value would keep the wheels turning after 'x'. */
/* Bench duty.  Was 20 %, which is BELOW THIS PACK'S DEAD BAND: measured
 * 2026-11-18 by driving the H-bridge inputs straight over SWD, the wheels do not
 * start at all at 10-20 % and only just move at 30 %; the same 20 % duty did turn
 * them at 83 rpm on 2026-11-17 (HANDOVER 12.4).  A jog that produces no motion
 * cannot tell "weak pack" from "dead channel", which is what it exists for, so
 * the bench burst now runs at 40 % - clearly above the threshold and still only
 * meant to be used with the wheels off the ground. */
#define BENCH_DUTY_PCT     40      /* open-loop duty, percent              */
#define BENCH_HOLD_MS    1500U     /* burst length, milliseconds           */

static volatile int8_t   bench_duty_l;      /* 0 = off, else -100..+100     */
static volatile int8_t   bench_duty_r;      /* per wheel, so a single channel
                                             * can be exercised on its own   */
static volatile uint32_t bench_deadline_ms; /* HAL tick when the burst ends */
static uint8_t           bench_latched;     /* duty is currently applied    */

/* ---- brake test ('w' straight, 'q' pivot), 2026-12-06 --------------------
 * Measures the two numbers lidar_guard needs and the project never measured
 * (maze.h MAZE_GUARD_BRAKE_MM_S2 / _DEG_S2 are placeholders): drive closed
 * loop at cruise speed (or pivot at BRK_W_DPS) for BRK_RUN_MS, then call
 * motor_stop() exactly like a guard veto does, and time / measure the roll-out
 * from the pose (encoders + gyro).  ON THE FLOOR, >= 1 m clear ahead: the
 * guard is NOT consulted during the test.  'x' or STOP aborts it.  Refused
 * while a run is active.  Owned by the PID task like the bench burst. */
#define BRK_RUN_MS        1500U
#define BRK_SETTLE_MS     1500U
#define BRK_W_DPS         90.0f
static volatile uint8_t  brk_req;          /* 1 straight, 2 pivot (console)  */
static uint8_t           brk_phase;        /* 0 idle, 1 drive, 2 roll-out     */
static uint8_t           brk_kind;
static uint8_t           brk_still;
static uint32_t          brk_t0;
static pose_t            brk_p0;

static int16_t brk_rpm(float wheel_mm_s)
{
  return (int16_t)lroundf(wheel_mm_s * 60.0f / (BOARD_PI_F * BOARD_WHEEL_DIAMETER_MM));
}

/* One PID-task step of the brake test.  Returns 1 while the test owns the
 * motor this cycle. */
static uint8_t brake_test_step(uint32_t now_ms)
{
  pose_t p;

  if (brk_phase == 1U)
  {
    float half = 0.5f * BOARD_TRACK_WIDTH_MM * BRK_W_DPS * (BOARD_PI_F / 180.0f);
    int16_t l = (brk_kind == 1U) ? brk_rpm((float)PATH_V_MAX_MM_S) : brk_rpm(-half);
    int16_t r = (brk_kind == 1U) ? brk_rpm((float)PATH_V_MAX_MM_S) : brk_rpm(half);

    if ((now_ms - brk_t0) < BRK_RUN_MS)
    {
      motor_set_target_rpm(l, r);
      motor_update(encoder_left_rpm(), encoder_right_rpm());
      return 1U;
    }
    /* Exactly what a veto does: motor_stop(), outputs to 0, nothing else. */
    pose_get(&brk_p0);
    motor_stop();
    brk_phase = 2U;
    brk_t0 = now_ms;
    brk_still = 0U;
    return 1U;
  }
  if (brk_phase == 2U)
  {
    pose_get(&p);
    brk_still = ((fabsf(p.v_mm_s) < 5.0f) && (fabsf(p.w_dps) < 3.0f)) ?
                (uint8_t)(brk_still + 1U) : 0U;
    if ((brk_still >= 3U) || ((now_ms - brk_t0) > BRK_SETTLE_MS))
    {
      float dx = p.x_mm - brk_p0.x_mm;
      float dy = p.y_mm - brk_p0.y_mm;
      float d = sqrtf((dx * dx) + (dy * dy));
      float yaw = p.heading_deg - brk_p0.heading_deg;
      uint32_t t = now_ms - brk_t0;

      while (yaw > 180.0f)  { yaw -= 360.0f; }
      while (yaw < -180.0f) { yaw += 360.0f; }
      yaw = fabsf(yaw);
      if (brk_kind == 1U)
      {
        float v0 = fabsf(brk_p0.v_mm_s);
        dbg_printf("[brake] straight: v0 %ld mm/s -> %ld mm, %lu ms, decel %ld mm/s^2 "
                   "(guard assumes %ld; set MAZE_GUARD_BRAKE_MM_S2 ~ 0.7 x measured)\r\n",
                   (long)lroundf(v0), (long)lroundf(d), (unsigned long)t,
                   (long)((d > 1.0f) ? lroundf((v0 * v0) / (2.0f * d)) : -1L),
                   (long)lroundf(MAZE_GUARD_BRAKE_MM_S2));
      }
      else
      {
        float w0 = fabsf(brk_p0.w_dps);
        dbg_printf("[brake] pivot: w0 %ld deg/s -> %ld deg, %lu ms, decel %ld deg/s^2 "
                   "(guard assumes %ld; set MAZE_GUARD_BRAKE_DEG_S2 ~ 0.7 x measured)\r\n",
                   (long)lroundf(w0), (long)lroundf(yaw), (unsigned long)t,
                   (long)((yaw > 0.5f) ? lroundf((w0 * w0) / (2.0f * yaw)) : -1L),
                   (long)lroundf(MAZE_GUARD_BRAKE_DEG_S2));
      }
      brk_phase = 0U;
    }
    return 1U;
  }
  return 0U;
}

/* TEMPORARY bring-up counters (read over SWD; not printed anywhere).  They
 * exist to answer "which branch of the tracking loop actually ran" without
 * guessing from the 1 Hz line.  Remove once the path tracking is validated. */
static volatile uint32_t dbg_cycles;     /* PID task iterations               */
static volatile uint32_t dbg_stop_ev;    /* STOP event consumed               */
static volatile uint32_t dbg_newpath_ev; /* NEW_PATH event consumed           */
static volatile uint32_t dbg_pops;       /* successful q_path gets            */
static volatile uint32_t dbg_arrived;    /* waypoint judged already reached   */
static volatile uint32_t dbg_track;      /* tracking law executed             */

/* ========================================================================== */
/* Task 1: PID + Motor (10 ms)                                                */
/* ========================================================================== */
static void pid_motor_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  path_point_t wp;
  path_tracker_t tracker = { 0.0f, 0U };   /* speed ramp state; reset at every motor stop */
  uint8_t  have_wp = 0U;
  uint8_t  stopped = 1U;
  uint32_t now_ms;
  uint32_t stop_seen = nav_stop_snapshot();   /* last STOP generation handled */
  (void)argument;

  path_tracker_reset(&tracker);

  dbg_task_started("pidMotor", APP_PERIOD_FAST_MS, APP_PRIO_PID_MOTOR, APP_STK_PID_MOTOR);

  /* REFACTOR A4: the IWDG starts here, after the boot sequence (which has
   * multi-second HAL_Delay()s), and is fed only from this loop - and only when
   * every monitored task has checked in (wdg.h). */
  wdg_start();

  /* 每个 10 ms 周期的固定顺序（顺序本身就是设计）：
   *   1. 收事件（STOP / NEW_PATH）
   *   2. 看当前航点到没到，到了就取下一个
   *   3. path.c 算出本周期想要的左右轮 rpm
   *   4. 问防撞门"这个动作允许吗"（不通过就停车并清空路径）
   *   5. 允许才写电机；不允许绝不能"先写再说"
   * 第 4 步在读 PID 之前，是因为它检查的是"将要做的动作"，不是"已经做的动作"。 */
  for (;;)
  {
    uint32_t nav_flags;

    tick += APP_PERIOD_FAST_MS;
    timing_begin(APP_TIMING_PID_MOTOR, APP_PERIOD_FAST_MS * 1000U);
    now_ms = HAL_GetTick();

    /* Consume the one-shot navigation notifications.
     *
     * THE TRAP: osEventFlagsWait() returns the flag word on success but a
     * NEGATIVE osStatus_t on "nothing pending" (osErrorResource = -3 =
     * 0xFFFFFFFD, or osErrorTimeout = -2 = 0xFFFFFFFE when a timeout was given).
     * Those error codes live in the same uint32_t as the flags, and
     * 0xFFFFFFFD & 0x0001 == 1, so testing the result with & alone reports a
     * STOP on every single call - which is exactly what happened on hardware:
     * stop_ev == cycles, the motor was stopped every cycle and the car never
     * moved.  Any CMSIS-RTOS2 error code has bit31 set, while event flags only
     * use the low 24 bits, so mask the error case away first. */
    nav_flags = osEventFlagsWait(evt_nav, (uint32_t)APP_NAV_EVT_NEW_PATH,
                                 osFlagsWaitAny, 0U);

    if ((nav_flags & 0x80000000U) != 0U)
    {
      nav_flags = 0U;   /* error code, not a flag word: nothing happened */
    }

    /* STOP is read from the generation counter (REFACTOR A3), so this task no
     * longer clears the flag PathGen is waiting on. */
    if (nav_stopped_since(stop_seen) != 0U)
    {
      stop_seen = nav_stop_snapshot();
      have_wp = 0U;
      stopped = 1U;
      motor_stop();
      brk_phase = 0U;   /* STOP also aborts a brake test */
      dbg_stop_ev++;
    }
    else if ((nav_flags & (uint32_t)APP_NAV_EVT_NEW_PATH) != 0U)
    {
      /* A new path replaced the old one.  Drop the waypoint this task is
       * currently following, otherwise the car would finish tracking the OLD
       * path before noticing the new command.  `stopped` is left alone and the
       * queue get below takes the new first waypoint in this same cycle, so
       * there is no unnecessary brake between retargets. */
      have_wp = 0U;
      dbg_newpath_ev++;
    }

    /* ---- bench burst: open-loop drive, wheels off the ground -------------- */
    if (((bench_duty_l != 0) || (bench_duty_r != 0)) &&
        ((int32_t)(bench_deadline_ms - HAL_GetTick()) > 0))
    {
      have_wp = 0U;   /* cancel tracking; the queue keeps its waypoints */
      stopped = 1U;
      motor_set_duty_percent(bench_duty_l, bench_duty_r);
      bench_latched = 1U;
    }
    else if (bench_latched != 0U)
    {
      /* Burst finished (timeout or 'x').  Stop here, once, so the PWM really goes
       * to zero instead of holding the last CCR value. */
      bench_duty_l = 0;
      bench_duty_r = 0;
      bench_latched = 0U;
      have_wp = 0U;
      stopped = 1U;
      motor_stop();
      dbg_printf("[bench] burst done, motor stopped\r\n");
    }

    /* ---- brake test ('w' / 'q'): see brake_test_step() -------------------- */
    if (brk_req != 0U)
    {
      if (brk_req == 3U)
      {
        if (brk_phase != 0U)   /* 'x': abort */
        {
          brk_phase = 0U;
          motor_stop();
          dbg_printf("[brake] aborted\r\n");
        }
      }
      else if ((nav_run_active != 0U) || (bench_latched != 0U) || (brk_phase != 0U))
      {
        dbg_printf("[brake] refused: a run, bench burst or test is active\r\n");
      }
      else
      {
        brk_kind = brk_req;
        brk_phase = 1U;
        brk_t0 = now_ms;
        (void)osMessageQueueReset(q_path);
        dbg_printf("[brake] %s for %lu ms, then motor_stop() - guard NOT active\r\n",
                   (brk_kind == 1U) ? "straight at cruise" : "pivot", (unsigned long)BRK_RUN_MS);
      }
      brk_req = 0U;
    }
    if (brk_phase != 0U)
    {
      have_wp = 0U;      /* no waypoint is taken while the test owns the motor */
      stopped = 1U;
      (void)brake_test_step(now_ms);
    }

    {
      pose_t pose;

      pose_get(&pose);
      dbg_cycles++;

      /* 1. Is the waypoint we are following already reached? */
      if ((have_wp != 0U) && (path_arrived(&pose, &wp) != 0U))
      {
        path_note_reached();
        have_wp = 0U;
        dbg_arrived++;

        if (path_is_final(&wp) != 0U)
        {
          path_note_finished();
          /* A maze run is planned one leg at a time: this is the wake-up the
           * PathGen task is waiting for.  For a 'G' path nobody waits on it,
           * and a flag nobody reads is harmless. */
          (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_LEG_DONE);
          guard_req_v_mm_s = 0.0f;
          guard_req_w_dps = 0.0f;
        }
      }

      /* 2. Take the next waypoint.  The loop matters: a 100 mm waypoint can
       * already be inside PATH_ARRIVE_MM right after the previous one, and
       * braking for one cycle at every step would make the car judder along the
       * whole path.  Consecutive waypoints are consumed in the SAME cycle, so
       * the motor outputs are never zeroed between two pieces of one path. */
      if ((have_wp == 0U) && (brk_phase == 0U))
      {
        while (osMessageQueueGet(q_path, &wp, NULL, 0U) == osOK)
        {
          uint32_t depth = osMessageQueueGetCount(q_path);

          dbg_pops++;
          if (depth > rtos_stats.q_path_peak)
          {
            rtos_stats.q_path_peak = depth;
          }

          if (path_arrived(&pose, &wp) == 0U)
          {
            have_wp = 1U;
            break;
          }

          /* Already inside the arrival radius: skip it. */
          path_note_reached();
          if (path_is_final(&wp) != 0U)
          {
            path_note_finished();
            /* Same notification as the normal arrival path: a leg whose final
             * waypoint was already reached (a very short leg) must still wake
             * the planner, otherwise the run sits there until its timeout. */
            (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_LEG_DONE);
            guard_req_v_mm_s = 0.0f;
            guard_req_w_dps = 0.0f;
            break;
          }
        }
      }

      if (have_wp != 0U)
      {
        int16_t rpm_l = 0;
        int16_t rpm_r = 0;
        float   req_v = 0.0f;
        float   req_w = 0.0f;
        uint8_t allowed = 1U;

        path_track_step_rate(&tracker, &pose, &wp, &rpm_l, &rpm_r);

        /* Publish the request BEFORE the gate: the guard checks the motion the
         * car is about to be commanded to make, not the motion it made last
         * cycle.  The LiDAR task reads these two values. */
        maze_motion_from_rpm(rpm_l, rpm_r, &req_v, &req_w);
        guard_req_v_mm_s = req_v;
        guard_req_w_dps = req_w;

        /* ---- collision gate (every motion mode) --------------------------
         * 2026-11-28: this used to be armed by 'M' only, on the reasoning that
         * 'G' should keep the exact behaviour it had before the guard existed.
         * A 'G 0 1400' then drove into a wall at full speed.  Both modes now
         * arm it, so an unguarded waypoint follower no longer exists.  While
         * armed, a verdict older than MAZE_GUARD_MAX_AGE_MS is not permission -
         * it is silence (LiDAR stopped, stream lost, task starved) - and
         * silence means stop. */
        if (maze_guard_armed() != 0U)
        {
          uint32_t g_age = 0xFFFFFFFFU;
          int32_t  g = maze_guard_last(HAL_GetTick(), &g_age);

          if ((g != (int32_t)LIDAR_GUARD_ALLOW) || (g_age > MAZE_GUARD_MAX_AGE_MS))
          {
            allowed = 0U;

            if (guard_block_reported == 0U)
            {
              guard_block_reported = 1U;
              maze_note_blocked();
              (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_BLOCKED);
              dbg_printf("[guard] veto: result %d age %lu ms -> stopped\r\n",
                         (int)g, (unsigned long)g_age);
            }
          }
          else
          {
            guard_block_reported = 0U;
          }
        }

        if (allowed != 0U)
        {
          motor_set_target_rpm(rpm_l, rpm_r);
          stopped = 0U;
          dbg_track++;

          /* One PID step, one CCR write - never split across a blocking call
           * (CODING_STANDARDS 1.2.2).  The feedback is the value the Pose task
           * published on the previous 10 ms edge, i.e. at most one period old.
           *
           * motor_update() is deliberately NOT called while idle: with a zero
           * target the PID would drive the PWM against the coasting wheels
           * (feedback != 0), i.e. actively brake instead of leaving the outputs
           * at 0.  "PWM to 0 within one period" (CODING_STANDARDS 3.3) requires
           * the outputs to be written by motor_stop() and left alone. */
          motor_update(encoder_left_rpm(), encoder_right_rpm());
        }
        else
        {
          /* The gate's own comment: every non-ALLOW result must be executed as
           * a stop by the control task.  The waypoint is dropped so that this
           * task cannot resume the same leg behind the planner's back, and the
           * rest of the leg is discarded as well: leaving it in Q_Path would
           * let the next cycle pick up the following waypoint and drive on,
           * which is the exact opposite of what a veto means.  This is the same
           * clear Q_Path that 'S' performs, and the planner performs it again
           * when it wakes on BLOCKED - the action is idempotent. */
          have_wp = 0U;
          (void)osMessageQueueReset(q_path);
          motor_stop();
          stopped = 1U;
          /* No longer requesting that motion; the guard keeps checking the
           * still-measured speed, which is exactly what the module documents. */
          guard_req_v_mm_s = 0.0f;
          guard_req_w_dps = 0.0f;

          /* A veto ends a 'G' run for good, and the "ran out of waypoints"
           * branch cannot release the guard from here (stopped is already 1),
           * so do it now - otherwise the guard would stay armed with the car
           * parked, which also keeps the panel's config page locked out. */
          if (guard_run_owner == 0U)
          {
            maze_guard_arm(0U);
          }
        }
      }
      else if (stopped == 0U)
      {
        /* No waypoint left: stop, once. */
        motor_stop();
        stopped = 1U;
        guard_req_v_mm_s = 0.0f;
        guard_req_w_dps = 0.0f;

        /* A 'G' run ends exactly here (nothing consumes LEG_DONE in that mode),
         * so this is the one place that can release a guard armed by 'G'.
         * A maze run must stay armed between its legs, which is why the owner
         * has to be asked instead of disarming unconditionally. */
        if (guard_run_owner == 0U)
        {
          maze_guard_arm(0U);
        }
      }
    }

    /* Every path above that stops the motors sets `stopped`; the speed ramp
     * must start again from 0 after any of them (STOP, veto, bench, end of
     * path).  A NEW_PATH retarget leaves `stopped` alone, so the continuous
     * planner's horizon refresh does not re-ramp a car that is rolling. */
    if (stopped != 0U)
    {
      path_tracker_reset(&tracker);
    }
    nav_pivot_holds = tracker.pivot_holds;

    /* REFACTOR A2 (2026-12-07): the safety supervisor (safety.c) is decoupled
     * from the running firmware at the operator's request - no stamps, no stall
     * samples, no automatic stop.  The module and its host test stay, so it can
     * be wired back in once it has been validated on its own. */

    /* REFACTOR A4: feed the IWDG only if every monitored task checked in. */
    (void)wdg_service(osKernelGetTickCount());

    timing_end(APP_TIMING_PID_MOTOR);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_PID_MOTOR, tick, APP_PERIOD_FAST_MS);
  }
}

/* ========================================================================== */
/* Task 2: IMU acquisition (event: TIM6 semaphore)                            */
/* ========================================================================== */
static void imu_task(void *argument)
{
  (void)argument;

  dbg_task_started("imuAcq", 0U, APP_PRIO_IMU, APP_STK_IMU);

  for (;;)
  {
    /* The ONLY reason this task exists in this shape: the sample must happen in
     * task context so the bus mutex can be held across the transfer. */
    if (osSemaphoreAcquire(sem_imu, APP_IMU_WAIT_MS) == osOK)
    {
      (void)imu_sample_once();   /* failures are counted inside imu.c */
    }
    else
    {
      /* No tick for 100 ms: TIM6 has stopped.  Counted so it cannot hide. */
      rtos_stats.imu_wait_timeouts++;
    }
    wdg_checkin(WDG_TASK_IMU);
  }
}

/* ========================================================================== */
/* Task 3: Pose estimation (10 ms)                                            */
/* ========================================================================== */
static void pose_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  (void)argument;

  dbg_task_started("pose", APP_PERIOD_FAST_MS, APP_PRIO_POSE, APP_STK_POSE);

  for (;;)
  {
    tick += APP_PERIOD_FAST_MS;
    timing_begin(APP_TIMING_POSE, APP_PERIOD_FAST_MS * 1000U);
    wdg_checkin(WDG_TASK_POSE);

    /* Console 'c' asked for a zero.  Done HERE, not in the console handler,
     * because this task is the only owner of the encoder counters: zeroing them
     * from another task could tear a 32-bit total that is being accumulated. */
    if (g_pose_reset_req != 0U)
    {
      g_pose_reset_req = 0U;
      pose_reset();
      dbg_printf("[enc] zeroed at this pose\r\n");
    }

    pose_update(APP_PERIOD_FAST_MS);

    timing_end(APP_TIMING_POSE);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_POSE, tick, APP_PERIOD_FAST_MS);
  }
}

/* ========================================================================== */
/* Task 4: LiDAR processing (event: Q_Lidar)                                  */
/* ========================================================================== */
static void lidar_task(void *argument)
{
  lidar_block_desc_t desc;
  lidar_result_t     result;
  (void)argument;

  dbg_task_started("lidarProc", 0U, APP_PRIO_LIDAR, APP_STK_LIDAR);

  for (;;)
  {
    /* The 100 ms guard is NOT a poll: it exists so the stream watchdog inside
     * lidar_parser_service() still runs when the sensor goes silent (e.g. the
     * SCAN command was lost at power-up).  In normal operation it never fires.
     */
    osStatus_t st = osMessageQueueGet(q_lidar, &desc, NULL, APP_Q_LIDAR_GUARD_MS);

    wdg_checkin(WDG_TASK_LIDAR);

    if (st == osOK)
    {
      uint32_t depth = osMessageQueueGetCount(q_lidar);

      rtos_stats.blocks_consumed++;
      if (depth > rtos_stats.q_lidar_peak)
      {
        rtos_stats.q_lidar_peak = depth;
      }

      lidar_parser_process(&desc, &result);
      result.tick = osKernelGetTickCount();

      if (result.parse_us > rtos_stats.max_parse_us)
      {
        rtos_stats.max_parse_us = result.parse_us;
      }
      if (result.handover_us > rtos_stats.max_handover_us)
      {
        rtos_stats.max_handover_us = result.handover_us;
      }
    }
    else
    {
      rtos_stats.parser_idle_wakeups++;
    }

    /* ---- collision guard: evaluated here, not in the control task ---------
     * 【中文】防撞门在这里算，不在 10 ms 控制任务里算，理由是"已测的余量"：
     * 控制任务实测 WCET 11 µs / 10 ms，而扫 360 个方向 + 双精度三角函数
     * （这块 FPU 只有单精度，double 走软浮点）会吃掉大量时间且不可预测。
     * 本任务本来就拥有 360 格地图（不用加锁），周期约 22 ms，
     * 算完只发布"允许/禁止 + 时刻"，控制任务每拍读一次即可。
     * 代价是判定最多旧 22 ms——所以读的时候超过 150 ms 的判定按"禁止"处理。
     * lidar_guard_evaluate() walks 360 bearings with double-precision maths,
     * which is soft-float on this FPU.  The control task has an 11 us WCET
     * inside a 10 ms period; giving it a 360-bin sweep would trade a measured
     * margin for an unmeasured one.  This task already owns the scan (so the
     * snapshot needs no critical section), runs at ~22 ms, and only PUBLISHES a
     * verdict that the 10 ms task applies every cycle.
     *
     * Only while a maze run is armed: outside one, 'G' behaves exactly as it
     * did before this feature existed. */
    {
      uint8_t map_on = ogm_stream_armed();
      uint8_t guard_on = maze_guard_armed();

      /* The two are INDEPENDENT on purpose.  The field currently drives with
       * the guard BYPASSED ('u', self-occlusion), and tying the map to the
       * guard would mean no map on the only configuration that can drive. */
      if ((map_on != 0U) || (guard_on != 0U))
      {
        pose_t   p;
        uint32_t t_guard = DWT->CYCCNT;

        pose_get(&p);
        lidar_get_scan_aged(guard_dist, guard_age, guard_ret);

        /* ---- map feed: filtered scan -> OGM ----------------------------
         * A maze run has configured the window (maze_ogm_window -> ogm_begin)
         * before arming the stream, so the frame matches the pose.  The cost is
         * measured into the 1 Hz MAP field; the plan budgets 150 us per block
         * and the first board session must confirm it. */
        if (map_on != 0U)
        {
          uint32_t t_map = DWT->CYCCNT;

          lidar_get_quality(map_qual);
          scan_filter_apply(guard_dist, guard_age, guard_ret, map_qual,
                            map_dist, map_ret, &map_filter_stats);
          ogm_update_sliced(&p, map_dist, guard_age, map_ret,
                            HAL_GetTick(), map_slice, 4U);
          map_slice = (uint8_t)((map_slice + 1U) & 3U);
          ogm_note_update_us(cyc_to_us(DWT->CYCCNT - t_map));
        }

        if (guard_on != 0U)
        {
          (void)maze_guard_evaluate(&p, guard_req_v_mm_s, guard_req_w_dps,
                                    guard_dist, guard_age, guard_ret, HAL_GetTick());
          maze_note_guard_us(cyc_to_us(DWT->CYCCNT - t_guard));
        }
      }
    }

    /* ---- ICP tracker: every APP_ICP_PERIOD_MS, after a fresh block -------- */
    if (icp_reset_req != 0U)
    {
      icp_reset_req = 0U;
      icp_track_reset();
    }
    if ((st == osOK) && ((HAL_GetTick() - icp_last_ms) >= APP_ICP_PERIOD_MS))
    {
      pose_t     p;
      icp_pose_t odom;
      icp_pose_t corr;
      icp_fuse_t f;
      uint8_t    apply = icp_apply;
      uint32_t   t_icp = DWT->CYCCNT;
      uint32_t   us;

      icp_last_ms = HAL_GetTick();
      pose_get(&p);
      if (p.valid != 0U)
      {
        /* Own snapshot: guard_* belongs to this task, and refreshing it here
         * costs one copy; the guard above has already used it. */
        lidar_get_scan_aged(guard_dist, guard_age, guard_ret);
        odom.x_mm = p.x_mm;
        odom.y_mm = p.y_mm;
        odom.theta_deg = p.heading_deg;
        f = icp_track_step(guard_dist, guard_age, guard_ret, (uint8_t)MAZE_LIDAR_CW_FLAG,
                           &odom, apply, &corr);
        if ((apply != 0U) && (f != ICP_FUSE_REJECT))
        {
          pose_correct(corr.x_mm, corr.y_mm, corr.theta_deg);
        }
        us = cyc_to_us(DWT->CYCCNT - t_icp);
        icp_us_last = us;
        if (us > icp_us_max)
        {
          icp_us_max = us;
        }
      }
    }

    lidar_parser_service();
  }
}

/* ========================================================================== */
/* Task 5: Path generation (event: Q_Cmd)                                     */
/* ========================================================================== */
/* A command taken out of Q_Cmd while a maze run was in progress is stashed
 * here and re-executed by the main loop, so the meaning of a command is
 * decided in exactly one place (this task) even though the run had to end
 * first. */
static cmd_msg_t pending_cmd;
static uint8_t   has_pending_cmd;

/* Waypoints of one maze leg.  Static: 16 x 8 bytes must not go on the stack. */
static path_point_t maze_pts[Q_PATH_CAPACITY];

/* Push one leg into Q_Path.  Returns 0 when every point was accepted. */
static uint8_t maze_emit_leg(const path_point_t *pts, int n)
{
  int i;

  (void)osMessageQueueReset(q_path);
  path_note_generated((uint32_t)n);

  for (i = 0; i < n; i++)
  {
    if (osMessageQueuePut(q_path, &pts[i], 0U, APP_Q_PATH_PUT_TMO_MS) != osOK)
    {
      path_note_put_timeout();
      rtos_stats.q_path_timeout++;
      (void)osMessageQueueReset(q_path);
      nav_raise_stop();
      dbg_printf("[maze] Q_Path full after %d/%d points, leg abandoned\r\n", i, n);
      return 1U;
    }
  }

  /* Fill first, notify second: the controller outranks this task, so it could
   * otherwise wake up to NEW_PATH and find the queue empty. */
  (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_NEW_PATH);
  return 0U;
}

/* Non-blocking: is a command waiting?  Stashed, never interpreted here. */
static uint8_t maze_take_command(void)
{
  cmd_msg_t cmd;

  if (osMessageQueueGet(q_cmd, &cmd, NULL, 0U) != osOK)
  {
    return 0U;
  }
  pending_cmd = cmd;
  has_pending_cmd = 1U;
  return 1U;
}

/* ========================================================================== */
/* Continuous run (maze.h section 7): A* + smoothing + receding horizon       */
/* ========================================================================== */
/* Measured planning cost, for the 1 Hz line (MZ: ... pu<last>/<max> us). */
static volatile uint32_t cont_plan_us_last;
static volatile uint32_t cont_plan_us_max;

/* Replace Q_Path with a fresh horizon.  The scheduler is locked for the
 * reset + puts (16 non-blocking copies, a few tens of microseconds) so the
 * PID task can never observe the half-filled queue and brake for one period
 * between two pieces of the same path.  Nothing in here may block: every put
 * has timeout 0, and the queue was just emptied, so none can fail. */
static uint8_t maze_emit_horizon(const path_point_t *pts, uint16_t n, uint8_t retarget)
{
  uint16_t i;
  uint8_t  ok = 1U;

  (void)osKernelLock();
  (void)osMessageQueueReset(q_path);
  for (i = 0U; i < n; i++)
  {
    if (osMessageQueuePut(q_path, &pts[i], 0U, 0U) != osOK)
    {
      ok = 0U;
      break;
    }
  }
  (void)osKernelUnlock();

  path_note_generated((uint32_t)n);
  if (ok == 0U)
  {
    path_note_put_timeout();
    rtos_stats.q_path_timeout++;
  }
  /* Retarget only when the PATH changed: on a plain refill the controller's
   * current carrot is still on the path and dropping it would gain nothing. */
  if (retarget != 0U)
  {
    (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_NEW_PATH);
  }
  return ok;
}

/* Bring the car to rest without ending the run: empty queue + retarget makes
 * the PID task take its "no waypoint left: stop, once" branch. */
static void maze_cont_halt(void)
{
  (void)osMessageQueueReset(q_path);
  (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_NEW_PATH);
}

/* 【中文】连续模式主循环，每 MAZE_CONT_PERIOD_MS 一圈：
 *   1. 有新命令 -> 结束本趟（和逐段模式同样的约定）
 *   2. 观测（只更新边图，给回退用）
 *   3. maze_plan_continuous()：A* + 平滑 + 迟滞 -> 前方 16 个点
 *   4. 路径变了就换（NEW_PATH），没变但队列快空了就续上
 *   5. 等 200 ms 或事件：STOP 结束；防撞门否决 -> 降速重规划；
 *      8 s 没走出 50 mm -> 当作否决处理
 * 返回 1 = 本趟已结束（任何原因）；0 = 交给逐段模式（flood_nav）接着跑。 */
static uint8_t maze_run_continuous(uint32_t *abandoned)
{
  uint32_t nopath = 0U;
  uint32_t progress_ms = HAL_GetTick();
  uint32_t calm_ms = HAL_GetTick();
  uint32_t waited_ms = 0U;
  float    anchor_x;
  float    anchor_y;
  uint32_t scale_pct = 100U;
  uint8_t  last_oc = 0xFFU;
  uint8_t  last_or = 0xFFU;
  uint8_t  last_ow = 0xFFU;
  uint8_t  last_oo = 0xFFU;

  {
    pose_t p0;

    pose_get(&p0);
    anchor_x = p0.x_mm;
    anchor_y = p0.y_mm;
  }
  maze_cont_reset();
  maze_cont_set_speed_scale(1.0f);
  cont_scale_pct = 100U;
  dbg_printf("[cont] continuous: A* + smoothing, replan %u ms, cruise %u mm/s\r\n",
             (unsigned)MAZE_CONT_PERIOD_MS, (unsigned)PATH_V_MAX_MM_S);

  for (;;)
  {
    pose_t             pose;
    maze_cont_info_t   info;
    maze_cont_result_t r;
    uint16_t           n = 0U;
    uint32_t           t0;
    uint32_t           us;
    uint32_t           flags;
    uint32_t           now;
    uint8_t            refused = 0U;

    /* 1. Any command ends the run; path_task re-executes it from pending_cmd. */
    if (maze_take_command() != 0U)
    {
      dbg_printf("[maze] interrupted by a new command, run ends\r\n");
      maze_stop(MAZE_STATE_IDLE);
      return 1U;
    }
    if (run_stop_requested() != 0U)
    {
      maze_cont_halt();
      maze_stop(MAZE_STATE_IDLE);
      dbg_printf("[maze] run stopped on request\r\n");
      return 1U;
    }

    /* 2. Edge map (only the fallback planner reads it).  Logged on change. */
    pose_get(&pose);
    taskENTER_CRITICAL();
    lidar_get_scan_aged(obs_dist, obs_age, obs_ret);
    taskEXIT_CRITICAL();
    (void)maze_observe_scan(&pose, obs_dist, obs_age, obs_ret);
    {
      uint8_t oc = 0U;
      uint8_t orow = 0U;
      uint8_t ow = 0U;
      uint8_t oo = 0U;

      if ((maze_observe_last(&oc, &orow, &ow, &oo) != 0U) && ((ow | oo) != 0U) &&
          ((oc != last_oc) || (orow != last_or) || (ow != last_ow) || (oo != last_oo)))
      {
        last_oc = oc;
        last_or = orow;
        last_ow = ow;
        last_oo = oo;
        dbg_printf("[maze] obs @%u,%u wall=%s%s%s%s open=%s%s%s%s\r\n",
                   (unsigned)oc, (unsigned)orow,
                   ((ow & 1U) != 0U) ? "N" : "-", ((ow & 2U) != 0U) ? "E" : "-",
                   ((ow & 4U) != 0U) ? "S" : "-", ((ow & 8U) != 0U) ? "W" : "-",
                   ((oo & 1U) != 0U) ? "N" : "-", ((oo & 2U) != 0U) ? "E" : "-",
                   ((oo & 4U) != 0U) ? "S" : "-", ((oo & 8U) != 0U) ? "W" : "-");
      }
    }

    /* 3. Plan, measured.  This is the number B7 asks for (A* < 20 ms). */
    t0 = DWT->CYCCNT;
    r = maze_plan_continuous(&pose, maze_pts, (uint16_t)MAZE_CONT_HORIZON, &n, &info);
    us = cyc_to_us(DWT->CYCCNT - t0);
    cont_plan_us_last = us;
    if (us > cont_plan_us_max)
    {
      cont_plan_us_max = us;
    }

    switch (r)
    {
      case MAZE_CONT_FINISHED:
        maze_stop(MAZE_STATE_DONE);
        dbg_printf("[maze] goal reached and stopped (continuous)\r\n");
        return 1U;

      case MAZE_CONT_ERROR:
        maze_cont_halt();
        maze_stop(MAZE_STATE_ERROR);
        dbg_printf("[cont] planning failed: no map cell for this pose\r\n");
        return 1U;

      case MAZE_CONT_FALLBACK:
        dbg_printf("[cont] OGM not usable (A* %ld) - leg planner takes over\r\n",
                   (long)info.astar);
        return 0U;

      case MAZE_CONT_NO_PATH:
        maze_cont_halt();
        if (nopath == 0U)
        {
          dbg_printf("[cont] A* has no route (expanded %u) - stopped, waiting for the map\r\n",
                     (unsigned)info.expanded);
        }
        if (++nopath >= (uint32_t)MAZE_CONT_NO_PATH_LIMIT)
        {
          dbg_printf("[cont] still no route after %lu plans - leg planner takes over\r\n",
                     (unsigned long)nopath);
          return 0U;
        }
        osDelay(MAZE_CONT_PERIOD_MS);
        continue;

      case MAZE_CONT_HOLD:
        /* The kept path is blocked and the only fresh plan turns the car
         * round: stop and confirm it over MAZE_CONT_FLIP_CONFIRM plans
         * before pivoting.  Bounded by maze.c (it adopts on the last one). */
        maze_cont_halt();
        dbg_printf("[cont] path blocked, U-turn plan held %u/%u\r\n",
                   (unsigned)info.hold, (unsigned)MAZE_CONT_FLIP_CONFIRM);
        osDelay(MAZE_CONT_PERIOD_MS);
        continue;

      case MAZE_CONT_WAIT:
        /* At the goal centre and still braking: bounded, like the leg mode. */
        waited_ms += APP_PERIOD_SLOW_MS;
        if (waited_ms > MAZE_LEG_TIMEOUT_MS)
        {
          maze_cont_halt();
          maze_stop(MAZE_STATE_TIMEOUT);
          dbg_printf("[maze] never settled at the goal centre\r\n");
          return 1U;
        }
        osDelay(APP_PERIOD_SLOW_MS);
        continue;

      case MAZE_CONT_DRIVE:
      default:
        nopath = 0U;
        waited_ms = 0U;
        /* A STOP that arrived while A* was running must win over this plan
         * (REFACTOR A3): never emit a horizon after it. */
        if (nav_stopped_since(run_stop_snap) != 0U)
        {
          break;   /* the check after the wait below ends the run */
        }
        if ((info.changed != 0U) ||
            (osMessageQueueGetCount(q_path) < (uint32_t)MAZE_CONT_REFILL_AT))
        {
          path_note_plan(maze_pts, n);
          if (maze_emit_horizon(maze_pts, n, info.changed) == 0U)
          {
            dbg_printf("[cont] Q_Path refused a point\r\n");
          }
        }
        if (info.changed != 0U)
        {
          dbg_printf("[cont] path %u pts, %lu mm left%s | cost kept %ld new %ld%s | %u arcs, %u expanded, %u walls, %lu us\r\n",
                     (unsigned)info.path_points, (unsigned long)info.remaining_mm,
                     (info.ends_at_goal != 0U) ? "" : " (truncated)",
                     (info.cost_kept == PSM_COST_BLOCKED) ? -1L : (long)info.cost_kept,
                     (info.cost_new == PSM_COST_BLOCKED) ? -1L : (long)info.cost_new,
                     (info.tabu != 0U) ? " tabu" : "",
                     (unsigned)info.arcs, (unsigned)info.expanded,
                     (unsigned)info.walls_painted, (unsigned long)us);
        }
        break;
    }

    /* 4. Progress watchdog: 50 mm in MAZE_CONT_STUCK_MS, or it is stuck. */
    now = HAL_GetTick();
    {
      float dx = pose.x_mm - anchor_x;
      float dy = pose.y_mm - anchor_y;

      if (((dx * dx) + (dy * dy)) > (50.0f * 50.0f))
      {
        anchor_x = pose.x_mm;
        anchor_y = pose.y_mm;
        progress_ms = now;
      }
    }
    if ((now - progress_ms) > MAZE_CONT_STUCK_MS)
    {
      dbg_printf("[cont] no progress for %lu ms\r\n", (unsigned long)MAZE_CONT_STUCK_MS);
      refused = 1U;
    }

    /* 5. Wait one period, or less if something happens. */
    if (refused == 0U)
    {
      flags = osEventFlagsWait(evt_nav,
                               (uint32_t)APP_NAV_EVT_STOP |
                               (uint32_t)APP_NAV_EVT_LEG_DONE |
                               (uint32_t)APP_NAV_EVT_BLOCKED,
                               osFlagsWaitAny, MAZE_CONT_PERIOD_MS);
      if ((flags & 0x80000000U) != 0U)
      {
        flags = 0U;   /* timeout: the normal re-plan tick */
      }
      if (run_stop_requested() != 0U)
      {
        maze_cont_halt();
        maze_stop(MAZE_STATE_IDLE);
        dbg_printf("[maze] run stopped on request\r\n");
        return 1U;
      }
      if ((flags & (uint32_t)APP_NAV_EVT_BLOCKED) != 0U)
      {
        refused = 1U;
      }
    }

    now = HAL_GetTick();
    if (refused != 0U)
    {
      /* The guard stopped the car (it has already cleared Q_Path), or the car
       * is stuck.  The OGM sees whatever the guard saw, so drop the kept path,
       * slow down, give the map a moment, and plan again from here. */
      (void)osEventFlagsClear(evt_nav, (uint32_t)APP_NAV_EVT_BLOCKED);
      guard_block_reported = 0U;
      maze_cont_halt();
      maze_cont_reset();
      maze_cont_note_refused();
      scale_pct = (scale_pct * 60U) / 100U;
      if (scale_pct < 40U)
      {
        scale_pct = 40U;
      }
      maze_cont_set_speed_scale((float)scale_pct / 100.0f);
      cont_scale_pct = scale_pct;

      if (++(*abandoned) >= (uint32_t)MAZE_MAX_ABANDONS)
      {
        maze_stop(MAZE_STATE_BLOCKED);
        dbg_printf("[maze] giving up after %lu refusals\r\n", (unsigned long)*abandoned);
        return 1U;
      }
      if (*abandoned >= (uint32_t)MAZE_CONT_REFUSE_HANDOVER)
      {
        dbg_printf("[cont] %lu refusals - leg planner takes over (pivots at cell centres)\r\n",
                   (unsigned long)*abandoned);
        maze_cont_set_speed_scale(1.0f);
        cont_scale_pct = 100U;
        return 0U;
      }
      dbg_printf("[cont] refused (%lu) - speed %lu%%, replanning\r\n",
                 (unsigned long)*abandoned, (unsigned long)scale_pct);
      osDelay(MAZE_CONT_REFUSE_WAIT_MS);
      progress_ms = HAL_GetTick();
      calm_ms = progress_ms;
      continue;
    }

    /* Governor recovery: +10 % for every 2 s without a refusal. */
    if ((scale_pct < 100U) && ((now - calm_ms) > 2000U))
    {
      scale_pct += 10U;
      if (scale_pct > 100U)
      {
        scale_pct = 100U;
      }
      maze_cont_set_speed_scale((float)scale_pct / 100.0f);
      cont_scale_pct = scale_pct;
      calm_ms = now;
    }
  }
}

/* ========================================================================== */
/* Maze run - Task 5 owns the planner, so it owns the run                     */
/* ========================================================================== */
/*   observe -> plan -> Q_Path -> wait for LEG_DONE | STOP | BLOCKED -> repeat
 *
 * It stays inside this task instead of spawning a ninth thread because PathGen
 * is the documented seam for a planner (path.h 9.1): it already owns Q_Cmd and
 * Q_Path, and a second owner of either would be a protocol bug.  The price is
 * that a run blocks command handling - paid for by the two mechanisms below:
 *   - the planner polls Q_Cmd at every leg boundary, so 'M'/'G' are not lost;
 *   - 'S' and 'Z' ALSO raise STOP straight from the BT RX task (cmd_sink), so
 *     an emergency stop never waits for a leg to finish.
 * A run is one leg at a time on purpose: the guard's verdict and the map's
 * observations are then re-read between legs, which is what makes a wall
 * discovered mid-run change the next target instead of the next run. */
/* 【中文】一趟迷宫任务的主循环。每一圈做四件事：
 *   1. 观测：拿最新一帧雷达 + 当前位姿，判定当前格的四条边（maze_observe_scan）
 *   2. 规划：flood_nav 给出"下一段路"（maze_plan_leg），一般只有 1~2 个点
 *   3. 下发：把这一段塞进 Q_Path，等 PID 任务走完
 *   4. 等待：LEG_DONE 继续下一段；BLOCKED 说明防撞门拒绝了，
 *      把这条边记成墙、重新规划；超时同理。这样"撞墙一次"只损失一段路，
 *      而不是整趟任务——这是实车探索迷宫的关键。
 * 控制在调用它的任务里，而不是单开第 9 个线程：PathGen 本来就独占
 * Q_Cmd/Q_Path，再开一个写者只会引入新的竞态。 */
static void maze_run(const cmd_msg_t *start)
{
  flood_nav_config_t cfg;
  const ui_config_t *uc;
  uint32_t waited_ms = 0U;
  uint32_t abandoned = 0U;   /* legs the guard refused in this run */
  uint8_t  run_over = 0U;    /* the continuous loop already ended the run */

  /* The field geometry is a runtime parameter now: it comes from the OLED/keys
   * editor (ui_config.c), with the compiled-in teaching cross as the fallback
   * preset.  A bare 'M' therefore means "run with the stored configuration",
   * and 'M <col> <row>' overrides only the exit cell. */
  uc = ui_config_get();
  ui_config_to_flood(uc, &cfg);

  if ((start->x_mm != 0) || (start->y_mm != 0))
  {
    cfg.goal.col = (uint16_t)start->x_mm;
    cfg.goal.row = (uint16_t)start->y_mm;
  }

  if (maze_begin(&cfg) != 0)
  {
    dbg_printf("[maze] rejected map %ux%u cell %lu mm, goal %lu,%lu\r\n",
               (unsigned)cfg.cols, (unsigned)cfg.rows,
               (unsigned long)cfg.cell_mm,
               (unsigned long)cfg.goal.col, (unsigned long)cfg.goal.row);
    return;
  }

  dbg_printf("[maze] run %ux%u cell %lu mm (%s): start %lu,%lu heading %u -> goal %lu,%lu\r\n",
             (unsigned)cfg.cols, (unsigned)cfg.rows,
             (unsigned long)cfg.cell_mm,
             ui_config_preset_name(uc->preset),
             (unsigned long)cfg.start.col, (unsigned long)cfg.start.row,
             (unsigned)cfg.initial_heading,
             (unsigned long)cfg.goal.col, (unsigned long)cfg.goal.row);

  /* Say where the map came from.  The return leg (brief 5b) is exactly a second
   * run over the map the first one built, so "carried over" vs "starts empty"
   * is the line that tells an operator whether the two legs were joined up -
   * and, on the field, whether a 'Z' or a power cycle broke the chain. */
  {
    maze_stats_t ms0;

    maze_get_stats(&ms0);
    dbg_printf("[maze] map: %lu edges %s\r\n",
               (unsigned long)ms0.edges_known,
               (ms0.map_carried != 0U) ? "carried over from the previous run" :
                                         "starts empty (new field or pose zeroed)");
  }

  /* Configure the OGM window.  This MUST happen before the guard is armed: the
   * LiDAR task only writes the grid while the guard is armed, so this is the
   * quiescent moment.  A different field clears the grid; the same field keeps
   * it, which is what makes the return leg plan on the outward leg's map. */
  {
    ogm_config_t oc;
    uint8_t      clipped = 0U;

    if (maze_ogm_window(&oc, &clipped) == 0)
    {
      if (ogm_begin(&oc) != 0)
      {
        dbg_printf("[ogm] window rejected (%ux%u)\r\n",
                   (unsigned)oc.window.cols, (unsigned)oc.window.rows);
      }
      else
      {
        ogm_note_clipped(clipped);
        dbg_printf("[ogm] window %ld,%ld %ux%u @%umm%s\r\n",
                   (long)oc.window.min_x_mm, (long)oc.window.min_y_mm,
                   (unsigned)oc.window.cols, (unsigned)oc.window.rows,
                   (unsigned)OGM_RES_MM,
                   (clipped != 0U) ? " (clipped to the start end)" : "");
        /* The map stream is independent of the guard: with 'u' bypass the car
         * still builds the OGM (that is the only way to demo it on the current
         * self-occluding hardware). */
        ogm_stream_arm(1U);
      }
    }
  }

  (void)osEventFlagsClear(evt_nav, APP_NAV_EVT_BLOCKED | APP_NAV_EVT_LEG_DONE |
                                   APP_NAV_EVT_STOP);
  run_stop_snap = nav_stop_snapshot();   /* STOPs from here on end this run */
  guard_block_reported = 0U;
  guard_run_owner = 1U;
  nav_run_active = 1U;
  if (guard_bypass == 0U)
  {
    maze_guard_arm(1U);
    guard_wait_first_verdict("the first leg");
  }
  else
  {
    dbg_printf("[guard] BYPASS: running with no collision gate\r\n");
  }
  guard_block_reported = 0U;

  /* Continuous mode first (default since 2026-12-06).  It returns 0 only to
   * hand over to the leg loop below (no OGM, or A* without a route for 2 s);
   * the leg loop then runs flood_nav, because maze_plan_leg only uses A* in
   * MAZE_PLANNER_ASTAR mode. */
  if ((maze_planner() == (uint8_t)MAZE_PLANNER_CONT) &&
      (maze_run_continuous(&abandoned) != 0U))
  {
    run_over = 1U;
  }

  while (run_over == 0U)
  {
    pose_t            pose;
    maze_leg_result_t kind = MAZE_LEG_ERROR;
    uint32_t          flags;
    int               n;

    /* 1. Any command ends the run; path_task re-executes it from pending_cmd. */
    if (maze_take_command() != 0U)
    {
      dbg_printf("[maze] interrupted by a new command, run ends\r\n");
      maze_stop(MAZE_STATE_IDLE);
      break;
    }
    if (run_stop_requested() != 0U)
    {
      maze_stop(MAZE_STATE_IDLE);
      dbg_printf("[maze] run stopped on request\r\n");
      break;
    }

    /* 2. Fresh evidence, then plan.  The snapshot is copied under a critical
     *    section because this task can be preempted by the LiDAR task that owns
     *    the map (the same rule as the telemetry snapshot in bt_tx_task). */
    pose_get(&pose);
    taskENTER_CRITICAL();
    lidar_get_scan_aged(obs_dist, obs_age, obs_ret);
    taskEXIT_CRITICAL();
    (void)maze_observe_scan(&pose, obs_dist, obs_age, obs_ret);

    /* Say what the observation decided.  On 2026-11-28 the car drove one
     * perfect leg and then stopped with "no route" because that run's own
     * observations had walled four edges - and the log said nothing about
     * which ones, so the next session could only guess.  Bits are N/E/S/W. */
    {
      uint8_t oc = 0U;
      uint8_t orow = 0U;
      uint8_t ow = 0U;
      uint8_t oo = 0U;

      if ((maze_observe_last(&oc, &orow, &ow, &oo) != 0U) && ((ow | oo) != 0U))
      {
        dbg_printf("[maze] obs @%u,%u wall=%s%s%s%s open=%s%s%s%s\r\n",
                   (unsigned)oc, (unsigned)orow,
                   ((ow & 1U) != 0U) ? "N" : "-",
                   ((ow & 2U) != 0U) ? "E" : "-",
                   ((ow & 4U) != 0U) ? "S" : "-",
                   ((ow & 8U) != 0U) ? "W" : "-",
                   ((oo & 1U) != 0U) ? "N" : "-",
                   ((oo & 2U) != 0U) ? "E" : "-",
                   ((oo & 4U) != 0U) ? "S" : "-",
                   ((oo & 8U) != 0U) ? "W" : "-");
      }
    }

    n = maze_plan_leg(&pose, maze_pts, Q_PATH_CAPACITY, &kind);

    if (n < 0)
    {
      dbg_printf("[maze] planning failed: no map cell for this pose\r\n");
      maze_stop(MAZE_STATE_ERROR);
      break;
    }

    if (kind == MAZE_LEG_FINISHED)
    {
      maze_stop(MAZE_STATE_DONE);
      dbg_printf("[maze] goal %lu,%lu reached and stopped\r\n",
                 (unsigned long)cfg.goal.col, (unsigned long)cfg.goal.row);
      break;
    }
    if (kind == MAZE_LEG_NO_PATH)
    {
      maze_stop(MAZE_STATE_NO_PATH);
      dbg_printf("[maze] no route to %lu,%lu in the map as it stands\r\n",
                 (unsigned long)cfg.goal.col, (unsigned long)cfg.goal.row);
      break;
    }
    if (kind == MAZE_LEG_NEED_LOCATION)
    {
      maze_stop(MAZE_STATE_ERROR);
      dbg_printf("[maze] planner has no valid location\r\n");
      break;
    }
    if (kind == MAZE_LEG_WAIT)
    {
      /* At the goal centre but still rolling: let it settle, bounded. */
      waited_ms += APP_PERIOD_SLOW_MS;
      if (waited_ms > MAZE_LEG_TIMEOUT_MS)
      {
        maze_stop(MAZE_STATE_TIMEOUT);
        dbg_printf("[maze] never settled at the goal centre\r\n");
        break;
      }
      osDelay(APP_PERIOD_SLOW_MS);
      continue;
    }

    /* 3. Hand the leg to the controller.  Record the whole leg first: the queue
     *    is consumed as the car drives, so the dashboard needs this snapshot,
     *    not the shrinking queue. */
    path_note_plan(maze_pts, (uint16_t)n);
    if (nav_stopped_since(run_stop_snap) != 0U)
    {
      continue;   /* STOP arrived while planning: the loop top ends the run */
    }
    if (maze_emit_leg(maze_pts, n) != 0U)
    {
      maze_stop(MAZE_STATE_ERROR);
      break;
    }
    dbg_printf("[maze] leg -> %d,%d (%d waypoints)\r\n",
               (int)maze_pts[n - 1].x_mm, (int)maze_pts[n - 1].y_mm, n);

    /* 4. Wait for this leg.  The timeout covers "stuck against something the
     *    guard does not see", which the guard cannot report because it only
     *    vetoes motion, it does not judge progress. */
    flags = osEventFlagsWait(evt_nav,
                             (uint32_t)APP_NAV_EVT_STOP |
                             (uint32_t)APP_NAV_EVT_LEG_DONE |
                             (uint32_t)APP_NAV_EVT_BLOCKED,
                             osFlagsWaitAny, MAZE_LEG_TIMEOUT_MS);
    if (run_stop_requested() != 0U)
    {
      maze_stop(MAZE_STATE_IDLE);
      dbg_printf("[maze] run stopped on request\r\n");
      break;
    }

    if ((flags & 0x80000000U) != 0U)
    {
      /* No event at all: this leg made no measurable progress.  Two causes,
       * same response.  With the gate armed it is the car pressed against
       * something the guard cannot see; with guard_bypass set (debug) it is
       * the ONLY protection there is, and a car stalling against a wall must
       * not sit there until the battery dies.  Either way: blame the edge the
       * planner wanted and try a different one, bounded by MAZE_MAX_ABANDONS. */
      dbg_printf("[maze] leg timeout after %lu ms - replanning\r\n",
                 (unsigned long)MAZE_LEG_TIMEOUT_MS);

      if (maze_abandon_leg() != 0U)
      {
        dbg_printf("[maze] cell sealed after %u refusals, rerouting\r\n",
                   (unsigned)MAZE_FAIL_LIMIT);
      }
      (void)osEventFlagsClear(evt_nav, (uint32_t)APP_NAV_EVT_BLOCKED);
      guard_block_reported = 0U;

      if (++abandoned >= (uint32_t)MAZE_MAX_ABANDONS)
      {
        maze_stop(MAZE_STATE_TIMEOUT);
        dbg_printf("[maze] giving up after %lu abandoned legs\r\n",
                   (unsigned long)abandoned);
        break;
      }
      osDelay(APP_PERIOD_SLOW_MS);
      continue;
    }
    if ((flags & (uint32_t)APP_NAV_EVT_BLOCKED) != 0U)
    {
      /* The guard refused this leg's motion.  On an unknown map that is the
       * NORMAL first contact with a wall: the planner is optimistic until it
       * has evidence.  Ending the run here (the pre-2026-11-28 behaviour)
       * meant one wall ended the whole attempt, so instead record the refused
       * edge as a wall and plan again from where the car actually is.
       *
       * The flag MUST be cleared: leaving it set makes the next
       * osEventFlagsWait return immediately with the same BLOCKED and the loop
       * would spin without ever planning. */
      if (maze_abandon_leg() != 0U)
      {
        dbg_printf("[maze] cell sealed after %u refusals, rerouting\r\n",
                   (unsigned)MAZE_FAIL_LIMIT);
      }
      (void)osEventFlagsClear(evt_nav, (uint32_t)APP_NAV_EVT_BLOCKED);
      guard_block_reported = 0U;

      if (++abandoned >= (uint32_t)MAZE_MAX_ABANDONS)
      {
        maze_stop(MAZE_STATE_BLOCKED);
        dbg_printf("[maze] giving up after %lu refused legs\r\n",
                   (unsigned long)abandoned);
        break;
      }
      dbg_printf("[maze] leg refused by the guard (%lu) - replanning\r\n",
                 (unsigned long)abandoned);
      osDelay(APP_PERIOD_SLOW_MS);
      continue;
    }

    /* Nothing was refused and nothing stopped: LEG_DONE.  The car has just
     * driven across the edge the planner asked for, so record that as proof
     * it is open - before the next observation gets a chance to call it a
     * wall, which is exactly what happened on the first field run. */
    maze_note_traversed();

    waited_ms = 0U;   /* LEG_DONE: plan the next one */
  }

  /* Disarm before returning: from here on no mode is driving on a guard that
   * belongs to a run which has already ended, and no scan is integrated into a
   * map whose window may change on the next run. */
  ogm_stream_arm(0U);
  guard_run_owner = 0U;
  nav_run_active = 0U;
  maze_guard_arm(0U);
  guard_req_v_mm_s = 0.0f;
  guard_req_w_dps = 0.0f;

  {
    maze_stats_t ms;
    maze_get_stats(&ms);
    dbg_printf("[maze] summary: legs %lu this run / %lu total | obs %lu (%lu wall) | guard %lu veto / %lu checks, wc %lu us | blocked %lu\r\n",
               (unsigned long)ms.run_legs, (unsigned long)ms.legs,
               (unsigned long)ms.observations, (unsigned long)ms.walls_seen,
               (unsigned long)ms.guard_stops, (unsigned long)ms.guard_checks,
               (unsigned long)ms.guard_us_max, (unsigned long)ms.blocked);
  }
}

static void path_task(void *argument)
{
  static path_point_t pts[Q_PATH_CAPACITY];
  cmd_msg_t cmd;
  (void)argument;

  dbg_task_started("pathGen", 0U, APP_PRIO_PATH, APP_STK_PATH);

  for (;;)
  {
    if (has_pending_cmd != 0U)
    {
      has_pending_cmd = 0U;
      cmd = pending_cmd;
    }
    else if (osMessageQueueGet(q_cmd, &cmd, NULL, osWaitForever) != osOK)
    {
      continue;
    }

    if (cmd.type == (uint8_t)CMD_TYPE_GO)
    {
      pose_t pose;
      int n;
      int i;
      uint8_t put_failed = 0U;

      pose_get(&pose);

      /* Axis-aligned path (Block 4.5 Part 2 slide 3): straight up the +y
       * corridor first, then one 90 degree turn, then along the x corridor.
       * A straight line would make the car turn first and drive diagonally,
       * which is not the demonstrated path shape.  Until odometry is
       * calibrated, pose is (0,0) at boot, so this is "where we think we are"
       * to the commanded point.  No obstacle avoidance - that belongs to the
       * final development block (CODING_STANDARDS 9.1). */
      n = path_generate_manhattan((int16_t)lroundf(pose.x_mm),
                                  (int16_t)lroundf(pose.y_mm),
                                  cmd.x_mm, cmd.y_mm, pts, Q_PATH_CAPACITY);
      if (n < 0)
      {
        /* Does not fit in Q_Path: refuse rather than emit a partial path that
         * would silently stop the car in the middle of the field. */
        rtos_stats.q_path_timeout++;
        dbg_printf("[nav] G %d %d: path does not fit in Q_Path (%d)\r\n",
                   (int)cmd.x_mm, (int)cmd.y_mm, n);
        continue;
      }

      /* 'G' is guarded from 2026-11-28 (it was not, and a 1.4 m run drove into
       * a wall).  Arm first and wait for a verdict, exactly like a maze leg:
       * arming without waiting would make the control task veto on its first
       * cycle simply because no verdict exists yet.  Nothing is armed here if
       * the path does not fit, because that case returned above. */
      (void)osEventFlagsClear(evt_nav, APP_NAV_EVT_BLOCKED);
      guard_block_reported = 0U;
      if (guard_bypass == 0U)
      {
        maze_guard_arm(1U);
        guard_wait_first_verdict("the 'G' run");
      }
      else
      {
        dbg_printf("[guard] BYPASS: 'G' run accepted with no collision gate\r\n");
      }
      guard_block_reported = 0U;

      /* A new target replaces the old one entirely.  The queue is filled FIRST
       * and the notification is raised afterwards, so the PID task can never
       * wake up to "new path" and find Q_Path still empty (it is the higher
       * priority of the two). */
      (void)osMessageQueueReset(q_path);
      path_note_generated((uint32_t)n);

      for (i = 0; i < n; i++)
      {
        /* Producer blocks with a timeout: waypoints must not be dropped, but a
         * stuck consumer must not hang PathGen either (CODING_STANDARDS 2.2). */
        if (osMessageQueuePut(q_path, &pts[i], 0U, APP_Q_PATH_PUT_TMO_MS) != osOK)
        {
          path_note_put_timeout();
          rtos_stats.q_path_timeout++;
          put_failed = 1U;
          break;
        }
      }

      if (put_failed == 0U)
      {
        (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_NEW_PATH);
      }

      if (put_failed != 0U)
      {
        dbg_printf("[nav] Q_Path full after %d/%d points, path abandoned\r\n", i, n);
        (void)osMessageQueueReset(q_path);
        nav_raise_stop();
      }
      else
      {
        dbg_printf("[nav] G %d %d accepted, %d waypoints\r\n",
                   (int)cmd.x_mm, (int)cmd.y_mm, n);
      }
    }
    else if (cmd.type == (uint8_t)CMD_TYPE_MAZE)
    {
      /* 'M' / 'M <col> <row>': let flood_nav plan the route and the LiDAR guard
       * gate it.  maze_run() returns when the goal is reached, a command
       * arrives, the guard vetoes or the leg times out - all of which leave the
       * car stopped and the reason printed. */
      maze_run(&cmd);
    }
    else if (cmd.type == (uint8_t)CMD_TYPE_STOP)
    {
      (void)osMessageQueueReset(q_path);
      nav_raise_stop();
      path_note_aborted();
      /* An explicit stop ends whatever owned the guard.  The control task also
       * disarms when it runs out of waypoints, but that branch does not run if
       * the car was already stopped, so a stop must release it here too. */
      guard_run_owner = 0U;
      maze_guard_arm(0U);
      dbg_printf("[nav] STOP: Q_Path cleared, PWM to 0\r\n");
    }
    else if (cmd.type == (uint8_t)CMD_TYPE_ZERO)
    {
      /* Bluetooth counterpart of the console 'c' key, so an untethered run can
       * be re-zeroed between attempts without a power cycle (which would cost
       * a Bluetooth re-pair in front of the examiner).  Same order as 'c':
       * stop first, then ask the Pose task - the only owner of the encoder
       * totals - to zero, so a torn 32-bit total cannot happen. */
      (void)osMessageQueueReset(q_path);
      nav_raise_stop();
      path_note_aborted();
      guard_run_owner = 0U;
      maze_guard_arm(0U);
      /* The pose origin is about to move to wherever the car is standing, so
       * every edge in the kept map is suddenly in the wrong place.  Drop it
       * here, in the planner's own task: maze_forget_map() must not be called
       * from the command sink, which runs at a lower priority and could be
       * preempted in the middle of the update. */
      maze_forget_map();
      /* The OGM is anchored to the same pose frame; the origin is moving, so
       * its cells are wrong in exactly the same way.  Cleared here, before the
       * Pose task publishes the new origin. */
      ogm_forget();
      g_pose_reset_req = 1U;
      icp_reset_req = 1U;   /* the ICP reference is in the old frame */
      dbg_printf("[nav] ZERO: Q_Path cleared, pose + encoders will zero, maze map dropped\r\n");
    }
    else
    {
      /* CMD_TYPE_QUERY.  The "A G ..." / "E ..." reply belongs to the BT TX
       * task; bt_rx.h states that wiring the replies is a later step, and this
       * task must not print without being asked.  Nothing to do here yet. */
    }
  }
}

/* ========================================================================== */
/* Task 6: BT RX (event: UART5 semaphore)                                     */
/* ========================================================================== */
static void bt_rx_task(void *argument)
{
  (void)argument;

  dbg_task_started("btRx", 0U, APP_PRIO_BT_RX, APP_STK_BT_RX);

  for (;;)
  {
    /* The guard timeout also drives the "re-arm request" repair path inside
     * bt_rx_process() when the UART reported an error (CODING_STANDARDS 5.2). */
    (void)osSemaphoreAcquire(sem_bt_rx, APP_BT_RX_GUARD_MS);
    wdg_checkin(WDG_TASK_BT_RX);
    (void)bt_rx_process();
  }
}

/* ========================================================================== */
/* Task 7: BT TX + debug console (50 ms)                                      */
/* ========================================================================== */
static void console_poll(void)
{
  uint8_t ch = 0U;

  if (HAL_UART_Receive(&huart2, &ch, 1U, 0U) != HAL_OK)
  {
    return;
  }

  if ((ch == (uint8_t)'s') || (ch == (uint8_t)'S'))
  {
    lidar_request_stop();
    dbg_printf("[cmd] s -> stopping LiDAR\r\n");
  }
  else if ((ch == (uint8_t)'g') || (ch == (uint8_t)'G'))
  {
    lidar_request_resume();
    dbg_printf("[cmd] g -> restarting LiDAR\r\n");
  }
  else if ((ch == (uint8_t)'f') || (ch == (uint8_t)'F'))
  {
    bench_duty_l = (int8_t)BENCH_DUTY_PCT;
    bench_duty_r = (int8_t)BENCH_DUTY_PCT;
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] both forward %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'b') || (ch == (uint8_t)'B'))
  {
    bench_duty_l = (int8_t)(-BENCH_DUTY_PCT);
    bench_duty_r = (int8_t)(-BENCH_DUTY_PCT);
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] both reverse %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'l') || (ch == (uint8_t)'L'))
  {
    /* Left channel ONLY.  Which physical wheel moves tells us which timer
     * channel is wired, which is what decides whether the fix for an inverted
     * wheel is BOARD_MOTOR_RIGHT_INVERT or the left channel's pin swap. */
    bench_duty_l = (int8_t)BENCH_DUTY_PCT;
    bench_duty_r = 0;
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] LEFT channel only %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'r') || (ch == (uint8_t)'R'))
  {
    bench_duty_l = 0;
    bench_duty_r = (int8_t)BENCH_DUTY_PCT;
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] RIGHT channel only %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'x') || (ch == (uint8_t)'X'))
  {
    /* Only clears the request: the PID task performs the actual motor_stop()
     * on its next 10 ms cycle, so the motor keeps a single owner. */
    bench_duty_l = 0;
    bench_duty_r = 0;
    brk_req = 3U;   /* also aborts a running brake test */
    dbg_printf("[bench] stop requested\r\n");
  }
  else if ((ch == (uint8_t)'w') || (ch == (uint8_t)'W'))
  {
    brk_req = 1U;
  }
  else if ((ch == (uint8_t)'j') || (ch == (uint8_t)'J'))
  {
    /* ICP correction on/off.  Off (SHADOW) is the default: matched and
     * reported, the pose is not touched.  Toggle between runs, not during. */
    icp_apply = (icp_apply != 0U) ? 0U : 1U;
    icp_reset_req = 1U;   /* start a fresh chain in the new mode */
    dbg_printf("[icp] %s\r\n", (icp_apply != 0U)
               ? "APPLY: ICP corrects the pose (pose_correct)"
               : "SHADOW: ICP measured only, pose = odometry");
  }
  else if ((ch == (uint8_t)'q') || (ch == (uint8_t)'Q'))
  {
    brk_req = 2U;
  }
  else if ((ch == (uint8_t)'u') || (ch == (uint8_t)'U'))
  {
    /* Same toggle as the Bluetooth 'U' command (CMD_TYPE_BYPASS). */
    guard_toggle_bypass();
  }
  else if ((ch == (uint8_t)'a') || (ch == (uint8_t)'A'))
  {
    /* A* probe: plan from the current pose to the goal cell on the OGM that is
     * being built, print the result and the cost, and DO NOT MOVE.  This is
     * the "parallel" half of decision D3: A* is observable on the field without
     * putting the single proven flood_nav run at risk.  The actual planner
     * switch stays off until A* wins on the host (it does) and on the field.
     *
     * It runs in this task, the LiDAR task may write the grid underneath it -
     * a diagnostic torn read is acceptable, a control-loop one would not be. */
    pose_t       p;
    float        gx = 0.0f;
    float        gy = 0.0f;
    astar_point_t apts[16];
    uint16_t     an = 0U;
    astar_stats_t ast;
    uint32_t     t0 = DWT->CYCCNT;

    pose_get(&p);
    if ((ogm_valid() == 0U) || (maze_goal_point(&gx, &gy) != 0))
    {
      dbg_printf("[astar] no OGM yet: run a maze once so the map exists\r\n");
    }
    else
    {
      astar_result_t ar = astar_plan_ogm((int32_t)lroundf(p.x_mm),
                                         (int32_t)lroundf(p.y_mm),
                                         (int32_t)lroundf(gx), (int32_t)lroundf(gy),
                                         apts, (uint16_t)(sizeof(apts) / sizeof(apts[0])),
                                         &an, &ast);
      uint32_t us = cyc_to_us(DWT->CYCCNT - t0);
      uint16_t i;

      dbg_printf("[astar] %s: %u pts, %u cells, %u expanded, %lu mm, %lu us%s\r\n",
                 astar_result_text(ar), (unsigned)an, (unsigned)ast.path_cells,
                 (unsigned)ast.expanded, (unsigned long)ast.path_len_mm,
                 (unsigned long)us, (ast.truncated != 0U) ? " (truncated)" : "");
      for (i = 0U; (i < an) && (i < 8U); i++)
      {
        dbg_printf("[astar]   %u: %ld,%ld\r\n", (unsigned)i,
                   (long)apts[i].x_mm, (long)apts[i].y_mm);
      }
    }
  }
  else if ((ch == (uint8_t)'p') || (ch == (uint8_t)'P'))
  {
    /* Planner switch, cycles C(ontinuous, default) -> F(lood_nav legs) ->
     * A(* legs) -> C.  It does not move the car by itself: the next run (or,
     * for F/A, the next leg) uses the selected planner.  C and A fall back to
     * flood_nav when the OGM is not ready. */
    uint8_t cur = maze_planner();
    uint8_t next = (cur == (uint8_t)MAZE_PLANNER_CONT) ? (uint8_t)MAZE_PLANNER_FLOOD :
                   ((cur == (uint8_t)MAZE_PLANNER_FLOOD) ? (uint8_t)MAZE_PLANNER_ASTAR :
                                                          (uint8_t)MAZE_PLANNER_CONT);

    maze_set_planner(next);
    dbg_printf("[plan] %s\r\n",
               (next == (uint8_t)MAZE_PLANNER_CONT)  ? "C: continuous A* + smoothing (next run)" :
               (next == (uint8_t)MAZE_PLANNER_FLOOD) ? "F: flood_nav legs (11-28 behaviour)" :
                                                      "A: A* legs, stop-and-go");
  }
  else if ((ch == (uint8_t)'c') || (ch == (uint8_t)'C'))
  {
    /* Zero the odometry - via the command queue, not by poking the Pose task's
     * request directly.  'Z' over Bluetooth already travels this path, and
     * since 2026-11-29 it also drops the kept maze map (the pose origin moves,
     * so the map is in the wrong place).  Going through cmd_sink() means the
     * console key and the radio command cannot drift apart.
     *
     * The Pose task still owns the encoder counters (CODING_STANDARDS 0.3):
     * cmd_sink only raises the request, exactly as before. */
    cmd_msg_t z;

    memset(&z, 0, sizeof(z));
    z.type = (uint8_t)CMD_TYPE_ZERO;
    if (cmd_sink(&z) == BT_OK)
    {
      dbg_printf("[enc] zero queued (pose + both encoder totals, maze map dropped)\r\n");
    }
    else
    {
      dbg_printf("[enc] zero refused: Q_Cmd full\r\n");
    }
  }
  else if ((ch == (uint8_t)'e') || (ch == (uint8_t)'E'))
  {
    /* Raw encoder readout for the 1.000 m calibration and the direction check.
     * Reads the software totals, which only the Pose task writes; a single
     * aligned 32-bit read cannot tear, so no lock is needed for a display. */
    pose_t p;
    imu_sample_t s;

    pose_get(&p);
    imu_get(&s);
    dbg_printf("[enc] L=%ld R=%ld cnt | rpm %d/%d | x=%ld y=%ld | h=%ld gyro=%ld (x0.1deg)\r\n",
               (long)encoder_left_total(), (long)encoder_right_total(),
               (int)encoder_left_rpm(), (int)encoder_right_rpm(),
               (long)lroundf(p.x_mm), (long)lroundf(p.y_mm),
               (long)lroundf(p.heading_deg * 10.0f),
               (long)lroundf(s.heading_deg * 10.0f));
  }
  else if ((ch == (uint8_t)'h') || (ch == (uint8_t)'H') || (ch == (uint8_t)'?'))
  {
    dbg_printf("[cmd] s=stop lidar g=restart lidar f/b=both fwd/rev "
               "l/r=left/right only x=stop c=zero enc+map e=read enc i=prio demo d=i2c scan "
               "m=maze run k=key probe a=A* probe p=planner C/F/A "
               "w/q=brake test straight/pivot (floor, 1 m clear) j=ICP shadow/apply "
               "u=collision gate bypass (UNSAFE) h=help\r\n");
  }
  else if ((ch == (uint8_t)'k') || (ch == (uint8_t)'K'))
  {
    /* Key probe: print the raw state of the four UI keys so the wiring can be
     * identified by pressing them (buttons.h).  Toggles, so 'k' turns it off. */
    buttons_set_probe((buttons_get_probe() != 0U) ? 0U : 1U);
    dbg_printf("[btn] probe %s\r\n", (buttons_get_probe() != 0U) ? "ON" : "off");
    if (buttons_get_probe() != 0U)
    {
      dbg_printf("[btn] press each key; the line shows raw PREV NEXT SEL OK\r\n");
    }
  }
  else if ((ch == (uint8_t)'m') || (ch == (uint8_t)'M'))
  {
    /* Bench shortcut for the Bluetooth 'M' command: same message, same path
     * through Q_Cmd, so what is exercised here is what the radio exercises -
     * minus the radio.  Goal = the compiled default (the north arm). */
    cmd_msg_t m;

    memset(&m, 0, sizeof(m));
    m.type = (uint8_t)CMD_TYPE_MAZE;

    if (cmd_sink(&m) == BT_OK)
    {
      dbg_printf("[maze] M queued from the console (default goal)\r\n");
    }
    else
    {
      dbg_printf("[maze] M refused: Q_Cmd full\r\n");
    }
  }
  else if ((ch == (uint8_t)'i') || (ch == (uint8_t)'I'))
  {
    /* Role 5 evidence.  Raise-and-return: the demo runs in its own low-priority
     * tasks, so the console (and everyone else) keeps running. */
    demo_prio_start();
  }
  else if ((ch == (uint8_t)'d') || (ch == (uint8_t)'D'))
  {
    /* I2C address scan: answers "is the panel at 0x3D instead of 0x3C, or is
     * there nothing on the bus at all" without a logic analyser.  A one-byte
     * write is enough: a device that acknowledges is present, a NACK means the
     * address is empty.  Called from a task, so it takes the bus mutex once per
     * address exactly like any other transfer. */
    uint8_t  addr;
    uint8_t  probe = 0U;
    uint32_t found = 0U;

    dbg_printf("[i2c] scanning 0x08..0x77\r\n");
    for (addr = 0x08U; addr <= 0x77U; addr++)
    {
      /* REFACTOR A4: the full scan can exceed the IWDG timeout; this task
       * (BT TX, which runs the console) checks in per address. */
      wdg_checkin(WDG_TASK_BT_TX);
      if (i2c_bus_write(addr, &probe, 1U, 5U) == I2C_BUS_OK)
      {
        dbg_printf("[i2c]   found 0x%02X\r\n", (unsigned)addr);
        found++;
      }
    }
    dbg_printf("[i2c] %lu device(s)\r\n", (unsigned long)found);
  }
  else
  {
    /* ignore everything else, including terminal CR/LF */
  }
}

static void bt_tx_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  uint32_t slot = 0U;
  uint32_t stats_prev_bytes = 0U;
  uint32_t stats_prev_ms = HAL_GetTick();
  (void)argument;

  dbg_task_started("btTx", APP_PERIOD_SLOW_MS, APP_PRIO_BT_TX, APP_STK_BT_TX);

  for (;;)
  {
    tick += APP_PERIOD_SLOW_MS;
    timing_begin(APP_TIMING_BT_TX, APP_PERIOD_SLOW_MS * 1000U);

    console_poll();
    slot++;

    /* The 20 Hz safety supervisor that used to run here (it could end a run and
     * cut the PWM) is decoupled - REFACTOR A2, see the note in the PID task. */

    /* Slot policy: odd slots carry the 10 Hz binary data frame (the PC viewer
     * depends on that rate), even slots are free, and every 20th slot - always
     * even, so it can never collide - carries the 1 Hz statistics frame.
     * telemetry.c allows one UART5 transfer at a time, so a collision would
     * silently drop one of the two frames. */
    if ((slot % 2U) != 0U)
    {
      imu_sample_t sample;
      pose_t p;

      /* The LiDAR task is the only writer of the 360-bin map; a short critical
       * section gives a consistent snapshot (CODING_STANDARDS 1.5). */
      taskENTER_CRITICAL();
      lidar_get_scan(scan_frame, qual_frame);
      taskEXIT_CRITICAL();

      imu_get(&sample);

      /* The pose rides along with the scan so the PC console can draw the path
       * live.  pose_get() takes the same short critical section it always does,
       * and the frame stays well below the 115200 budget (740 B at ~10 Hz). */
      pose_get(&p);

      /* Non-blocking: if UART5 TX is still busy this frame is dropped and
       * counted by telemetry.c. */
      (void)telemetry_send_data(&sample, scan_frame,
                                (int16_t)lroundf(p.x_mm), (int16_t)lroundf(p.y_mm),
                                (uint8_t)((guard_bypass != 0U) ? 1U : 0U));
    }
    else if ((slot % (APP_STATUS_PERIOD_MS / APP_PERIOD_SLOW_MS)) != 0U)
    {
      /* Even slots that are not the stats slot: the NAV frame (telemetry.h),
       * i.e. the diagnosis data plus mirrored log lines, so an untethered run
       * leaves a record on the PC.  ~10 Hz, 47 B + up to 200 B of text. */
      static char           nav_log[TELEMETRY_NAV_LOG_MAX];
      static telemetry_nav_t nv;
      static maze_stats_t   mzs;
      imu_sample_t s;
      imu_stats_t  ist;
      pose_t       pp;
      int16_t      a;
      int16_t      b;
      uint16_t     ln;

      pose_get(&pp);
      imu_get(&s);
      imu_get_stats(&ist);
      maze_get_stats(&mzs);

      nv.t_ms = HAL_GetTick();
      nv.x_mm = (int16_t)lroundf(pp.x_mm);
      nv.y_mm = (int16_t)lroundf(pp.y_mm);
      nv.heading_cdeg = (int16_t)lroundf(pp.heading_deg * 100.0f);
      {
        float gz = s.gz_dps * 10.0f;
        nv.gz_ddps = (int16_t)((gz > 32767.0f) ? 32767 : ((gz < -32767.0f) ? -32767 : lroundf(gz)));
      }
      {
        float vv = pp.v_mm_s;
        float ww = pp.w_dps * 10.0f;
        nv.v_mm_s = (int16_t)((vv > 32767.0f) ? 32767 : ((vv < -32767.0f) ? -32767 : lroundf(vv)));
        nv.w_ddps = (int16_t)((ww > 32767.0f) ? 32767 : ((ww < -32767.0f) ? -32767 : lroundf(ww)));
      }
      motor_get_targets(&a, &b);
      nv.tgt_l = a;
      nv.tgt_r = b;
      nv.fb_l = encoder_left_rpm();
      nv.fb_r = encoder_right_rpm();
      motor_get_output(&a, &b);
      nv.pwm_l = a;
      nv.pwm_r = b;
      nv.maze_state = (uint8_t)maze_state_letter(mzs.state);
      nv.planner = maze_planner_letter();
      nv.flags = (uint8_t)(((guard_bypass != 0U) ? 0x01U : 0U) |
                           ((s.saturated != 0U) ? 0x02U : 0U) |
                           ((pp.heading_src != 0U) ? 0x04U : 0U) |
                           ((maze_guard_armed() != 0U) ? 0x08U : 0U) |
                           ((nav_run_active != 0U) ? 0x10U : 0U));
      nv.guard = (int8_t)mzs.guard_result;
      nv.plan_us = (uint16_t)((cont_plan_us_last > 65535U) ? 65535U : cont_plan_us_last);
      nv.plan_us_max = (uint16_t)((cont_plan_us_max > 65535U) ? 65535U : cont_plan_us_max);
      nv.gyro_sat = (uint16_t)((ist.saturated > 65535U) ? 65535U : ist.saturated);
      {
        uint32_t wu = motor_windup_holds();
        uint32_t ph = nav_pivot_holds;
        nv.windup = (uint16_t)((wu > 65535U) ? 65535U : wu);
        nv.pivot_holds = (uint16_t)((ph > 65535U) ? 65535U : ph);
      }
      {
        uint32_t qd = osMessageQueueGetCount(q_path);
        nv.q_path = (uint8_t)((qd > 255U) ? 255U : qd);
      }
      nv.goal_col = mzs.goal_col;
      nv.goal_row = mzs.goal_row;
      nv.scale_pct = (uint8_t)cont_scale_pct;

      /* Take log text only if the frame will actually go out, so a busy UART
       * never eats a line. */
      ln = 0U;
      if (telemetry_tx_idle() != 0U)
      {
        ln = log_bt_take(nav_log, (uint16_t)TELEMETRY_NAV_LOG_MAX);
      }
      (void)telemetry_send_nav(&nv, nav_log, (uint8_t)ln);
    }

    if ((slot % (APP_STATUS_PERIOD_MS / APP_PERIOD_SLOW_MS)) == 0U)
    {
      static lidar_stats_t ls;
      static imu_stats_t   is;
      static telemetry_stats_t ts;
      uint32_t now_ms = HAL_GetTick();
      uint32_t span_ms = now_ms - stats_prev_ms;
      uint32_t bps;

      if (span_ms == 0U)
      {
        span_ms = 1U;
      }

      lidar_get_stats(&ls);
      imu_get_stats(&is);
      telemetry_get_stats(&ts);

      bps = (uint32_t)(((uint64_t)(ls.bytes - stats_prev_bytes) * 1000U) / span_ms);
      stats_prev_bytes = ls.bytes;
      stats_prev_ms = now_ms;

      (void)telemetry_send_stats(ts.frames, bps, &ls, &is);
    }

    wdg_checkin(WDG_TASK_BT_TX);
    timing_end(APP_TIMING_BT_TX);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_BT_TX, tick, APP_PERIOD_SLOW_MS);
  }
}

/* ========================================================================== */
/* Task 8: OLED display + 1 Hz status block (50 ms)                           */
/* ========================================================================== */
static uint32_t status_prev_blocks;
static uint32_t status_prev_ms;
static uint32_t status_prev_samples;

/* "period_ms/jitter_us/wcet_us" for one periodic task, as CODING_STANDARDS 1.3
 * requires for EVERY periodic task (the 鎼? example only shows the motor one). */
static void fmt_timing(char *dst, uint32_t dst_len, uint32_t slot)
{
  uint32_t per_us = timing_pub[slot].period_us_max;

  (void)snprintf(dst, dst_len, "%lu.%02lu/%lu/%lu",
                 (unsigned long)(per_us / 1000U),
                 (unsigned long)((per_us % 1000U) / 10U),
                 (unsigned long)timing_pub[slot].jitter_us_max,
                 (unsigned long)timing_pub[slot].wcet_us_max);
}

/* One letter for the 1 Hz line and the panel: a maze run has six outcomes and
 * printing the enum would cost more than the information is worth. */
static char maze_state_letter(uint8_t state)
{
  switch (state)
  {
    case (uint8_t)MAZE_STATE_RUNNING: return 'R';
    case (uint8_t)MAZE_STATE_DONE:    return 'D';
    case (uint8_t)MAZE_STATE_BLOCKED: return 'B';
    case (uint8_t)MAZE_STATE_NO_PATH: return 'N';
    case (uint8_t)MAZE_STATE_TIMEOUT: return 'T';
    case (uint8_t)MAZE_STATE_ERROR:   return 'E';
    default:                          return '-';
  }
}

static void status_line_1hz(void)
{
  static lidar_stats_t   ls;
  static imu_stats_t     is;
  static i2c_bus_stats_t bs;
  static bt_rx_stats_t   br;
  static path_stats_t    ps;
  static log_stats_t     lg;
  static app_rtos_stats_t rs;
  static maze_stats_t    mz;
  static ogm_stats_t     og;
  pose_t p;

  uint32_t now_ms = HAL_GetTick();
  uint32_t span_ms = now_ms - status_prev_ms;
  uint32_t blk = 0U;
  uint32_t imu_hz = 0U;
  uint32_t hold_us;
  uint32_t per_us;
  int32_t  h10;

  if (span_ms == 0U)
  {
    span_ms = 1U;
  }

  lidar_get_stats(&ls);
  imu_get_stats(&is);
  i2c_bus_get_stats(&bs);
  bt_rx_get_stats(&br);
  path_get_stats(&ps);
  log_get_stats(&lg);
  app_rtos_get_stats(&rs);
  pose_get(&p);
  maze_get_stats(&mz);
  ogm_get_stats(&og);

  blk = (uint32_t)(((uint64_t)(ls.blocks - status_prev_blocks) * 1000U) / span_ms);
  status_prev_blocks = ls.blocks;

  /* CODING_STANDARDS 2.5: the IMU sample rate must be measurable (~100 Hz).
   * Measured as a delta, never assumed. */
  imu_hz = (uint32_t)(((uint64_t)(is.samples - status_prev_samples) * 1000U) / span_ms);
  status_prev_samples = is.samples;

  status_prev_ms = now_ms;

  /* ---- line 1: LiDAR, motor task, Q_Cmd, guard ------------------------- */
  per_us = rs.timing[APP_TIMING_PID_MOTOR].period_us_max;
  dbg_printf("[1s] L: blk%lu q%lu/%u p%lu | M: per%lu.%02lu jit%lu wc%lu | C: q%lu/%u | G: %lu/%d%s\r\n",
             (unsigned long)blk,
             (unsigned long)rs.q_lidar_peak,
             (unsigned)APP_Q_LIDAR_LEN,
             (unsigned long)rs.max_parse_us,
             (unsigned long)(per_us / 1000U),
             (unsigned long)((per_us % 1000U) / 10U),
             (unsigned long)rs.timing[APP_TIMING_PID_MOTOR].jitter_us_max,
             (unsigned long)rs.timing[APP_TIMING_PID_MOTOR].wcet_us_max,
             (unsigned long)osMessageQueueGetCount(q_cmd),
             (unsigned)APP_Q_CMD_LEN,
             (unsigned long)mz.guard_us_max,
             (int)mz.guard_result,
             (guard_bypass != 0U) ? " BP" : "");

  /* ---- line 2: pose, Q_Path, path progress, maze ----------------------- */
  h10 = (int32_t)lroundf(p.heading_deg * 10.0f);
  dbg_printf("[1s] P: eh%ld.%ld ex%ld ey%ld | QP: %lu | PATH: g%lu r%lu | MZ: %c%c %lu,%lu l%lu e%lu pu%lu/%lu | MAP: %s k%lu/%u o%lu s%lu u%lu\r\n",
             (long)(h10 / 10),
             (long)((h10 % 10 < 0) ? -(h10 % 10) : (h10 % 10)),
             (long)lroundf(p.x_mm),
             (long)lroundf(p.y_mm),
             (unsigned long)osMessageQueueGetCount(q_path),
             (unsigned long)ps.generated,
             (unsigned long)ps.reached,
             maze_state_letter(mz.state),
             (char)maze_planner_letter(),
             (unsigned long)mz.goal_col,
             (unsigned long)mz.goal_row,
             (unsigned long)mz.legs,
             (unsigned long)mz.edges_known,
             (unsigned long)cont_plan_us_last,
             (unsigned long)cont_plan_us_max,
             (og.valid != 0U) ? "on" : "--",
             (unsigned long)og.known,
             (unsigned)(og.cols * og.rows),
             (unsigned long)og.occupied,
             (unsigned long)(map_filter_stats.near_spikes + map_filter_stats.far_spikes),
             (unsigned long)og.us_max);

  /* ---- line 2b: the last planned leg, for the PC dashboard -------------- */
  {
    path_point_t plan[Q_PATH_CAPACITY];
    uint16_t pn = path_last_plan(plan, Q_PATH_CAPACITY);
    char plan_line[200];
    int off;

    if (pn == 0U)
    {
      dbg_printf("[1s] PLAN: --\r\n");
    }
    else
    {
      off = snprintf(plan_line, sizeof(plan_line), "[1s] PLAN: n%u", (unsigned)pn);
      for (uint16_t i = 0U; i < pn; i++)
      {
        int w = snprintf(&plan_line[off], sizeof(plan_line) - (size_t)off,
                         " %d,%d", (int)plan[i].x_mm, (int)plan[i].y_mm);

        if ((w < 0) || ((size_t)(off + w) >= sizeof(plan_line)))
        {
          break;
        }
        off += w;
      }
      dbg_printf("%s\r\n", plan_line);
    }
  }

  /* ---- line 3: I2C, heap, watchdog, IMU rate --------------------------- */
  hold_us = bs.hold_us_max;
  dbg_printf("[1s] I2C: ok%lu err%lu hold%lu.%lums | H: %lu/%u | WD: %u | IMU: %lu/s\r\n",
             (unsigned long)bs.ok,
             (unsigned long)bs.err,
             (unsigned long)(hold_us / 1000U),
             (unsigned long)((hold_us % 1000U) / 100U),
             (unsigned long)rs.heap_free,
             (unsigned)rs.heap_total,
             (unsigned)0U,   /* IWDG is not enabled yet - see HANDOVER section 7 */
             (unsigned long)imu_hz);

  /* ---- line 4: stacks, in the documented order ------------------------- */
  dbg_printf("[1s] STK: %lu %lu %lu %lu %lu %lu %lu %lu\r\n",
             (unsigned long)rs.stack_free[APP_TASK_PID_MOTOR],
             (unsigned long)rs.stack_free[APP_TASK_IMU],
             (unsigned long)rs.stack_free[APP_TASK_POSE],
             (unsigned long)rs.stack_free[APP_TASK_LIDAR],
             (unsigned long)rs.stack_free[APP_TASK_PATH],
             (unsigned long)rs.stack_free[APP_TASK_BT_RX],
             (unsigned long)rs.stack_free[APP_TASK_BT_TX],
             (unsigned long)rs.stack_free[APP_TASK_OLED]);

  /* ---- line 5+6: timing of all four periodic tasks (1.3) --------------- */
  {
    char t_motor[32];
    char t_pose[32];
    char t_bttx[32];
    char t_oled[32];

    fmt_timing(t_motor, sizeof(t_motor), APP_TIMING_PID_MOTOR);
    fmt_timing(t_pose, sizeof(t_pose), APP_TIMING_POSE);
    fmt_timing(t_bttx, sizeof(t_bttx), APP_TIMING_BT_TX);
    fmt_timing(t_oled, sizeof(t_oled), APP_TIMING_OLED);

    /* format per row: <key>period_ms/jitter_us/wcet_us */
    dbg_printf("[1s] T10: m%s p%s | ov m%lu p%lu\r\n",
               t_motor, t_pose,
               (unsigned long)rs.timing[APP_TIMING_PID_MOTOR].overruns,
               (unsigned long)rs.timing[APP_TIMING_POSE].overruns);

    dbg_printf("[1s] T50: b%s o%s | ov b%lu o%lu\r\n",
               t_bttx, t_oled,
               (unsigned long)rs.timing[APP_TIMING_BT_TX].overruns,
               (unsigned long)rs.timing[APP_TIMING_OLED].overruns);
  }

  /* ---- line 7: the failure counters CODING_STANDARDS 5.5 requires ------ */
  /* Label note: the old label "imu2" printed as "imu20" when the value was 0,
   * which reads like the number 20.  Renamed to iw (IMU wait timeouts). */
  dbg_printf("[1s] CNT: ql%lu qc%lu qpt%lu imu%lu bt(s%lu r%lu o%lu u%lu) log%lu iw%lu mz(b%lu s%lu o%lu nr%lu)\r\n",
             (unsigned long)rs.blocks_dropped,
             (unsigned long)rs.q_cmd_overwrite,
             (unsigned long)rs.q_path_timeout,
             (unsigned long)rs.imu_ticks_unused,
             (unsigned long)br.syntax_err,
             (unsigned long)br.range_err,
             (unsigned long)br.overlong,
             (unsigned long)br.uart_errors,
             (unsigned long)lg.drops,
             (unsigned long)rs.imu_wait_timeouts,
             (unsigned long)mz.blocked,
             (unsigned long)mz.guard_stops,
             (unsigned long)mz.observations,
             (unsigned long)mz.no_return_bins);

  /* ---- line 8: supervision - decoupled (REFACTOR A2, 2026-12-07) -------- *
   * The safety module is not fed and not consulted any more; the line stays so
   * the 1 Hz block keeps its shape for the PC tools. */
  dbg_printf("[1s] SAFE: off (safety supervisor decoupled)\r\n");
  {
    /* ICP: match / accept counts, mean accepted correction per step, and the
     * last ICP-minus-odometry difference.  "SHADOW" = measured, not applied. */
    icp_track_stats_t is;
    float n;

    icp_track_get_stats(&is);
    n = (is.accepted > 0U) ? (float)is.accepted : 1.0f;
    dbg_printf("[1s] ICP %s: run %lu ok %lu acc %lu rej %lu/%lu few %lu | mean %ld mm %ld cdeg | "
               "last d %ld,%ld mm %ld cdeg rmse %ld n %u %s | %lu/%lu us\r\n",
               (icp_apply != 0U) ? "APPLY" : "SHADOW",
               (unsigned long)is.runs, (unsigned long)is.matched, (unsigned long)is.accepted,
               (unsigned long)is.match_rejected, (unsigned long)is.fuse_rejected,
               (unsigned long)is.too_few,
               (long)lroundf(is.sum_abs_mm / n), (long)lroundf(100.0f * is.sum_abs_deg / n),
               (long)lroundf(is.last_dx_mm), (long)lroundf(is.last_dy_mm),
               (long)lroundf(100.0f * is.last_dth_deg), (long)lroundf(is.last.rmse_mm),
               (unsigned)is.last.used, icp_fuse_text((icp_fuse_t)is.last_fuse),
               (unsigned long)icp_us_last, (unsigned long)icp_us_max);
  }
}

/* ========================================================================== */
/* UI: four keys + the OLED configuration page (Task 8 owns the panel)        */
/* ========================================================================== */
/* The editor itself (menu.c) is HAL-free; this block is the glue: poll the
 * keys, feed the events, push only the rows that changed, and act on the
 * menu's decision.
 *
 * THE I2C BUDGET: a full frame is 8 pages x ~1.5 ms = ~12 ms of bus time.  The
 * status page can afford one page per slot because it changes slowly, but a
 * menu must react to a keypress immediately - so a changed row is pushed right
 * away, capped at UI_PUSH_MAX_PAGES per slot.  Entering the page therefore
 * takes at most two slots (100 ms) instead of holding the bus for 12 ms in one
 * go, which is what would push an IMU sample (100 Hz, same bus) out of its
 * deadline. */
#define UI_PAGE_STATUS   0U
#define UI_PAGE_CONFIG   1U
#define UI_PUSH_MAX_PAGES 3U

static menu_t  ui_menu;
static uint8_t ui_page;
static uint8_t ui_status_dirty;                       /* redraw the whole status page */
static char    ui_shown[MENU_LINES][MENU_LINE_LEN + 1U];   /* last pushed text */

/* Push at most UI_PUSH_MAX_PAGES changed rows.  ui_shown is only updated for the
 * rows actually pushed, so the rest go out on the next slot. */
static void ui_panel_push(void)
{
  uint8_t row;
  uint8_t pushed = 0U;

  for (row = 0U; (row < MENU_LINES) && (pushed < UI_PUSH_MAX_PAGES); row++)
  {
    if (strncmp(ui_shown[row], ui_menu.line[row], MENU_LINE_LEN) == 0)
    {
      continue;
    }
    (void)oled_show_text(row, 0U, ui_menu.line[row]);
    (void)oled_refresh_page(row);
    memcpy(ui_shown[row], ui_menu.line[row], MENU_LINE_LEN + 1U);
    pushed++;
  }
}

static void ui_invalidate(void)
{
  uint8_t row;

  for (row = 0U; row < MENU_LINES; row++)
  {
    ui_shown[row][0] = '\0';
  }
}

static void ui_enter_config(void)
{
  menu_init(&ui_menu, ui_config_get());
  ui_page = UI_PAGE_CONFIG;
  ui_invalidate();   /* every row is new: pushed 3 per slot, so 2-3 slots */
  dbg_printf("[ui] config page: %s %ux%u %umm start %u,%u exit %u,%u\r\n",
             ui_config_preset_name(ui_menu.cfg.preset),
             (unsigned)ui_menu.cfg.cols, (unsigned)ui_menu.cfg.rows,
             (unsigned)ui_menu.cfg.cell_mm,
             (unsigned)ui_menu.cfg.start_col, (unsigned)ui_menu.cfg.start_row,
             (unsigned)ui_menu.cfg.goal_col, (unsigned)ui_menu.cfg.goal_row);
}

static void ui_leave_config(void)
{
  ui_page = UI_PAGE_STATUS;
  ui_status_dirty = 1U;
}

/* Validate and persist the edited parameters.  Does NOT start a run any more
 * (2026-12-06): saving and driving away were one key press, so a config edit
 * on the bench could make the car leave the table.  Motion starts from ONE
 * deliberate action - OK on the status page, or Start in the web UI. */
static void ui_commit_config(void)
{
  const ui_config_t *committed;
  int rc;

  rc = ui_config_commit(&ui_menu.cfg);
  if (rc != (int)UI_CONFIG_OK)
  {
    ui_menu.error = (int8_t)rc;
    dbg_printf("[ui] config rejected: %s\r\n", ui_config_error_text(rc));
    return;
  }

  committed = ui_config_get();

#if UI_CONFIG_FLASH
  rc = ui_config_store_save(committed);
  if (rc != (int)UI_CONFIG_OK)
  {
    /* The RAM copy is already live, so the car can still run this session -
     * but the operator must be told the setting will not survive a power cut. */
    dbg_printf("[ui] saved to RAM only, flash write failed: %s\r\n",
               ui_config_error_text(rc));
  }
  else
  {
    dbg_printf("[ui] saved to flash\r\n");
  }
#else
  (void)rc;
  dbg_printf("[ui] flash persistence disabled, RAM only\r\n");
#endif

  dbg_printf("[ui] config %ux%u %umm start %u,%u exit %u,%u %s - press OK to start\r\n",
             (unsigned)committed->cols, (unsigned)committed->rows,
             (unsigned)committed->cell_mm,
             (unsigned)committed->start_col, (unsigned)committed->start_row,
             (unsigned)committed->goal_col, (unsigned)committed->goal_row,
             ui_config_preset_short(committed->preset));

  ui_leave_config();
}

/* Start a run with the stored configuration - the same message a bare 'M'
 * produces, so the panel and the radio share one path. */
static void ui_start_run(void)
{
  const ui_config_t *uc = ui_config_get();
  cmd_msg_t cmd;

  memset(&cmd, 0, sizeof(cmd));
  cmd.type = (uint8_t)CMD_TYPE_MAZE;

  if (cmd_sink(&cmd) != BT_OK)
  {
    dbg_printf("[ui] run not queued: command buffer full\r\n");
    return;
  }
  dbg_printf("[ui] run queued: %s %ux%u %umm exit %u,%u\r\n",
             ui_config_preset_short(uc->preset),
             (unsigned)uc->cols, (unsigned)uc->rows, (unsigned)uc->cell_mm,
             (unsigned)uc->goal_col, (unsigned)uc->goal_row);
}

/* Brief section 5e, "return to origin": run back to the START cell.
 *
 * It is the same message 'M <start col> <start row>' produces, so nothing new
 * happens in the planner - what makes it a RETURN is that the pose is not
 * zeroed, so maze_begin() carries the map over (maze.h, "the map survives a
 * run").  That is also why the goal has to be the configured start cell and not
 * (0, 0): the start cell is where the pose origin sits. */
static void ui_start_return(void)
{
  const ui_config_t *uc = ui_config_get();
  cmd_msg_t cmd;

  memset(&cmd, 0, sizeof(cmd));
  cmd.type = (uint8_t)CMD_TYPE_MAZE;
  cmd.x_mm = (int16_t)uc->start_col;
  cmd.y_mm = (int16_t)uc->start_row;

  if (cmd_sink(&cmd) != BT_OK)
  {
    dbg_printf("[ui] return not queued: command buffer full\r\n");
    return;
  }
  dbg_printf("[ui] return-to-origin queued: goal %u,%u (the map is kept)\r\n",
             (unsigned)uc->start_col, (unsigned)uc->start_row);
}

static void ui_handle_buttons(void)
{
  btn_id_t key;
  uint8_t  ev;

  while (buttons_pop(&key, &ev) != 0U)
  {
    if (ui_page == UI_PAGE_CONFIG)
    {
      menu_key(&ui_menu, key, ev);
    }
    else if ((key == BTN_OK) && (ev == BTN_EV_LONG))
    {
      /* Hold OK to configure.  Four keys have to carry start, stop, mode and
       * editing, so the status page uses: short OK = start, long OK = setup,
       * short SEL = stop.  The legend on the panel says so. */
      ui_enter_config();
    }
    else if ((key == BTN_OK) && (ev == BTN_EV_DOWN))
    {
      ui_start_run();
    }
    else if ((key == BTN_PREV) && (ev == BTN_EV_DOWN))
    {
      /* Status page only: PREV has no meaning outside the editor, so it carries
       * the "return to origin" function brief 5e asks for.  Nothing is zeroed,
       * so the run inherits the map - which is the whole point of a return. */
      ui_start_return();
    }
    else if ((key == BTN_SEL) && (ev == BTN_EV_DOWN))
    {
      /* The emergency stop has to be one unambiguous press from the panel:
       * reuse the same message a Bluetooth 'S' produces, so the planner, the
       * controller and the guard all take the path they already know. */
      cmd_msg_t stop;

      memset(&stop, 0, sizeof(stop));
      stop.type = (uint8_t)CMD_TYPE_STOP;
      (void)cmd_sink(&stop);
      dbg_printf("[ui] STOP from the panel\r\n");
    }
    else
    {
      /* PREV/NEXT have no meaning outside the editor (the potentiometer will
       * take the speed trim in WP6). */
    }
  }

  if (ui_page == UI_PAGE_CONFIG)
  {
    uint8_t action = menu_take_action(&ui_menu);

    if (action == (uint8_t)MENU_ACTION_SAVE_START)
    {
      ui_commit_config();   /* save only; OK on the status page starts the run */
    }
    else if (action == (uint8_t)MENU_ACTION_CANCEL)
    {
      dbg_printf("[ui] config cancelled, stored values kept\r\n");
      ui_leave_config();
    }
    else
    {
      /* nothing pending */
    }
  }
}

static void oled_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  uint32_t slot = 0U;
  (void)argument;

  dbg_task_started("oled", APP_PERIOD_SLOW_MS, APP_PRIO_OLED, APP_STK_OLED);

  for (;;)
  {
    uint8_t page = 0U;
    pose_t p;
    i2c_bus_stats_t bs;
    maze_stats_t mz;

    tick += APP_PERIOD_SLOW_MS;
    timing_begin(APP_TIMING_OLED, APP_PERIOD_SLOW_MS * 1000U);

    /* Keys are sampled here because this is the only 50 ms task that does not
     * touch the control path: the poll period doubles as the debounce window
     * (see buttons.h), and no interrupt is added. */
    buttons_poll(HAL_GetTick());
    buttons_probe_report(HAL_GetTick());
    ui_handle_buttons();

    /* The editor is a setup screen: while a maze run is armed, SEL means "next
     * field" instead of "stop", so a running car must never sit behind a menu.
     * A run started over Bluetooth therefore closes the editor immediately. */
    if ((ui_page == UI_PAGE_CONFIG) && (maze_guard_armed() != 0U))
    {
      dbg_printf("[ui] a run started - leaving the config page\r\n");
      ui_leave_config();
    }

    if (ui_page == UI_PAGE_CONFIG)
    {
      menu_render(&ui_menu);
      ui_panel_push();
    }
    else
    {
      pose_get(&p);
      i2c_bus_get_stats(&bs);
      maze_get_stats(&mz);

      /* One page per slot: 8 slots = 400 ms for a full frame, which is why the
       * content must be a status screen and not a live trace. */
      oled_row(0U, "NAV v0.5 MZ%c >CFG", maze_state_letter(mz.state));
      oled_row(1U, "X%6ld Y%6ld", (long)lroundf(p.x_mm), (long)lroundf(p.y_mm));
      oled_row(2U, "H%6ld QP%3lu", (long)lroundf(p.heading_deg),
               (unsigned long)osMessageQueueGetCount(q_path));
      oled_row(3U, "MAP %ux%u %umm", (unsigned)ui_config_get()->cols,
               (unsigned)ui_config_get()->rows,
               (unsigned)ui_config_get()->cell_mm);
      oled_row(4U, "I2C ok%lu e%lu", (unsigned long)bs.ok, (unsigned long)bs.err);
      oled_row(5U, "OLED %s", (oled_is_present() != 0U) ? "ok" : "absent");
      oled_row(6U, "H src %s", (p.heading_src == 0U) ? "gyro" : "wheel");
      oled_row(7U, "OK=GO SEL=STOP ^HOME");

      if (ui_status_dirty != 0U)
      {
        /* Coming back from the config page: push the whole status frame once
         * (a one-off setup-screen refresh, ~12 ms, car parked) instead of
         * letting it trickle in over 400 ms. */
        ui_status_dirty = 0U;
        (void)oled_refresh_all();
        page = 0U;
      }
      else
      {
        /* A missing panel is not an error here: oled.c returns OLED_ERR_ABSENT
         * and the framebuffer stays usable, so the code is identical either way. */
        (void)oled_refresh_next(&page);
      }
    }

    slot++;

    if ((slot % (APP_STATUS_PERIOD_MS / APP_PERIOD_SLOW_MS)) == 0U)
    {
      status_line_1hz();
    }

    wdg_checkin(WDG_TASK_OLED);
    timing_end(APP_TIMING_OLED);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_OLED, tick, APP_PERIOD_SLOW_MS);
  }
}

/* ========================================================================== */
/* ========================================================================== */
/* Role 5 demo: priority inheritance, measured on the holder itself           */
/* ========================================================================== */
/* Scoring role 5 wants "the mutex plus a demonstration of priority
 * inheritance".  A hold-time number on the 1 Hz line is not that: it shows the
 * mutex works, not that the inversion it prevents would otherwise happen.
 *
 * This measures the defining property directly.  With two mutexes that differ
 * in exactly one attribute:
 *
 *   low  (11) takes the mutex and burns CPU while holding it
 *   high (13) blocks on the same mutex
 *   -> if the mutex was created with osMutexPrioInherit, the kernel raises
 *      low to 13 for as long as high waits; the plain mutex leaves it at 11
 *
 * low reads its OWN priority while high is blocked, which is the boost itself,
 * so the demonstration does not depend on any scheduler ordering assumption
 * (an earlier version tried to show it through a third "medium" task and could
 * not get the medium task scheduled inside the hold at all - the boost is the
 * mechanism, the medium task is only a story about the consequence).
 *
 * Deliberate choices:
 *  - all demo priorities are BELOW the lowest real task (OLED = 20), so the
 *    demo can never delay the control loop; it runs in slack time only;
 *  - it touches only its own two mutexes, never I2C1, so a bug here cannot
 *    deadlock the real bus;
 *  - one-shot per 'i' keypress; nothing runs until asked.
 */
#define DEMO_HOLD_US       60000U
#define DEMO_PRIO_LOW        11U
#define DEMO_PRIO_HIGH       13U
#define DEMO_STK           1024U
#define DEMO_TIMEOUT_MS    3000U

static osMutexId_t     mx_demo;           /* created WITH prio inheritance   */
static osSemaphoreId_t sem_demo_plain;    /* binary semaphore used as a lock */
static osSemaphoreId_t sem_demo_low;      /* 'i' -> start a run              */
static osSemaphoreId_t sem_demo_high;     /* low -> high: mutex is held      */
static osSemaphoreId_t sem_demo_high_done;

static osThreadId_t t_demo_low;
static osThreadId_t t_demo_high;

static const osMutexAttr_t mx_demo_inh_attr = {
  .name = "mxDemoInherit", .attr_bits = osMutexPrioInherit,
};
static const osThreadAttr_t demo_low_attr = {
  .name = "demoLow", .stack_size = DEMO_STK, .priority = (osPriority_t)DEMO_PRIO_LOW,
};
static const osThreadAttr_t demo_high_attr = {
  .name = "demoHigh", .stack_size = DEMO_STK, .priority = (osPriority_t)DEMO_PRIO_HIGH,
};

static volatile uint32_t demo_mode;              /* which mutex is being timed */
static volatile uint32_t demo_hold_us[2];
static volatile uint32_t demo_wait_us[2];
static volatile uint32_t demo_prio_seen[2];      /* holder priority while high waits */
static volatile uint32_t demo_prio_after[2];     /* holder priority after release    */

static uint32_t demo_cycles_to_us(uint32_t cyc)
{
  return (uint32_t)(((uint64_t)cyc * 1000000ULL) / (uint64_t)SystemCoreClock);
}

static void demo_busy_us(uint32_t us)
{
  uint32_t start  = DWT->CYCCNT;
  uint32_t cycles = (uint32_t)(((uint64_t)us * (uint64_t)SystemCoreClock) / 1000000ULL);

  while ((uint32_t)(DWT->CYCCNT - start) < cycles)
  {
  }
}

/* The two primitives under test.  FreeRTOS mutexes ALWAYS carry priority
 * inheritance (xSemaphoreCreateMutex() has no non-inheriting variant), so the
 * honest contrast is mutex versus binary semaphore used as a lock - which is
 * also the reason CODING_STANDARDS 2.4 mandates a mutex for the I2C bus. */
static osStatus_t demo_lock_acquire(uint32_t which)
{
  if (which == 0U)
  {
    return osMutexAcquire(mx_demo, osWaitForever);
  }
  return osSemaphoreAcquire(sem_demo_plain, osWaitForever);
}

static void demo_lock_release(uint32_t which)
{
  if (which == 0U)
  {
    (void)osMutexRelease(mx_demo);
  }
  else
  {
    (void)osSemaphoreRelease(sem_demo_plain);
  }
}

static void demo_print_ms(const char *label, uint32_t us)
{
  dbg_printf("%s%lu.%02lums", label, (unsigned long)(us / 1000U),
             (unsigned long)((us % 1000U) / 10U));
}

static void demo_low_task(void *argument)
{
  (void)argument;

  for (;;)
  {
    uint32_t m;

    if (osSemaphoreAcquire(sem_demo_low, osWaitForever) != osOK)
    {
      continue;
    }

    dbg_printf("[demo] priority inheritance: mutex vs binary semaphore\r\n");

    for (m = 0U; m < 2U; m++)
    {
      uint32_t t0;
      uint32_t prio_seen = 0U;

      demo_mode        = m;
      demo_wait_us[m]  = 0xFFFFFFFFU;
      demo_hold_us[m]  = 0U;
      demo_prio_seen[m]  = 0U;
      demo_prio_after[m] = 0U;

      if (demo_lock_acquire(m) != osOK)
      {
        continue;
      }

      /* Released only with the mutex already held, so high's wait is honestly
       * "blocked by low".  high preempts here and blocks on the mutex. */
      (void)osSemaphoreRelease(sem_demo_high);

      t0 = DWT->CYCCNT;

      /* Sample the holder's priority across the hold: with inheritance it must
       * read 13, without it 11.  Sampling repeatedly is what makes this robust
       * against the exact moment high gets queued. */
      {
        uint32_t chunk;
        for (chunk = 0U; chunk < 10U; chunk++)
        {
          uint32_t p;

          demo_busy_us(DEMO_HOLD_US / 10U);
          p = (uint32_t)osThreadGetPriority(osThreadGetId());
          if (p > prio_seen)
          {
            prio_seen = p;
          }
          taskYIELD();
        }
      }

      demo_hold_us[m]   = demo_cycles_to_us(DWT->CYCCNT - t0);
      demo_prio_seen[m] = prio_seen;

      (void)demo_lock_release(m);

      demo_prio_after[m] = (uint32_t)osThreadGetPriority(osThreadGetId());

      (void)osSemaphoreAcquire(sem_demo_high_done, DEMO_TIMEOUT_MS);
    }

    /* ---- report ------------------------------------------------------- */
    {
      uint32_t i;

      for (i = 0U; i < 2U; i++)
      {
        demo_print_ms((i == 0U) ? "[demo] mutex   : high waited "
                                : "[demo] semaphore: high waited ", demo_wait_us[i]);
        dbg_printf(", holder prio %lu while high waited, %lu after release\r\n",
                   (unsigned long)demo_prio_seen[i], (unsigned long)demo_prio_after[i]);
      }

      if ((demo_prio_seen[0] == DEMO_PRIO_HIGH) && (demo_prio_seen[1] == DEMO_PRIO_LOW))
      {
        dbg_printf("[demo] result: inheritance confirmed (holder 11->13 only with osMutexPrioInherit)\r\n");
      }
      else if ((demo_prio_seen[0] == 0U) || (demo_prio_seen[1] == 0U))
      {
        dbg_printf("[demo] result: inconclusive (high never blocked - check priorities)\r\n");
      }
      else
      {
        dbg_printf("[demo] result: unexpected holder priorities %lu / %lu\r\n",
                   (unsigned long)demo_prio_seen[0], (unsigned long)demo_prio_seen[1]);
      }
    }
  }
}

static void demo_high_task(void *argument)
{
  (void)argument;

  for (;;)
  {
    if (osSemaphoreAcquire(sem_demo_high, osWaitForever) != osOK)
    {
      continue;
    }

    {
      uint32_t t0 = DWT->CYCCNT;

      if (demo_lock_acquire(demo_mode) == osOK)
      {
        demo_wait_us[demo_mode] = demo_cycles_to_us(DWT->CYCCNT - t0);
        (void)demo_lock_release(demo_mode);
      }
      (void)osSemaphoreRelease(sem_demo_high_done);
    }
  }
}

/* Called from the console ('i').  Only raises the start semaphore; the demo
 * runs in its own low-priority task, so the console never blocks. */
static void demo_prio_start(void)
{
  if (sem_demo_low == NULL)
  {
    dbg_printf("[demo] not initialised\r\n");
    return;
  }
  if (osSemaphoreRelease(sem_demo_low) != osOK)
  {
    dbg_printf("[demo] already running, press i again after it prints\r\n");
    return;
  }
  dbg_printf("[demo] starting (60 ms hold, priorities low=11 high=13)\r\n");
}
/* ========================================================================== */
/* init / start                                                               */
/* ========================================================================== */
void app_rtos_init(void)
{
  memset(&rtos_stats, 0, sizeof(rtos_stats));
  memset(timing_int, 0, sizeof(timing_int));
  memset(timing_pub, 0, sizeof(timing_pub));

  /* The maze adapter holds no RTOS object and touches no hardware: initialising
   * it here only clears its own state, so the 1 Hz line has something sane to
   * print before the first run. */
  maze_init();
  /* The OGM is configured per maze run (maze_ogm_window -> ogm_begin); init
   * only clears the window/statistics so the 1 Hz MAP field starts as "--". */
  ogm_init();
  /* Supervision (safety.c) is decoupled - REFACTOR A2: not initialised, not
   * armed, not fed.  Re-wire deliberately when it is taken back into use. */

  /* Which drive frame is compiled in.  After a chassis rework (caster moved to
   * the rear, body turned 180 degrees) LEFT and RIGHT are swapped, and a wrong
   * build makes every turn go the wrong way - so print it once at boot rather
   * than discovering it on the floor.  See board_pins.h 3b. */
  dbg_printf("[drive] frame: %s\r\n",
             (BOARD_DRIVE_FRAME_REVERSED != 0) ? "REVERSED (drives wheels-first)"
                                               : "normal (drives caster-first)");

  if (osKernelInitialize() != osOK)
  {
    Error_Handler();
  }

  q_lidar = osMessageQueueNew(APP_Q_LIDAR_LEN, sizeof(lidar_block_desc_t), &q_lidar_attr);
  q_cmd   = osMessageQueueNew(APP_Q_CMD_LEN, sizeof(cmd_msg_t), &q_cmd_attr);
  q_path  = osMessageQueueNew(APP_Q_PATH_LEN, sizeof(path_point_t), &q_path_attr);

  sem_imu   = osSemaphoreNew(APP_IMU_SEM_MAX, 0U, &sem_imu_attr);
  sem_bt_rx = osSemaphoreNew(APP_BT_RX_SEM_MAX, 0U, &sem_bt_attr);

  evt_nav = osEventFlagsNew(&evt_nav_attr);

  if ((q_lidar == NULL) || (q_cmd == NULL) || (q_path == NULL) ||
      (sem_imu == NULL) || (sem_bt_rx == NULL) || (evt_nav == NULL))
  {
    Error_Handler();
  }

  t_pid  = osThreadNew(pid_motor_task, NULL, &pid_motor_attr);
  t_imu  = osThreadNew(imu_task, NULL, &imu_attr);
  t_pose = osThreadNew(pose_task, NULL, &pose_attr);
  t_lidar = osThreadNew(lidar_task, NULL, &lidar_attr);
  t_path = osThreadNew(path_task, NULL, &path_attr);
  t_bt_rx = osThreadNew(bt_rx_task, NULL, &bt_rx_attr);
  t_bt_tx = osThreadNew(bt_tx_task, NULL, &bt_tx_attr);
  t_oled = osThreadNew(oled_task, NULL, &oled_attr);

  if ((t_pid == NULL) || (t_imu == NULL) || (t_pose == NULL) || (t_lidar == NULL) ||
      (t_path == NULL) || (t_bt_rx == NULL) || (t_bt_tx == NULL) || (t_oled == NULL))
  {
    Error_Handler();
  }

  /* The queue-ownership policy lives next to the queue: bt_rx only knows it has
   * a sink to call (bt_rx.h). */
  bt_rx_set_sink(cmd_sink);

  /* ---- role 5 demo objects -------------------------------------------- */
  /* Two mutexes that differ in exactly one attribute: that is what makes the
   * comparison a controlled experiment rather than two unrelated numbers. */
  mx_demo        = osMutexNew(&mx_demo_inh_attr);
  sem_demo_plain = osSemaphoreNew(1U, 1U, NULL);   /* 1 = free, like a mutex */

  sem_demo_low       = osSemaphoreNew(1U, 0U, NULL);
  sem_demo_high      = osSemaphoreNew(1U, 0U, NULL);
  sem_demo_high_done = osSemaphoreNew(1U, 0U, NULL);

  t_demo_low  = osThreadNew(demo_low_task,  NULL, &demo_low_attr);
  t_demo_high = osThreadNew(demo_high_task, NULL, &demo_high_attr);

  if ((mx_demo == NULL) || (sem_demo_plain == NULL) ||
      (sem_demo_low == NULL) || (sem_demo_high == NULL) ||
      (sem_demo_high_done == NULL) ||
      (t_demo_low == NULL) || (t_demo_high == NULL))
  {
    Error_Handler();
  }
}

void app_rtos_start(void)
{
  if (osKernelStart() != osOK)
  {
    Error_Handler();
  }
}

void app_rtos_get_stats(app_rtos_stats_t *out)
{
  osThreadId_t ids[APP_TASK_COUNT];
  uint32_t i;

  if (out == NULL)
  {
    return;
  }

  ids[APP_TASK_PID_MOTOR] = t_pid;
  ids[APP_TASK_IMU]       = t_imu;
  ids[APP_TASK_POSE]      = t_pose;
  ids[APP_TASK_LIDAR]     = t_lidar;
  ids[APP_TASK_PATH]      = t_path;
  ids[APP_TASK_BT_RX]     = t_bt_rx;
  ids[APP_TASK_BT_TX]     = t_bt_tx;
  ids[APP_TASK_OLED]      = t_oled;

  /* Copy the counters under a short critical section so a 1 Hz snapshot cannot
   * mix two different moments (memory only, no calls inside - 1.5). */
  taskENTER_CRITICAL();
  memcpy(out, &rtos_stats, sizeof(*out));
  memcpy(out->timing, timing_pub, sizeof(timing_pub));
  taskEXIT_CRITICAL();

  out->heap_total = (uint32_t)configTOTAL_HEAP_SIZE;
  out->heap_free = (uint32_t)xPortGetFreeHeapSize();
  out->heap_min_free = (uint32_t)xPortGetMinimumEverFreeHeapSize();

  for (i = 0U; i < APP_TASK_COUNT; i++)
  {
    out->stack_free[i] = (ids[i] != NULL)
        ? (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)ids[i]) * sizeof(StackType_t)
        : 0U;
  }
}

/* ========================================================================== */
/* FreeRTOS hooks                                                             */
/* ========================================================================== */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;

  taskDISABLE_INTERRUPTS();
  motor_emergency_off();   /* the car must not keep driving on a dead system */
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  motor_emergency_off();
  for (;;)
  {
  }
}