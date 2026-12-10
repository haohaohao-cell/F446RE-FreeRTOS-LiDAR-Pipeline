#include "app.h"
#include "main.h"
#include "board_pins.h"
#include "lidar.h"
#include "imu.h"
#include "telemetry.h"
#include "app_rtos.h"
#include "motor.h"
#include "encoder.h"
#include "tim_cal.h"
#include "log.h"
#include "i2c_bus.h"
#include "oled.h"
#include "ui_config.h"
#include "buttons.h"
#include "bt_rx.h"
#include "pose.h"
#include "wdg.h"
#include "resume.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim6;

/* ========================================================================== */
/* boot-time helpers                                                          */
/* ========================================================================== */

static void dwt_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

#define BOOT_FAULT_MAGIC 0x4641554CU

enum { BOOT_HARD_FAULT = 1U, BOOT_STACK_OVERFLOW, BOOT_WDG_STARVE };

typedef struct
{
  uint32_t magic;
  uint32_t kind;
  uint32_t cfsr;
  uint32_t hfsr;
  char task[16];
} boot_fault_t;

static volatile boot_fault_t retained_fault __attribute__((section(".noinit")));

static void record_fault(uint32_t kind, const char *task_name)
{
  unsigned i = 0U;

  retained_fault.magic = 0U;
  retained_fault.kind = kind;
  retained_fault.cfsr = SCB->CFSR;
  retained_fault.hfsr = SCB->HFSR;
  if (task_name != NULL)
  {
    while ((i < sizeof(retained_fault.task) - 1U) && (task_name[i] != '\0'))
    {
      retained_fault.task[i] = task_name[i];
      i++;
    }
  }
  retained_fault.task[i] = '\0';
  __DMB();
  retained_fault.magic = BOOT_FAULT_MAGIC;
  __DSB();
}

void app_record_hard_fault(void)
{
  record_fault(BOOT_HARD_FAULT, NULL);
}

void app_record_stack_overflow(const char *task_name)
{
  record_fault(BOOT_STACK_OVERFLOW, task_name);
}

/* Never overwrites a HardFault / stack-overflow record (those are final). */
void app_record_wdg_starve(uint32_t missing, uint32_t age_ms)
{
  if ((retained_fault.magic == BOOT_FAULT_MAGIC) &&
      (retained_fault.kind != (uint32_t)BOOT_WDG_STARVE))
  {
    return;
  }
  retained_fault.magic = 0U;
  retained_fault.kind = BOOT_WDG_STARVE;
  retained_fault.cfsr = missing;     /* reused fields: mask and age */
  retained_fault.hfsr = age_ms;
  retained_fault.task[0] = '\0';
  __DMB();
  retained_fault.magic = BOOT_FAULT_MAGIC;
  __DSB();
}

void app_clear_wdg_starve(void)
{
  if ((retained_fault.magic == BOOT_FAULT_MAGIC) &&
      (retained_fault.kind == (uint32_t)BOOT_WDG_STARVE))
  {
    retained_fault.magic = 0U;
  }
}

/* IWDG reset: print the trace once (wdg.h).  Times are shown as "ms before the
 * last sign of life" (the newest stamp of all), so a task that stopped stands
 * out as the one with the big number. */
static void log_wdg_trace(const wdg_trace_t *t)
{
  static const char *const names[WDG_TASK_COUNT] = { "pose", "imu", "lidar", "btRx", "btTx", "oled" };
  uint32_t ref = t->last_pid_ms;
  uint32_t ago[WDG_TASK_COUNT];
  char late[48];
  size_t len = 0U;
  unsigned i;

  if ((int32_t)(t->last_feed_ms - ref) > 0) { ref = t->last_feed_ms; }
  for (i = 0U; i < (unsigned)WDG_TASK_COUNT; i++)
  {
    if ((int32_t)(t->checkin_ms[i] - ref) > 0) { ref = t->checkin_ms[i]; }
  }
  for (i = 0U; i < (unsigned)WDG_TASK_COUNT; i++)
  {
    ago[i] = ref - t->checkin_ms[i];
  }
  dbg_printf("[reset] wd trace: t%lu | pid -%lu ms | feed -%lu ms | nav %c run%u at %d,%d h%d\r\n",
             (unsigned long)ref, (unsigned long)(ref - t->last_pid_ms),
             (unsigned long)(ref - t->last_feed_ms), (t->nav_state != '\0') ? t->nav_state : '?',
             (unsigned)t->nav_run, (int)t->x_mm, (int)t->y_mm, (int)(t->h_cdeg / 100));
  dbg_printf("[reset] wd check-in -ms: pose %lu imu %lu lidar %lu btRx %lu btTx %lu oled %lu\r\n",
             (unsigned long)ago[0], (unsigned long)ago[1], (unsigned long)ago[2],
             (unsigned long)ago[3], (unsigned long)ago[4], (unsigned long)ago[5]);
  late[0] = '\0';
  for (i = 0U; i < (unsigned)WDG_TASK_COUNT; i++)
  {
    if ((ago[i] > (uint32_t)WDG_WARN_MS) && (len < sizeof(late)))
    {
      len += (size_t)snprintf(&late[len], sizeof(late) - len, "%s%s", (len != 0U) ? "," : "",
                              names[i]);
    }
  }
  if ((ref - t->last_pid_ms) > (uint32_t)WDG_WARN_MS)
  {
    dbg_printf("[reset] wd verdict: the PID task itself stopped %lu ms before the end\r\n",
               (unsigned long)(ref - t->last_pid_ms));
  }
  else
  {
    dbg_printf("[reset] wd verdict: PID kept running, no check-in from %s\r\n",
               (late[0] != '\0') ? late : "? (all recent: CPU froze at the very end)");
  }
}

static void log_boot_reset(uint32_t csr, const boot_fault_t *fault,
                           const wdg_trace_t *trace, uint8_t trace_ok)
{
  dbg_printf("[reset] CSR=%08lX%s%s%s%s%s%s%s\r\n", (unsigned long)csr,
             (csr & RCC_CSR_PORRSTF) ? " POR" : "",
             (csr & RCC_CSR_BORRSTF) ? " BOR" : "",
             (csr & RCC_CSR_PINRSTF) ? " PIN" : "",
             (csr & RCC_CSR_SFTRSTF) ? " SW" : "",
             (csr & RCC_CSR_IWDGRSTF) ? " IWDG" : "",
             (csr & RCC_CSR_WWDGRSTF) ? " WWDG" : "",
             (csr & RCC_CSR_LPWRRSTF) ? " LPWR" : "");
  if ((csr & RCC_CSR_IWDGRSTF) != 0U)
  {
    if ((fault->magic == BOOT_FAULT_MAGIC) && (fault->kind == BOOT_WDG_STARVE))
    {
      /* Bit order = wdg_task_t in wdg.h. */
      static const char *const names[] = { "pose", "imu", "lidar", "btRx", "btTx", "oled" };
      char list[48];
      unsigned i;
      size_t len = 0U;

      list[0] = '\0';
      for (i = 0U; i < (sizeof(names) / sizeof(names[0])); i++)
      {
        if ((fault->cfsr & (1UL << i)) != 0U)
        {
          len += (size_t)snprintf(&list[len], sizeof(list) - len, "%s%s",
                                  (len != 0U) ? "," : "", names[i]);
          if (len >= sizeof(list))
          {
            break;
          }
        }
      }
      dbg_printf("[reset] watchdog: no check-in from %s for %lu ms\r\n",
                 (list[0] != '\0') ? list : "?", (unsigned long)fault->hfsr);
    }
    else if (trace_ok == 0U)
    {
      /* The PID task could not even record: the whole CPU stopped (an ISR or
       * a critical section that never ended), or the PID task itself hung. */
      dbg_printf("[reset] watchdog: no record - PID task / whole CPU stopped\r\n");
    }
    if (trace_ok != 0U)
    {
      log_wdg_trace(trace);
    }
  }
  if ((fault->magic == BOOT_FAULT_MAGIC) &&
      ((csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) == 0U))
  {
    if (fault->kind == BOOT_HARD_FAULT)
    {
      dbg_printf("[reset] HardFault CFSR=%08lX HFSR=%08lX\r\n",
                 (unsigned long)fault->cfsr, (unsigned long)fault->hfsr);
    }
    else if (fault->kind == BOOT_STACK_OVERFLOW)
    {
      dbg_printf("[reset] stack overflow task=%.15s\r\n", fault->task);
    }
  }
}

/* ========================================================================== */
/* debug console                                                              */
/* ========================================================================== */
/* Buffer size: CODING_STANDARDS 5.4 asks for <= 80 characters per status line.
 * 128 leaves room for the longer boot lines while keeping the stack cost of a
 * print bounded (~128 + vsnprintf frame), which matters because the 1 Hz block
 * is printed from a 1024-byte task stack.  A longer line is truncated, not
 * overrun - vsnprintf guarantees that, and the truncation is counted. */
#define DBG_LINE_MAX 128U

static uint32_t dbg_truncated;

void dbg_printf(const char *fmt, ...)
{
  char buf[DBG_LINE_MAX];
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (n <= 0)
  {
    return;
  }

  if (n >= (int)sizeof(buf))
  {
    /* Truncated: everything that fits was still produced, and the event is
     * counted instead of being invisible. */
    n = (int)sizeof(buf) - 1;
    dbg_truncated++;
  }

  if (osKernelGetState() == osKernelRunning)
  {
    /* Scheduler running: never block a task on the UART (CODING_STANDARDS 5.4).
     * The bytes go into a ring and leave through DMA; a full ring drops them
     * and counts log_drop. */
    (void)log_write(buf, (uint16_t)n);

    /* Event lines also go to the Bluetooth downlink (untethered field runs).
     * Excluded: the 1 Hz block ("[1s]", ~600 B/s - the NAV frame carries its
     * numbers in binary) and the per-task boot banners. */
    if ((buf[0] == '[') &&
        (strncmp(buf, "[1s]", 4U) != 0) &&
        (strncmp(buf, "[task]", 6U) != 0))
    {
      log_bt_mirror(buf, (uint16_t)n);
    }
  }
  else
  {
    /* Boot: single-threaded, and a blocking transmit is the only way to keep
     * the banner in order before any task exists. */
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 100U);
    if (strncmp(buf, "[reset]", 7U) == 0)
    {
      log_bt_mirror(buf, (uint16_t)n);
    }
  }
}

/* One-time per-task banner, deliberately WITHOUT vsnprintf: the IMU task has a
 * 512-byte stack and a printf frame does not belong on it.  48 bytes of buffer
 * and a hand-rolled unsigned conversion keep this safe from any task. */
static char *u32_to_str(char *p, uint32_t v)
{
  char tmp[10];
  uint8_t n = 0U;

  if (v == 0U)
  {
    *p++ = '0';
    return p;
  }
  while ((v > 0U) && (n < sizeof(tmp)))
  {
    tmp[n] = (char)('0' + (char)(v % 10U));
    v /= 10U;
    n++;
  }
  while (n > 0U)
  {
    n--;
    *p++ = tmp[n];
  }
  return p;
}

void dbg_task_started(const char *name, uint32_t period_ms, uint32_t prio, uint32_t stack)
{
  char buf[64];
  char *p = buf;

  memcpy(p, "[task] ", 7U);
  p += 7;

  while ((*name != '\0') && (p < &buf[24]))
  {
    *p++ = *name++;
  }

  memcpy(p, " per=", 5U);
  p += 5;
  p = u32_to_str(p, period_ms);
  if (period_ms == 0U)
  {
    memcpy(p, "(event)", 7U);
    p += 7;
  }
  else
  {
    memcpy(p, "ms", 2U);
    p += 2;
  }

  memcpy(p, " prio=", 6U);
  p += 6;
  p = u32_to_str(p, prio);

  memcpy(p, " stk=", 5U);
  p += 5;
  p = u32_to_str(p, stack);

  memcpy(p, "\r\n", 2U);
  p += 2;

  (void)log_write(buf, (uint16_t)(p - buf));
}

/* ========================================================================== */
/* NVIC priorities                                                            */
/* ========================================================================== */
/* FreeRTOS rule: any ISR that calls a FreeRTOS/CMSIS-RTOS2 API must have a
 * priority number >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5 here).
 * On Cortex-M a *larger* number is a *lower* logical priority.
 *
 *    0  TIM7 (HAL time base)  - must stay 0, see HANDOVER 5.1
 *    5  USART3, DMA1_Stream1  - LiDAR: post to Q_Lidar
 *    5  TIM6                  - IMU cadence: osSemaphoreRelease   (was 7)
 *    5  UART5                 - BT receive: bt_rx + semaphore     (was 6)
 *    5  DMA1_Stream0          - BT receive DMA
 *    6  I2C1 EV/ER           - no RTOS call (transfers are synchronous now)
 *    6  DMA1_Stream6/7       - debug log TX / telemetry TX, no RTOS call
 *    7  USART2               - polled only
 *
 * This function runs LAST in app_init() because HAL_UART_MspInit(),
 * HAL_I2C_MspInit(), HAL_TIM_Base_MspInit(), telemetry_dma_init() and
 * i2c_bus_recover() all write priority registers themselves and the last writer
 * wins (HANDOVER 5.3). */
static void irq_priorities(void)
{
  HAL_NVIC_SetPriority(USART3_IRQn, BOARD_PRIO_LIDAR, 0U);
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, BOARD_PRIO_LIDAR, 0U);

  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, BOARD_PRIO_FAST_TICK, 0U);
  HAL_NVIC_SetPriority(UART5_IRQn, BOARD_PRIO_BT_RX, 0U);
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, BOARD_PRIO_BT_RX, 0U);

  HAL_NVIC_SetPriority(I2C1_EV_IRQn, BOARD_PRIO_I2C, 0U);
  HAL_NVIC_SetPriority(I2C1_ER_IRQn, BOARD_PRIO_I2C, 0U);
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, BOARD_PRIO_BT_TX_DMA, 0U);
  HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, BOARD_PRIO_BT_TX_DMA, 0U);

  HAL_NVIC_SetPriority(USART2_IRQn, BOARD_PRIO_CONSOLE, 0U);
}

/* ========================================================================== */
/* application init                                                           */
/* ========================================================================== */
void app_init(void)
{
  int imu_status;
  int oled_status;
  int bt_status;
  int i2c_status;
  int log_status;
  uint8_t cfg_from_flash = 0U;
  tim_cal_result_t cal_motor;
  tim_cal_result_t cal_fast;
  uint32_t reset_csr = RCC->CSR;
  boot_fault_t boot_fault = retained_fault;
  wdg_trace_t  wd_trace;
  uint8_t      wd_trace_ok = wdg_trace_take(&wd_trace);   /* before wdg_start() */

  __HAL_RCC_CLEAR_RESET_FLAGS();
  resume_boot((reset_csr & RCC_CSR_IWDGRSTF) &&
              !(reset_csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF | RCC_CSR_SFTRSTF |
                             RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF)));
  retained_fault.magic = 0U;
  dwt_init();

  /* Motor and encoder hardware first: motor_init() starts with both H-bridge
   * inputs low and 0 % duty, so the car cannot move while the rest boots. */
  motor_init();
  encoder_init();

  /* RTOS objects before any driver needs one: the I2C mutex is created inside
   * i2c_bus_init(), which requires an initialised kernel, and Q_Lidar must
   * exist before lidar_init() arms the DMA reception. */
  app_rtos_init();

  i2c_status = i2c_bus_init();

  /* Console transport (USART2 TX DMA).  Must precede the first dbg_printf that
   * wants to be non-blocking; the boot banner still uses the blocking path. */
  log_status = log_init();
  log_boot_reset(reset_csr, &boot_fault, &wd_trace, wd_trace_ok);

  /* Telemetry first: its autobaud probe reconfigures UART5, which would throw
   * away the DMA reception that bt_rx_init() installs.  Order matters. */
  telemetry_init();

  imu_status = imu_init();
  oled_status = oled_init();

  /* UI: the four keys moulded into the OLED module, and the map parameters
   * stored in flash.  A cold board with no stored record starts from the
   * compiled-in preset, so the firmware behaves exactly as before until
   * somebody edits the configuration on the panel. */
  buttons_init();
  {
    ui_config_t stored;
    int cfg_rc = ui_config_store_load(&stored);

    if ((cfg_rc == (int)UI_CONFIG_OK) && (stored.start_col == 1U) && (stored.start_row == 5U))
    {
      stored.start_col = 4U;
      stored.heading = MAZE_NORTH;
      int save_rc = ui_config_store_save(&stored);
      dbg_printf("[ui] migrated: start 1,5 -> 4,5, heading 0 -> 90 (save %s)\r\n",
                 ui_config_error_text(save_rc));
      if (save_rc == (int)UI_CONFIG_OK)
      {
        cfg_rc = ui_config_store_load(&stored);
      }
    }

    if (cfg_rc == (int)UI_CONFIG_OK)
    {
      ui_config_commit(&stored);
      cfg_from_flash = 1U;
    }
    else
    {
      ui_config_preset(&stored, (uint8_t)UI_CONFIG_DEFAULT_PRESET);
      ui_config_commit(&stored);
      cfg_from_flash = 0U;
    }
  }

  pose_init();

  bt_status = bt_rx_init();

  /* Now that every driver has configured its own interrupts, re-assert the one
   * authoritative table. */
  irq_priorities();

  /* Trim the HAL time base to exactly 1 kHz, measured against DWT. */
  hal_timebase_calibrate();

  /* Part 2 time bases, for the same reason: this board's APB1 timer clock does
   * not match the reference manual (HANDOVER 5.2).
   *   - PWM timers: nominal 20 kHz.  TIM2 inherits TIM4's calibrated prescaler.
   *   - TIM6: nominal 100 Hz, i.e. the 10 ms control cadence.
   * Both MUST be correct before osKernelStart() and, for TIM6, before
   * imu_start() arms the update interrupt. */
  (void)hal_tim_calibrate(motor_left_timer_handle(), BOARD_MOTOR_PWM_HZ, &cal_motor);
  motor_sync_pwm_clock();
  (void)hal_tim_calibrate(&htim6, 100U, &cal_fast);

  /* Starts continuous UART + DMA reception and sends the SCAN command. */
  lidar_init();

  dbg_printf("\r\nBlock4.5 Part2 ready imu=%d oled=%d i2c=%d bt=%d log=%d\r\n",
             imu_status, oled_status, i2c_status, bt_status, log_status);

  {
    const ui_config_t *uc = ui_config_get();

    dbg_printf("[ui] cfg %s %ux%u %umm start %u,%u exit %u,%u heading %u (%s)\r\n",
               ui_config_preset_name(uc->preset),
               (unsigned)uc->cols, (unsigned)uc->rows, (unsigned)uc->cell_mm,
               (unsigned)uc->start_col, (unsigned)uc->start_row,
               (unsigned)uc->goal_col, (unsigned)uc->goal_row,
               (unsigned)uc->heading,
               (cfg_from_flash != 0U) ? "flash" : "preset");
  }

  dbg_printf("timebase: psc=%lu arr=%lu calib=%lu/%lu timpre=%lu\r\n",
             (unsigned long)(TIM7->PSC),
             (unsigned long)(TIM7->ARR),
             (unsigned long)hal_timebase_calib_irqs,
             (unsigned long)hal_timebase_calib_expect,
             (unsigned long)hal_timebase_timpre_found);

  /* Part 2 time bases: nominal / measured / corrected / effective, so a
   * mismatch is visible in a captured boot log instead of being silent. */
  dbg_printf("pwm clk: nom=%lu meas=%lu psc %lu->%lu upd %lu->%luHz%s\r\n",
             (unsigned long)cal_motor.nominal_hz,
             (unsigned long)cal_motor.measured_clk_hz,
             (unsigned long)cal_motor.psc_before,
             (unsigned long)cal_motor.psc_after,
             (unsigned long)cal_motor.update_hz_before,
             (unsigned long)cal_motor.update_hz_after,
             (cal_motor.corrected != 0U) ? " corr" : "");

  dbg_printf("fast tick: nom=%lu meas=%lu psc %lu->%lu upd %lu->%luHz%s\r\n",
             (unsigned long)cal_fast.nominal_hz,
             (unsigned long)cal_fast.measured_clk_hz,
             (unsigned long)cal_fast.psc_before,
             (unsigned long)cal_fast.psc_after,
             (unsigned long)cal_fast.update_hz_before,
             (unsigned long)cal_fast.update_hz_after,
             (cal_fast.corrected != 0U) ? " corr" : "");

  /* Verified: 50 ms of DWT cycles must advance HAL_GetTick() by 50. */
  {
    uint32_t c0 = DWT->CYCCNT;
    uint32_t h0 = HAL_GetTick();
    uint32_t span_cycles = SystemCoreClock / 20UL;
    uint32_t dh;

    while ((uint32_t)(DWT->CYCCNT - c0) < span_cycles)
    {
    }
    dh = HAL_GetTick() - h0;

    dbg_printf("timebase check: 50 ms (dwt) -> %lu ms (hal) %s\r\n",
               (unsigned long)dh,
               ((dh >= 48U) && (dh <= 52U)) ? "OK" : "MISMATCH");
  }

  /* The two facts a reader of this log must not have to guess:
   *   - which fields below are still unmeasured (all 0 / TBD on hardware), and
   *   - that the watchdog is not enabled yet.
   * Kept ASCII on purpose: a captured log goes through cmd.exe and the PC tools,
   * where non-ASCII text turns into mojibake on a non-UTF-8 code page. */
  dbg_printf("note: IWDG starts with PID task; wheel dia/track TBD on HW\r\n");

  /* TIM6 last: it is the 10 ms cadence, and every tick released before the
   * scheduler starts is one credit the IMU task can never consume (they would
   * show up as imu_ticks_unused in the very first status line).  Starting it at
   * the very end of init leaves at most one tick pending. */
  imu_start();
}

/* ========================================================================== */
/* interrupt callbacks (HAL weak overrides)                                   */
/* ========================================================================== */

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    lidar_on_half();      /* -> Q_Lidar */
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    lidar_on_full();      /* -> Q_Lidar */
  }
}

/* UART5 receive-to-idle: the DMA window holds `Size` bytes.
 * ISR work is: copy into the ring (bt_rx), then wake the BT RX task.  Parsing
 * and queueing happen in the task. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == UART5)
  {
    bt_rx_isr_event(Size);
    app_rtos_bt_rx_event();
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    log_on_tx_complete();       /* chain the next queued log chunk */
  }
  else if (huart->Instance == UART5)
  {
    telemetry_on_tx_complete();
  }
  else
  {
    /* USART3 TX is not used for anything asynchronous. */
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    lidar_on_uart_error();  /* -> Q_Lidar, parser task re-arms */
  }
  else if (huart->Instance == UART5)
  {
    /* Two independent users of one UART: TX (telemetry) and RX (commands).
     * Both get told; each repairs only its own direction, in task context
     * (CODING_STANDARDS 5.2). */
    telemetry_on_error();
    bt_rx_on_error();
  }
  else
  {
    /* USART2 (console): nothing to repair, it is polled. */
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    i2c_bus_on_error();
  }
}
