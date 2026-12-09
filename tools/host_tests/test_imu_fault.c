/* Fault injection against the production IMU and pose modules.
 * Only time, encoder counts and the I2C register transport are simulated. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board_pins.h"
#include "encoder.h"
#include "i2c_bus.h"
#include "imu.h"
#include "pose.h"

enum { WHO_AM_I = 0x75, PWR_MGMT_1 = 0x6B, SENSOR_DATA = 0x3B };
static uint32_t tick;
static uint32_t wait_total;
static uint32_t reset_count;
static int16_t gyro;
static int16_t wheel_l;
static int16_t wheel_r;
static uint8_t bus_stuck;
static uint8_t clears_on_recovery;
static uint8_t sensor_absent;
static uint8_t data_fault;
static uint8_t clears_on_reset;
static unsigned imu_triggers;
static int trigger_result;
static unsigned checks;
static unsigned failures;

host_dwt_t host_dwt;
uint32_t SystemCoreClock = 168000000U;
TIM_HandleTypeDef htim6;

uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms)
{
  tick += ms;
  host_dwt.CYCCNT += ms * (SystemCoreClock / 1000U);
}
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer) { return timer == &htim6 ? 0 : -1; }

int app_rtos_imu_tick(void)
{
  imu_triggers++;
  return trigger_result;
}

int i2c_bus_recover(void)
{
  if (clears_on_recovery)
  {
    bus_stuck = 0U;
  }
  return bus_stuck ? I2C_BUS_TIMEOUT : I2C_BUS_OK;
}

int i2c_bus_mem_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len, uint32_t timeout)
{
  (void)addr;
  if (bus_stuck)
  {
    HAL_Delay(timeout);
    return I2C_BUS_TIMEOUT;
  }
  if (sensor_absent)
  {
    return I2C_BUS_NACK;
  }
  if (reg == WHO_AM_I && len == 1U)
  {
    buf[0] = 0x70U;
    return I2C_BUS_OK;
  }
  if (reg == SENSOR_DATA && len == 14U && !data_fault)
  {
    memset(buf, 0, len);
    buf[12] = (uint8_t)((uint16_t)gyro >> 8);
    buf[13] = (uint8_t)gyro;
    return I2C_BUS_OK;
  }
  return I2C_BUS_ERR;
}

int i2c_bus_mem_write(uint8_t addr, uint8_t reg, const uint8_t *buf, uint16_t len, uint32_t timeout)
{
  (void)addr;
  (void)timeout;
  if (bus_stuck || sensor_absent || len != 1U)
  {
    return I2C_BUS_ERR;
  }
  if (reg == PWR_MGMT_1 && buf[0] == 0x80U)
  {
    reset_count++;
    if (clears_on_reset)
    {
      data_fault = 0U;
    }
  }
  return I2C_BUS_OK;
}

void encoder_zero(void) { wheel_l = wheel_r = 0; }
int encoder_sample(uint32_t period, int16_t *left, int16_t *right)
{
  (void)period;
  *left = wheel_l;
  *right = wheel_r;
  return 0;
}

static void check(int condition, const char *message)
{
  checks++;
  if (!condition)
  {
    failures++;
    if (failures <= 12U)
    {
      printf("FAIL: %s (tick=%lu)\n", message, (unsigned long)tick);
    }
  }
}

static void recovery_wait(uint32_t ms)
{
  wait_total += ms;
  HAL_Delay(ms);
}

static void sample(int16_t raw)
{
  gyro = raw;
  HAL_Delay(10U);
  (void)imu_sample_once();
  pose_update(10U);
}

static void check_heading(const pose_t *before)
{
  pose_t after;
  pose_get(&after);
  check(after.heading_src == 0U &&
        fabsf(remainderf(after.heading_deg - before->heading_deg, 360.0f)) < 0.01f,
        "map heading is continuous on handoff");
  check(after.x_mm == before->x_mm && after.y_mm == before->y_mm, "position is retained");
}

static void check_tim6_trigger(void)
{
  TIM_HandleTypeDef other_timer = {0};
  imu_stats_t stats;

  htim6.Instance = TIM6;
  HAL_TIM_PeriodElapsedCallback(&other_timer);
  check(imu_triggers == 0U, "other timers do not trigger IMU");
  HAL_TIM_PeriodElapsedCallback(&htim6);
  trigger_result = -1;
  HAL_TIM_PeriodElapsedCallback(&htim6);
  imu_get_stats(&stats);
  check(imu_triggers == 2U && stats.ticks == 2U, "each TIM6 callback signals the acquisition task");
  check(stats.skipped == 1U && stats.samples == 0U, "full semaphore counts a skip without sampling in the ISR");
}

int main(void)
{
  pose_t stopped;

  check_tim6_trigger();
  check(imu_init() == 0, "boot init");
  pose_init();
  for (unsigned i = 0; i < 3U; i++) sample(0);
  check(imu_ready(), "three samples make the IMU ready");
  data_fault = 1U;
  sample(0);
  check(imu_ready(), "one transient failure leaves a fresh confirmed stream usable");
  data_fault = 0U;
  sample(0);
  HAL_Delay(99U);
  check(!imu_stale(), "99 ms is still fresh");
  HAL_Delay(1U);
  check(imu_stale() && !imu_ready(), "100 ms is stale");
  check(!imu_nav_stop_due(), "100 ms still allows wheel heading for navigation");
  HAL_Delay(49U);
  check(!imu_nav_stop_due(), "149 ms allows navigation to continue");
  HAL_Delay(1U);
  check(imu_nav_stop_due(), "150 ms requires navigation to stop");

  for (unsigned run = 0; run < 1000U; run++)
  {
    unsigned resets_before = reset_count;
    data_fault = 1U;
    clears_on_reset = 0U;
    for (unsigned i = 0; i < 12U; i++)
    {
      wheel_l = (i < 3U) ? -15 : 0;
      wheel_r = (i < 3U) ? 15 : 0;
      sample(0);
    }
    check(imu_stale() && !imu_ready(), "sensor loss withdraws readiness");
    pose_get(&stopped);
    check(stopped.heading_src == 1U, "wheel heading bridges the fault");

    wait_total = 0U;
    switch (run % 4U)
    {
      case 0U:
        bus_stuck = clears_on_recovery = 1U;
        data_fault = 0U;
        check(imu_recover(recovery_wait) == 0 && reset_count == resets_before,
              "bus recovery restores reads without a chip reset");
        bus_stuck = clears_on_recovery = 0U;
        /* Discard the first success again to test interrupted confirmation. */
        data_fault = 1U;
        sample(0);
        break;
      case 1U:
        clears_on_reset = 1U;
        check(imu_recover(recovery_wait) == 0 && reset_count == resets_before + 1U &&
              wait_total == 150U, "responsive chip can be reset and reconfigured");
        break;
      case 2U:
        sensor_absent = 1U;
        check(imu_recover(recovery_wait) == I2C_BUS_NACK && reset_count == resets_before &&
              wait_total == 0U && !imu_ready(), "missing sensor stays invalid");
        sensor_absent = 0U;
        break;
      default:
        bus_stuck = 1U;
        check(imu_recover(recovery_wait) == I2C_BUS_TIMEOUT && reset_count == resets_before &&
              wait_total == 0U && !imu_ready(), "stuck bus stays invalid");
        bus_stuck = 0U;
        break;
    }

    data_fault = 0U;
    sample(0);
    check(!imu_ready(), "one sample cannot finish recovery");
    data_fault = 1U;
    sample(0);
    data_fault = 0U;
    sample(0);
    sample(0);
    check(!imu_ready(), "failed read breaks the three-sample confirmation");
    sample(0);
    check(imu_ready(), "three consecutive good samples finish recovery");
    check_heading(&stopped);

    sample(32767);
    check(!imu_ready(), "gyro clipping clears the confirmation counter");
    sample(0);
    sample(0);
    check(!imu_ready(), "two good samples after clipping are insufficient");
    sample(0);
    check(imu_ready(), "gyro becomes ready after clipping clears");
  }

  /* Reproduce the duration of the observed outage with the car stopped. */
  sensor_absent = 1U;
  unsigned resets_before = reset_count;
  for (unsigned poll = 0; poll < 46U; poll++)
  {
    HAL_Delay(1000U);
    check(imu_recover(recovery_wait) == I2C_BUS_NACK && !imu_ready(),
          "a persistent outage never reports recovery");
  }
  check(reset_count == resets_before, "a missing sensor receives no reset writes");
  sensor_absent = 0U;

  tick = UINT32_MAX - 10U;
  sample(0);
  sample(0);
  sample(0);
  check(imu_ready() && !imu_stale(), "samples remain usable across tick wrap");
  printf("IMU fault injection: 1000 cycles, %u checks, %u failures\n", checks, failures);
  return failures != 0U;
}
