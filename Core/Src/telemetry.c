#include "telemetry.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

extern UART_HandleTypeDef huart5;

#define TX_BUF_SIZE   1200U
#define SCAN_POINTS   LIDAR_BINS
#define DATA_FIXED    10U
#define STATS_LEN     32U

static uint8_t tx_buf[TX_BUF_SIZE];
static volatile uint8_t tx_busy;
static volatile uint32_t tx_start_ms;   /* HAL tick when the in-flight frame started */
static telemetry_stats_t stats;
static DMA_HandleTypeDef hdma_uart5_tx;

/* Longest a frame may legitimately be in flight: the 760 B DATA frame takes
 * 33 ms at 230400 baud.  Anything older is a lost completion. */
#define TX_STUCK_MS   200U

static void telemetry_dma_init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();

  hdma_uart5_tx.Instance = DMA1_Stream7;
  hdma_uart5_tx.Init.Channel = DMA_CHANNEL_4;
  hdma_uart5_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_uart5_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart5_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart5_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart5_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart5_tx.Init.Mode = DMA_NORMAL;
  hdma_uart5_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart5_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart5_tx) != HAL_OK)
  {
    stats.errors++;
    return;
  }
  __HAL_LINKDMA(&huart5, hdmatx, hdma_uart5_tx);

  /* Priority 6: this TX-complete ISR does not call any FreeRTOS API, but it
   * must stay below configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5) so that it
   * cannot preempt FreeRTOS critical sections. */
  HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream7_IRQn);
}

void DMA1_Stream7_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_uart5_tx);
}


static void put16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static int16_t sat16(int32_t v)
{
  if (v > 32767)
  {
    return 32767;
  }
  if (v < -32768)
  {
    return -32768;
  }
  return (int16_t)v;
}

static int16_t to_centi(float v)
{
  return sat16((int32_t)((v * 100.0f) + ((v >= 0.0f) ? 0.5f : -0.5f)));
}

static int16_t to_milli(float v)
{
  return sat16((int32_t)((v * 1000.0f) + ((v >= 0.0f) ? 0.5f : -0.5f)));
}

static uint16_t frame_start(uint8_t type, uint16_t payload_len)
{
  tx_buf[0] = TELEMETRY_SYNC0;
  tx_buf[1] = TELEMETRY_SYNC1;
  tx_buf[2] = type;
  tx_buf[3] = (uint8_t)(payload_len & 0xFFU);
  tx_buf[4] = (uint8_t)(payload_len >> 8);
  return 5U;
}

static uint16_t frame_finish(uint16_t pos)
{
  uint8_t x = 0U;
  for (uint16_t i = 2U; i < pos; i++)
  {
    x ^= tx_buf[i];
  }
  tx_buf[pos] = x;
  return (uint16_t)(pos + 1U);
}

static int frame_send(uint16_t len)
{
  tx_busy = 1U;
  tx_start_ms = HAL_GetTick();
  if (HAL_UART_Transmit_DMA(&huart5, tx_buf, len) != HAL_OK)
  {
    tx_busy = 0U;
    stats.errors++;
    return -1;
  }
  stats.frames++;
  stats.bytes += len;
  return 0;
}

/* SELF-HEAL (2026-12-07, refactor A1).  Before this, one lost TX-complete
 * interrupt left tx_busy at 1 for ever and every later frame was refused: the
 * downlink went silent while the car kept running - which is what the 12-07
 * 16:39 field log looks like.  Task context only (BT TX task).
 *   - busy but the UART says it is idle: the completion was lost, clear it;
 *   - busy for longer than any frame can take: abort the stuck DMA, clear it.
 * Returns 1 when the channel is free for a new frame. */
static uint8_t tx_ready(void)
{
  if (tx_busy == 0U)
  {
    return 1U;
  }
  if (huart5.gState == HAL_UART_STATE_READY)
  {
    tx_busy = 0U;
    stats.heals++;
    return 1U;
  }
  if ((uint32_t)(HAL_GetTick() - tx_start_ms) > TX_STUCK_MS)
  {
    (void)HAL_UART_AbortTransmit(&huart5);   /* TX only; RX keeps running */
    tx_busy = 0U;
    stats.heals++;
    return 1U;
  }
  return 0U;
}

static uint32_t bt_found_baud;

static void bt_set_baud(uint32_t baud)
{
  huart5.Init.BaudRate = baud;
  HAL_UART_Init(&huart5);
}

static int bt_command(const char *cmd, uint32_t wait_ms)
{
  uint8_t rx[32];
  uint16_t n = 0U;
  uint8_t ch;
  uint32_t t0;

  __HAL_UART_CLEAR_OREFLAG(&huart5);
  while (HAL_UART_Receive(&huart5, &ch, 1U, 0U) == HAL_OK)
  {
  }
  HAL_UART_Transmit(&huart5, (uint8_t *)cmd, (uint16_t)strlen(cmd), 50U);
  t0 = HAL_GetTick();
  while (((HAL_GetTick() - t0) < wait_ms) && (n < (sizeof(rx) - 1U)))
  {
    if (HAL_UART_Receive(&huart5, &ch, 1U, 5U) == HAL_OK)
    {
      rx[n++] = ch;
    }
  }
  rx[n] = 0U;
  return (strstr((const char *)rx, "OK") != NULL) ? 1 : 0;
}

static void bt_autobaud(void)
{
  static const uint32_t bauds[] = {230400U, 9600U, 115200U, 38400U, 57600U, 19200U, 460800U, 921600U};
  uint32_t i;

  bt_found_baud = 0U;
  for (i = 0U; i < (sizeof(bauds) / sizeof(bauds[0])); i++)
  {
    bt_set_baud(bauds[i]);
    if (bt_command("AT\r\n", 200U) != 0)
    {
      bt_found_baud = bauds[i];
      break;
    }
  }

  if ((bt_found_baud != 0U) && (bt_found_baud != 230400U))
  {
    bt_command("AT+BAUD=230400,NONE\r\n", 300U);
    bt_set_baud(230400U);
    HAL_Delay(200U);
    if (bt_command("AT\r\n", 200U) == 0)
    {
      bt_set_baud(bt_found_baud);
      return;
    }
  }
  bt_set_baud(230400U);
}

uint32_t telemetry_bt_baud(void)
{
  return bt_found_baud;
}

void telemetry_init(void)
{
  memset(&stats, 0, sizeof(stats));
  tx_busy = 0U;
  bt_autobaud();
  telemetry_dma_init();
}

int telemetry_send_data(const imu_sample_t *s, const uint16_t *dist,
                        int16_t x_mm, int16_t y_mm, uint8_t flags)
{
  uint16_t payload_len = (uint16_t)(DATA_FIXED + (SCAN_POINTS * 2U) + 4U + 1U);
  uint16_t pos;

  if (tx_ready() == 0U)
  {
    stats.drops++;
    return -1;
  }

  pos = frame_start(TELEMETRY_DATA, payload_len);
  put16(&tx_buf[pos], (uint16_t)to_centi(s->heading_deg));
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)to_centi(s->gz_dps));
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)to_milli(s->ax_g));
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)to_milli(s->ay_g));
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)SCAN_POINTS);
  pos += 2U;

  for (uint16_t i = 0U; i < SCAN_POINTS; i++)
  {
    put16(&tx_buf[pos], dist[i]);
    pos += 2U;
  }

  /* Pose, APPENDED AFTER the scan so that existing readers keep working: the
   * frame header carries the length and the point count, and both this
   * repository's PC viewer and the drive console stop reading once they have
   * n distances.  Appending is backwards compatible; inserting in the middle
   * would not be. */
  put16(&tx_buf[pos], (uint16_t)x_mm);
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)y_mm);
  pos += 2U;

  /* Status flags, appended after the pose for the same compatibility reason.
   * bit0 = collision-gate bypass, so the PC dashboard can show a red warning
   * over the Bluetooth link alone (the ' BP' suffix of the 1 Hz USB log is not
   * available in an untethered run). */
  tx_buf[pos] = flags;
  pos++;

  pos = frame_finish(pos);
  return frame_send(pos);
}

int telemetry_send_stats(uint32_t frames_sent, uint32_t bytes_per_s,
                         const lidar_stats_t *ls, const imu_stats_t *is)
{
  uint16_t pos;

  if (tx_ready() == 0U)
  {
    stats.drops++;
    return -1;
  }

  pos = frame_start(TELEMETRY_STATS, STATS_LEN);
  put32(&tx_buf[pos], frames_sent);
  pos += 4U;
  put32(&tx_buf[pos], bytes_per_s);
  pos += 4U;
  put32(&tx_buf[pos], ls->packets);
  pos += 4U;
  put32(&tx_buf[pos], ls->invalid);
  pos += 4U;
  put32(&tx_buf[pos], ls->proc_us_max);
  pos += 4U;
  put16(&tx_buf[pos], (uint16_t)((ls->ht_count > 65535U) ? 65535U : ls->ht_count));
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)((ls->tc_count > 65535U) ? 65535U : ls->tc_count));
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)ls->restarts);
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)ls->uart_errors);
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)stats.drops);
  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)is->errors);
  pos += 2U;

  pos = frame_finish(pos);
  return frame_send(pos);
}

void telemetry_on_error(void)
{
  /* Interrupt context, called for ANY UART5 error - and nearly all of them
   * are RECEIVE errors (noise/framing/overrun on the command line).  This
   * used to call HAL_UART_AbortTransmit here, i.e. a receive glitch killed the
   * telemetry frame being sent, from inside an ISR.  Now: only a TX DMA error
   * ends the transmit, and HAL has already done that (gState is READY again),
   * so clearing the flag is all that is left.  A stuck transmit is repaired in
   * task context by tx_ready(). */
  if (huart5.gState == HAL_UART_STATE_READY)
  {
    tx_busy = 0U;
  }
  stats.errors++;
}

int telemetry_send_nav(const telemetry_nav_t *n, const char *log, uint8_t log_len)
{
  uint16_t pos;
  uint16_t i;

  if (n == NULL)
  {
    return -1;
  }
  if (tx_ready() == 0U)
  {
    stats.drops++;
    return -1;
  }
  if (log == NULL)
  {
    log_len = 0U;
  }
  if (log_len > TELEMETRY_NAV_LOG_MAX)
  {
    log_len = (uint8_t)TELEMETRY_NAV_LOG_MAX;
  }

  pos = frame_start(TELEMETRY_NAV, (uint16_t)(TELEMETRY_NAV_FIXED + 1U + log_len +
                                              TELEMETRY_NAV_EXT_LEN));
  put32(&tx_buf[pos], n->t_ms);            pos += 4U;
  put16(&tx_buf[pos], (uint16_t)n->x_mm);  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->y_mm);  pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->heading_cdeg); pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->gz_ddps);      pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->v_mm_s);       pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->w_ddps);       pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->tgt_l);        pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->tgt_r);        pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->fb_l);         pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->fb_r);         pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->pwm_l);        pos += 2U;
  put16(&tx_buf[pos], (uint16_t)n->pwm_r);        pos += 2U;
  tx_buf[pos++] = n->maze_state;
  tx_buf[pos++] = n->planner;
  tx_buf[pos++] = n->flags;
  tx_buf[pos++] = (uint8_t)n->guard;
  put16(&tx_buf[pos], n->plan_us);      pos += 2U;
  put16(&tx_buf[pos], n->plan_us_max);  pos += 2U;
  put16(&tx_buf[pos], n->gyro_sat);     pos += 2U;
  put16(&tx_buf[pos], n->windup);       pos += 2U;
  put16(&tx_buf[pos], n->pivot_holds);  pos += 2U;
  tx_buf[pos++] = n->q_path;
  tx_buf[pos++] = n->goal_col;
  tx_buf[pos++] = n->goal_row;
  tx_buf[pos++] = n->scale_pct;
  tx_buf[pos++] = log_len;
  for (i = 0U; i < (uint16_t)log_len; i++)
  {
    tx_buf[pos++] = (uint8_t)log[i];
  }
  /* extension v1, after the text (telemetry.h) */
  tx_buf[pos++] = (uint8_t)TELEMETRY_NAV_EXT_VER;
  put16(&tx_buf[pos], n->wall_l_mm);    pos += 2U;
  put16(&tx_buf[pos], n->wall_r_mm);    pos += 2U;
  put16(&tx_buf[pos], n->wall_f_mm);    pos += 2U;
  put32(&tx_buf[pos], n->ogm_version);  pos += 4U;
  put16(&tx_buf[pos], n->ogm_known);    pos += 2U;
  put16(&tx_buf[pos], n->ogm_occ);      pos += 2U;
  tx_buf[pos++] = n->why;

  pos = frame_finish(pos);
  return frame_send(pos);
}

void telemetry_on_tx_complete(void)
{
  tx_busy = 0U;
}

uint8_t telemetry_tx_idle(void)
{
  /* Task context (BT TX): same self-heal as a send, so the NAV log text is
   * not held back by a stale busy flag either. */
  return tx_ready();
}

void telemetry_get_stats(telemetry_stats_t *out)
{
  memcpy(out, &stats, sizeof(stats));
}

/* HAL_UART_TxCpltCallback used to live here (UART5 only).  It moved to app.c in
 * Phase C: that callback is now shared with the USART2 log DMA, and two
 * definitions of one weak symbol would either fail to link or silently hide one
 * of the two paths. */
