/* =============================================================================
 * 【中文导读】lidar.c —— RPLidar C1 驱动：DMA 收字节，任务里解析
 *
 * 数据通路（这是"中断里绝不做重活"的典型写法）：
 *   USART3 --DMA(循环 2x1024B)--> 半传输/全传输中断 --> 只往队列里丢一个
 *   "数据块描述符"(偏移+长度)，不解析；解析全部在 LiDAR 任务里做。
 *   好处：中断执行时间恒定且极短，波特率 460800 下 1 KB 约 22 ms 来一次，
 *   任务有充足时间跟上；万一跟不上，队列满就丢块并计数，不会在中断里卡死。
 *
 * RPLidar 的 5 字节测量帧（小端，位域是拼起来的）：
 *   byte0: bit7..2 = quality(信号质量)，bit1..0 = 校验位
 *   byte1: bit7..1 = angle 低 7 位，bit0 = 起始标志/校验位
 *   byte2:          = angle 高 8 位        -> angle_q6 = (b1>>1)|(b2<<7)
 *   byte3:          = distance 低 8 位
 *   byte4:          = distance 高 8 位     -> dist_q2  = b3|(b4<<8)
 *   角度单位是 1/64 度，距离单位是 1/4 mm，所以代码里要 >>6 和 >>2。
 *
 * 解析后写进"360 格滚动图"：
 *   scan_dist[bin]        该方向最近一次测到的距离（PC 点云一直读它）
 *   scan_stamp_ms[bin]    该方向最近一次"被扫到"的时刻（不管有没有回波）
 *   scan_has_return[bin]  该方向最近一次有没有回波
 * 后两个是给防撞门用的：只有"最近真的看过"的方向才可信，太旧就 STALE。
 *
 * 流看门狗：C1 掉电重连后不会自己开始扫描，必须重发 SCAN 命令(0xA5 0x20)。
 * 所以 1 s 收不到完整块就认为流丢了，清同步状态并每秒重发一次 SCAN。
 * ========================================================================== */

/* -----------------------------------------------------------------------------
 * lidar.c - RPLidar C1 driver, RTOS-side block parser
 *
 * Block 4.5 split of responsibilities:
 *
 *   [USART3 + DMA1_Stream1]  circular buffer of LIDAR_DMA_SIZE bytes
 *            |
 *            |-- DMA half-complete IRQ --> lidar_on_half()   --+
 *            |-- DMA complete IRQ      --> lidar_on_full()   --+--> Queue 1
 *            |-- USART3 error IRQ      --> lidar_on_uart_error()+
 *            |
 *            v  (raw bytes STAY here in memory)
 *   lidar_parser_process()   <- LiDAR Parser Task, reads offset/length
 *            |
 *            +--> persistent 360-bin scan  (used by the telemetry frame)
 *            +--> lidar_result_t           --> Queue 2 --> Output/Debug Task
 *
 * Nothing in this file is allowed to parse LiDAR data inside an interrupt.
 * -------------------------------------------------------------------------- */

#include "lidar.h"
#include "main.h"
#include "app_rtos.h"
#include <string.h>

extern UART_HandleTypeDef huart3;

/* Raw circular DMA destination.  Deliberately a plain global so that the
 * parser task can read it directly from any block offset. */
uint8_t lidar_dma_buf[LIDAR_DMA_SIZE];

/* ---- persistent scan map (written only by the parser task) --------------- */
static uint16_t scan_dist[LIDAR_BINS];
static uint8_t  scan_qual[LIDAR_BINS];
/* Per-bearing evidence for the collision guard.  scan_dist keeps the last
 * distance forever (the PC viewer depends on that), so "when was this bearing
 * actually measured, and did it end with an echo" has to be tracked apart. */
static uint32_t scan_stamp_ms[LIDAR_BINS];
static uint8_t  scan_has_return[LIDAR_BINS];
static uint16_t scan_turn[LIDAR_BINS];
static uint16_t turn_id, completed_turn, previous_angle;
static uint8_t angle_valid, turn_started, block_valid;
static uint16_t previous_block;
static uint32_t scan_epoch_ms;   /* HAL tick of the block being parsed */

/* ---- cumulative diagnostics --------------------------------------------- */
static lidar_stats_t stats;

/* ---- per-block accumulator (parser task only) ---------------------------- */
static lidar_result_t blk;
static uint8_t blk_touched[(LIDAR_BINS + 7U) / 8U];

/* ---- stream synchroniser state (parser task only) ------------------------ */
static uint8_t pend[5];
static uint8_t pend_n;
static uint8_t desc_n;
static uint8_t in_scan;
static uint32_t last_cmd_ms;

/* ---- stream watchdog ---------------------------------------------------- */
/* The RPLidar C1 does not stream after it is power-cycled: it needs the SCAN
 * command (0xA5 0x20) again.  So "no completed block for a while" must be
 * treated as "the stream is gone, unlock and ask for SCAN again", otherwise a
 * LiDAR that was unplugged and replugged (or that reset itself) would stay
 * silent forever.  This is what makes the demonstrate-the-recovery step work. */
#define LIDAR_STREAM_TIMEOUT_MS   1000U   /* no block for this long = lost     */
#define LIDAR_RESYNC_BLOCKS       50U     /* blocks without descriptor = mid-stream */

static volatile uint32_t last_block_ms;   /* updated in the ISR                */
static uint16_t sync_wait_blocks;         /* blocks seen while still unlocked  */
static uint8_t  stream_lost;

/* ---- debug-console requests -------------------------------------------- */
/* Set by the Output task when 's' / 'g' is typed on USART2; acted on by the
 * parser task so that in_scan / pend / desc_n keep exactly one owner. */
static volatile uint8_t req_stop;
static volatile uint8_t req_resume;
static uint8_t paused;                    /* deliberately stopped by the user  */

/* ---- ISR <-> task handshake --------------------------------------------- */
static volatile uint8_t rearm_pending;   /* set while a restart is queued      */
static volatile uint16_t block_seq;      /* incremented for every block        */

static const uint8_t scan_cmd[2] = {0xA5U, 0x20U};
static const uint8_t stop_cmd[2] = {0xA5U, 0x25U};

/* RPLidar SCAN-mode response descriptor: A5 5A 05 00 00 40 81 */
static const uint8_t desc[7] = {0xA5U, 0x5AU, 0x05U, 0x00U, 0x00U, 0x40U, 0x81U};

/* ========================================================================== */
/* helpers                                                                    */
/* ========================================================================== */

static uint32_t cycles_per_us(void)
{
  uint32_t f = SystemCoreClock / 1000000U;
  return (f == 0U) ? 1U : f;
}

static void send_cmd(const uint8_t *cmd, uint16_t len)
{
  HAL_UART_Transmit(&huart3, (uint8_t *)cmd, len, 20U);
  last_cmd_ms = HAL_GetTick();
  stats.commands++;
}

/* ========================================================================== */
/* public: start / stop / restart                                             */
/* ========================================================================== */

void lidar_init(void)
{
  memset(&stats, 0, sizeof(stats));
  memset(scan_dist, 0, sizeof(scan_dist));
  memset(scan_qual, 0, sizeof(scan_qual));
  memset(scan_stamp_ms, 0, sizeof(scan_stamp_ms));   /* 0 = never seen */
  memset(scan_has_return, 0, sizeof(scan_has_return));
  memset(scan_turn, 0, sizeof(scan_turn));
  turn_id = completed_turn = 0U;
  angle_valid = turn_started = block_valid = 0U;
  scan_epoch_ms = 0U;
  pend_n = 0U;
  desc_n = 0U;
  in_scan = 0U;
  rearm_pending = 0U;
  block_seq = 0U;
  sync_wait_blocks = 0U;
  stream_lost = 1U;                 /* nothing received yet */
  req_stop = 0U;
  req_resume = 0U;
  paused = 0U;
  last_block_ms = HAL_GetTick();
  HAL_UART_Receive_DMA(&huart3, lidar_dma_buf, LIDAR_DMA_SIZE);
  send_cmd(scan_cmd, sizeof(scan_cmd));
}

void lidar_stop(void)
{
  HAL_UART_AbortReceive(&huart3);
  send_cmd(stop_cmd, sizeof(stop_cmd));
}

/* Re-arm the circular DMA reception and restart the parser state machine.
 * Runs in task context only (see lidar_parser_service). */
void lidar_restart(void)
{
  stats.restarts++;
  HAL_UART_AbortReceive(&huart3);
  pend_n = 0U;
  desc_n = 0U;
  in_scan = 0U;
  angle_valid = turn_started = block_valid = 0U;
  completed_turn = 0U;
  sync_wait_blocks = 0U;
  stream_lost = 1U;
  last_block_ms = HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart3, lidar_dma_buf, LIDAR_DMA_SIZE) != HAL_OK)
  {
    stats.restart_fail++;
  }
  send_cmd(scan_cmd, sizeof(scan_cmd));
  rearm_pending = 0U;
}

/* ========================================================================== */
/* interrupt context - deliberately trivial                                   */
/* ========================================================================== */

static void post_block(uint16_t offset)
{
  lidar_block_desc_t d;

  if (rearm_pending != 0U)
  {
    return;   /* a re-arm is already queued, do not describe stale data */
  }

  d.offset = offset;
  d.length = LIDAR_HALF_SIZE;
  d.block_id = block_seq++;
  d.kind = (uint8_t)LIDAR_BLOCK_DATA;
  d.reserved = 0U;
  d.isr_cycles = DWT->CYCCNT;

  /* feed the stream watchdog (plain 32-bit store, ISR-safe) */
  last_block_ms = HAL_GetTick();
  if (in_scan == 0U)
  {
    if (sync_wait_blocks < 0xFFFFU)
    {
      sync_wait_blocks++;
    }
  }

  stats.blocks++;
  if (app_rtos_post_block(&d) != 0)
  {
    stats.q_full++;   /* parser task fell behind: drop, the block is lost */
  }
}

void lidar_on_half(void)
{
  stats.ht_count++;
  post_block(0U);
}

void lidar_on_full(void)
{
  stats.tc_count++;
  post_block(LIDAR_HALF_SIZE);
}

void lidar_on_uart_error(void)
{
  lidar_block_desc_t d;

  stats.uart_errors++;
  if (rearm_pending != 0U)
  {
    return;
  }
  rearm_pending = 1U;

  d.offset = 0U;
  d.length = 0U;
  d.block_id = block_seq++;
  d.kind = (uint8_t)LIDAR_BLOCK_UART_ERROR;
  d.reserved = 0U;
  d.isr_cycles = DWT->CYCCNT;

  (void)app_rtos_post_block(&d);
}

/* ========================================================================== */
/* parser task side: byte-stream decoding                                    */
/* ========================================================================== */

static void touch_bin(uint16_t bin)
{
  blk_touched[bin >> 3] |= (uint8_t)(1U << (bin & 7U));
}

static void decode_packet(const uint8_t *p)
{
  /* 按协议把 5 个字节拆成 角度/距离/质量/有效位。
   * 注意 angle_q6 是"1/64 度"为单位的整数，dist_q2 是"1/4 mm"为单位；
   * 定点数是为了不让传感器传浮点，主机端再除。 */
  uint16_t angle_q6 = (uint16_t)(((uint16_t)p[1] >> 1) | ((uint16_t)p[2] << 7));
  uint16_t dist_q2  = (uint16_t)((uint16_t)p[3] | ((uint16_t)p[4] << 8));
  uint8_t  quality  = (uint8_t)(p[0] >> 2);
  uint8_t  valid    = (uint8_t)(p[1] & 0x01U);

  blk.packets++;
  stats.packets++;

  /* valid=0 或角度超出 360° 都是帧错误：计进 invalid，不污染地图。 */
  if ((valid == 0U) || (angle_q6 >= (LIDAR_BINS * 64U)))
  {
    blk.invalid++;
    stats.invalid++;
    return;
  }
  /* Revolution IDs follow the angular wrap in the C1 legacy stream. */
  if (angle_valid && previous_angle >= 270U * 64U && angle_q6 < 90U * 64U)
  {
    completed_turn = turn_started ? turn_id : 0U;
    if (++turn_id == 0U) { turn_id++; }
    turn_started = 1U;
  }
  previous_angle = angle_q6;
  angle_valid = 1U;
  scan_turn[angle_q6 >> 6] = turn_started ? turn_id : 0U;

  if (dist_q2 == 0U)
  {
    /* 这个方向没有回波（吸光/超量程）。地图里保留旧距离（点云要连续），
     * 但时间戳和 has_return=0 必须更新——防撞门要靠它们判断"这一束是新的"。 */
    /* No echo on this bearing.  The distance stays as it was (the telemetry
     * frame and the PC viewer read a rolling map), but the timestamp and the
     * "this bearing was looked at and saw nothing" flag are what the guard
     * needs - see lidar_get_scan_aged(). */
    blk.no_return++;
    stats.no_return++;
    {
      uint16_t bin = (uint16_t)(angle_q6 >> 6);
      scan_stamp_ms[bin] = scan_epoch_ms;
      scan_has_return[bin] = 0U;
    }
    return;
  }

  /* angle_q6 >> 6 就是 0..359 的整数度；dist_q2 >> 2 是毫米。 */
  uint16_t bin = (uint16_t)(angle_q6 >> 6);
  uint16_t mm  = (uint16_t)(dist_q2 >> 2);
  uint8_t  sector = (uint8_t)(bin / (LIDAR_BINS / LIDAR_SECTORS));

  blk.valid++;
  scan_dist[bin] = mm;
  scan_qual[bin] = quality;
  scan_stamp_ms[bin] = scan_epoch_ms;
  scan_has_return[bin] = 1U;
  touch_bin(bin);

  if (mm < blk.min_mm) { blk.min_mm = mm; }
  if (mm > blk.max_mm) { blk.max_mm = mm; }

  {
    uint16_t cm = (uint16_t)(mm / 10U);
    if (cm > 255U) { cm = 255U; }
    if ((blk.sector_min_cm[sector] == LIDAR_SECTOR_EMPTY) ||
        (cm < blk.sector_min_cm[sector]))
    {
      blk.sector_min_cm[sector] = (uint8_t)cm;
    }
  }
}

/* 逐字节走一个 DMA 块。两个状态机叠在一起：
 *   - 还没同步：在字节流里找 7 字节的 SCAN 响应头 A5 5A 05 00 00 40 81；
 *   - 已同步：每 5 字节组一帧，并用两个"校验位"确认帧边界。
 * 同步状态(desc_n/pend_n/in_scan)必须跨块保存：一帧可能正好被 1 KB 的
 * DMA 块边界劈成两半，这是这个驱动最容易写错的地方。 */
/* Walk one DMA block of the continuous LiDAR byte stream.
 * The synchroniser state (desc_n / pend_n / in_scan) is intentionally kept
 * across blocks, because a LiDAR packet may straddle two DMA blocks. */
static void process_block(const uint8_t *buf, uint16_t len)
{
  for (uint16_t i = 0U; i < len; i++)
  {
    uint8_t b = buf[i];
    stats.bytes++;

    if (in_scan == 0U)
    {
      /* Hunting for the SCAN-mode descriptor */
      if (b == desc[desc_n])
      {
        desc_n++;
        if (desc_n == sizeof(desc))
        {
          desc_n = 0U;
          in_scan = 1U;
          pend_n = 0U;
          stats.syncs++;
          blk.syncs++;
        }
      }
      else
      {
        desc_n = (uint8_t)((b == desc[0]) ? 1U : 0U);
      }
      continue;
    }

    pend[pend_n++] = b;

    /* 帧内校验（RPLidar 协议）：
     *   byte0.bit0 = (byte0>>1) 的奇偶校验位，所以 (b ^ (b>>1)) & 1 必须为 1；
     *   byte1.bit0 = 帧起始标志，必须为 1。
     * 任何一条不满足就说明错位了：丢掉当前字节、重新找帧头。
     * 这两个条件只检查 2 个 bit，不是强校验，但对连续流足够——
     * 真正的"对齐"由 SCAN 响应头和 5 字节固定长度共同保证。 */
    if ((pend_n == 1U) && ((((pend[0] ^ (pend[0] >> 1)) & 0x01U)) == 0U))
    {
      pend_n = 0U;
      stats.slips++;
      blk.slips++;
      continue;
    }
    if ((pend_n == 2U) && ((pend[1] & 0x01U) == 0U))
    {
      pend[0] = pend[1];
      pend_n = (uint8_t)(((((pend[0] ^ (pend[0] >> 1)) & 0x01U)) != 0U) ? 1U : 0U);
      stats.slips++;
      blk.slips++;
      continue;
    }
    if (pend_n == 5U)
    {
      pend_n = 0U;
      decode_packet(pend);
    }
  }
}

void lidar_parser_process(const lidar_block_desc_t *desc_in, lidar_result_t *out)
{
  uint32_t t_entry = DWT->CYCCNT;   /* task woken up: handover ends here   */
  uint32_t t0;
  uint32_t dt;
  uint32_t cpu;

  /* ISR -> task wake-up latency.  Must be sampled BEFORE any parsing work,
   * otherwise it would also contain the parse time. */
  cpu = cycles_per_us();

  memset(&blk, 0, sizeof(blk));
  memset(blk_touched, 0, sizeof(blk_touched));
  /* One timestamp for the whole block: 1024 bytes at 460800 baud are ~22 ms of
   * stream, so a per-packet HAL_GetTick() would buy nothing but a call per
   * packet. */
  scan_epoch_ms = HAL_GetTick();
  for (uint8_t s = 0U; s < LIDAR_SECTORS; s++)
  {
    blk.sector_min_cm[s] = LIDAR_SECTOR_EMPTY;
  }
  blk.min_mm = 0xFFFFU;
  blk.max_mm = 0U;
  blk.block_id = desc_in->block_id;
  blk.length = desc_in->length;

  blk.handover_us = (t_entry - desc_in->isr_cycles) / cpu;

  t0 = DWT->CYCCNT;

  if (desc_in->kind == (uint8_t)LIDAR_BLOCK_DATA)
  {
    if (block_valid && (uint16_t)(previous_block + 1U) != desc_in->block_id)
    {
      pend_n = 0U;
      angle_valid = turn_started = 0U;
      completed_turn = 0U;
    }
    previous_block = desc_in->block_id;
    block_valid = 1U;
    process_block(&lidar_dma_buf[desc_in->offset], desc_in->length);
  }

  /* counted nodes = popcount of touched bins */
  {
    uint16_t nodes = 0U;
    for (uint8_t i = 0U; i < sizeof(blk_touched); i++)
    {
      uint8_t v = blk_touched[i];
      while (v != 0U)
      {
        nodes = (uint16_t)(nodes + (v & 1U));
        v >>= 1;
      }
    }
    blk.nodes = nodes;
  }

  if (blk.min_mm == 0xFFFFU)
  {
    blk.min_mm = 0U;   /* no return at all in this block */
  }

  dt = DWT->CYCCNT - t0;
  blk.parse_us = dt / cpu;

  if (blk.parse_us + blk.handover_us > stats.proc_us_max)
  {
    stats.proc_us_max = blk.parse_us + blk.handover_us;
  }
  blk.synced = in_scan;

  *out = blk;
}

void lidar_parser_service(void)
{
  uint32_t now = HAL_GetTick();

  /* (a) operator asked for a deliberate stop / restart from the console.
   * Handled here, in the parser task, so the stream state machine still has
   * exactly one owner. */
  if (req_stop != 0U)
  {
    req_stop = 0U;
    paused = 1U;
    HAL_UART_AbortReceive(&huart3);
    send_cmd(stop_cmd, sizeof(stop_cmd));
    in_scan = 0U;
    pend_n = 0U;
    desc_n = 0U;
    sync_wait_blocks = 0U;
    return;
  }
  if (req_resume != 0U)
  {
    req_resume = 0U;
    paused = 0U;
    lidar_restart();
    return;
  }
  if (paused != 0U)
  {
    return;   /* stopped on purpose: keep every watchdog quiet */
  }

  /* (0) a UART/DMA error was signalled by the ISR: re-arm in task context */
  if (rearm_pending != 0U)
  {
    lidar_restart();
    return;
  }

  /* (1) Stream watchdog.  No completed DMA block for LIDAR_STREAM_TIMEOUT_MS
   * means the sensor is gone, was power-cycled, or reset itself.  Drop the
   * lock so the SCAN command is re-issued - the C1 does NOT stream by itself
   * after power-up, so without this a replugged LiDAR would stay silent. */
  if ((uint32_t)(now - last_block_ms) > LIDAR_STREAM_TIMEOUT_MS)
  {
    if (stream_lost == 0U)
    {
      stats.stream_losses++;
    }
    stream_lost = 1U;
    in_scan = 0U;
    pend_n = 0U;
    desc_n = 0U;
    sync_wait_blocks = 0U;
    last_block_ms = now;      /* do not retrigger on every call */
  }
  else
  {
    stream_lost = 0U;
  }

  if (stream_lost != 0U)
  {
    /* Retry the SCAN command once per second until data comes back. */
    if ((uint32_t)(now - last_cmd_ms) >= LIDAR_STREAM_TIMEOUT_MS)
    {
      send_cmd(scan_cmd, sizeof(scan_cmd));
    }
  }
  else if ((in_scan == 0U) && (sync_wait_blocks >= LIDAR_RESYNC_BLOCKS))
  {
    /* Data IS arriving but the A5 5A descriptor never showed up: this is a
     * mid-stream start (e.g. the sensor was already scanning).  Assume the
     * frame alignment rather than keep the stream locked out forever. */
    in_scan = 1U;
    pend_n = 0U;
  }
  else
  {
    /* data flowing, still hunting for the descriptor - nothing to do */
  }
}

/* ========================================================================== */
/* shared with the Output/Debug task                                          */
/* ========================================================================== */

void lidar_get_scan(uint16_t *dist_mm, uint8_t *quality)
{
  memcpy(dist_mm, scan_dist, sizeof(scan_dist));
  memcpy(quality, scan_qual, sizeof(scan_qual));
}

uint32_t lidar_get_scan_aged(uint16_t *dist_mm, uint32_t *age_ms, uint8_t *have_return)
{
  uint32_t now = HAL_GetTick();
  uint16_t i;

  if ((dist_mm == NULL) || (age_ms == NULL) || (have_return == NULL))
  {
    return now;
  }

  memcpy(dist_mm, scan_dist, sizeof(scan_dist));
  memcpy(have_return, scan_has_return, sizeof(scan_has_return));

  for (i = 0U; i < LIDAR_BINS; i++)
  {
    uint32_t stamp = scan_stamp_ms[i];

    /* A zero stamp means "never measured since init".  Reporting it as a huge
     * age is the honest answer: it is not fresh, and the guard rejects it as
     * STALE instead of treating the empty map as a clear field. */
    age_ms[i] = (stamp == 0U) ? 0xFFFFFFFFU : (uint32_t)(now - stamp);
  }
  return now;
}

uint16_t lidar_completed_turn(void)
{
  return completed_turn;
}

const uint16_t *lidar_scan_turns(void)
{
  return scan_turn;
}

/* Quality is a separate, optional copy: the collision guard has no use for it,
 * and the map filter wants it (a distance with quality 0 is not a surface).
 * Kept out of lidar_get_scan_aged() so no existing caller changes behaviour. */
void lidar_get_quality(uint8_t *quality)
{
  if (quality != NULL)
  {
    memcpy(quality, scan_qual, sizeof(scan_qual));
  }
}

void lidar_get_stats(lidar_stats_t *out)
{
  memcpy(out, &stats, sizeof(stats));
}

/* --------------------------------------------------------------------------
 * Debug-console requests.  Called from the Output task (or any task); they
 * only raise a flag, the parser task does the work.  Single-byte volatile
 * stores are atomic on Cortex-M, so no lock is needed.
 * -------------------------------------------------------------------------- */
void lidar_request_stop(void)
{
  req_stop = 1U;
}

void lidar_request_resume(void)
{
  req_resume = 1U;
}
