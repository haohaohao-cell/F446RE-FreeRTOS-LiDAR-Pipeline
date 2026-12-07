/* =============================================================================
 * 【中文导读】encoder.c —— 编码器测速（TIM1/TIM8 硬件正交解码）
 *
 * 不占用 CPU 去数脉冲：把定时器配成"编码器模式 3"，硬件自己按 A/B 两相的
 * 上下沿做 4 倍频计数（x4 解码），CPU 每个周期只读一次 CNT 差值。
 *   11 线编码器 x 30 减速比 x 4 倍频 = 1320 counts/轮子转一圈
 * 于是   rpm = (Δcounts / 周期ms) * 1000 / 1320 * 60
 *
 * 三个关键点：
 *   1. 16 位计数器会回绕：用 (int16_t)(now - last) 直接做有符号减法，
 *      回绕自然被处理掉（补码减法的性质），不需要 if 判断。
 *   2. 硬件输入滤波 IC1F/IC2F 设成 1111（fDTS/32, N=8，约 3 µs）。原来的
 *      190 ns 太短，电机电刷噪声会被当成真实边沿——实测右轮"反转 265 rpm"
 *      其实全是噪声，这一条是本文件最重要的硬件经验。
 *   3. 速度再做一阶低通（alpha=0.45）后才交给 PID，抑制 10 ms 窗口内的
 *      量化跳动；滤波越重越平滑，但相位滞后越大，PID 会更难稳。
 * ========================================================================== */

#include "encoder.h"
#include "board_pins.h"
#include "main.h"

#include <stddef.h>

/* First-order low-pass on the speed estimate, as in lessonProgram/Encoder.c.
 * 0.45 keeps roughly the same damping the Coding Day 2 code had. */
#define ENCODER_FILTER_ALPHA   0.45f

typedef struct
{
  TIM_TypeDef *tim;
  int8_t       forward_sign;
  int16_t      last_count;     /* previous CNT value, 16-bit wrap is fine  */
  int32_t      total;          /* signed counts since zero                */
  int16_t      rpm;            /* filtered, exposed to the control loop   */
  float        filtered;
  uint8_t      primed;         /* 1 once last_count holds a real sample   */
} encoder_ch_t;

static encoder_ch_t s_left;
static encoder_ch_t s_right;

static float clamp_f(float v, float lo, float hi)
{
  if (v < lo) { return lo; }
  if (v > hi) { return hi; }
  return v;
}

static int16_t round_f_to_s16(float v)
{
  float r = (v >= 0.0f) ? (v + 0.5f) : (v - 0.5f);

  if (r > 32767.0f) { r = 32767.0f; }
  if (r < -32768.0f) { r = -32768.0f; }
  return (int16_t)r;
}

/* ------------------------------------------------------------------------- */
/* timer configuration                                                       */
/* ------------------------------------------------------------------------- */
/* Encoder mode 3 (SMCR = 3): the counter is clocked by both TI1 and TI2 edges,
 * which is the x4 decoding that makes 11 x 30 x 4 = 1320 counts/rev.
 *
 * Input filtering (IC1F/IC2F) is NOT the lessonProgram value any more.
 * lessonProgram used 0011 (fDTS/2, N=8 ~= 190 ns), which is far too short to
 * reject anything a brushed motor injects.  Measured 2026-11-18, right encoder
 * on PA8/PA9 (TIM1):
 *
 *   right channel driven alone, 2 s        dR = +2625  (+~45 rpm)
 *   right channel + left channel, 2 s      dR = -11697 (-~265 rpm)
 *   left channel alone, 2 s                dR =      0
 *
 * The right wheel's own PWM was identical in the first two cases, so its
 * direction cannot have changed: those counts are edges that were never
 * produced by the wheel.  Changing 190 ns to 1111 (fDTS/32, N=8 ~= 3 us) keeps
 * real edges (2200 Hz per channel at 400 rpm, i.e. a 450 us period) and rejects
 * motor noise.  Raise the filter, do not "scale" the wheel in software. */
#define ENCODER_IC_FILTER  15UL   /* ICxF = 1111: fDTS/32, N=8 */

static void qep_config(TIM_TypeDef *tim)
{
  tim->CR1   = 0U;
  tim->PSC   = 0U;
  tim->ARR   = 0xFFFFU;
  tim->CCMR1 = (1UL << TIM_CCMR1_CC1S_Pos) | (1UL << TIM_CCMR1_CC2S_Pos) |
               (ENCODER_IC_FILTER << TIM_CCMR1_IC1F_Pos) |
               (ENCODER_IC_FILTER << TIM_CCMR1_IC2F_Pos);
  tim->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
  tim->SMCR  = 3UL;
  tim->EGR   = TIM_EGR_UG;
  tim->CNT   = 0U;
  tim->CR1   = TIM_CR1_CEN;
}

static void gpio_af(GPIO_TypeDef *port, uint16_t pins, uint32_t af)
{
  GPIO_InitTypeDef g = {0};

  g.Pin       = pins;
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_PULLUP;      /* open-collector hall/optical outputs */
  g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = af;
  HAL_GPIO_Init(port, &g);
}

void encoder_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE();

  gpio_af(BOARD_ENC_R_PORT,
          (uint16_t)(BOARD_ENC_R_CH_A_PIN | BOARD_ENC_R_CH_B_PIN),
          BOARD_ENC_R_AF);
  gpio_af(BOARD_ENC_L_PORT,
          (uint16_t)(BOARD_ENC_L_CH_A_PIN | BOARD_ENC_L_CH_B_PIN),
          BOARD_ENC_L_AF);

  qep_config(BOARD_ENC_R_TIMER);
  qep_config(BOARD_ENC_L_TIMER);

  s_left.tim          = BOARD_ENC_L_TIMER;
  s_left.forward_sign = BOARD_ENC_L_FORWARD_SIGN;
  s_right.tim         = BOARD_ENC_R_TIMER;
  s_right.forward_sign = BOARD_ENC_R_FORWARD_SIGN;

  encoder_zero();
}

void encoder_zero(void)
{
  s_left.last_count  = 0;
  s_left.total       = 0;
  s_left.rpm         = 0;
  s_left.filtered    = 0.0f;
  s_left.primed      = 0U;

  s_right.last_count  = 0;
  s_right.total       = 0;
  s_right.rpm         = 0;
  s_right.filtered    = 0.0f;
  s_right.primed      = 0U;
}

/* ------------------------------------------------------------------------- */
/* sampling                                                                  */
/* ------------------------------------------------------------------------- */
static int16_t read_delta(encoder_ch_t *ch, uint32_t period_ms)
{
  uint16_t now = (uint16_t)ch->tim->CNT;
  int16_t  raw_delta;
  int16_t  signed_delta;

  /* 第一次采样只建立基准：上电时 CNT 是任意值，直接当增量会得到一个巨大的假速度。 */
  if (ch->primed == 0U)
  {
    /* First sample after a zero: the counter may be anywhere, so take the
     * current value as the baseline and report no movement. */
    ch->last_count = (int16_t)now;
    ch->primed     = 1U;
    return 0;
  }

  /* 这里就是 16 位回绕的全部处理：两个 uint16 相减再强转 int16，
   * 只要两次采样之间走过不到半圈（±32767 counts），结果就是真实增量。
   * 10 ms 内轮子不可能转过半圈（1320 counts/rev），所以这个前提成立。 */
  raw_delta    = (int16_t)(now - (uint16_t)ch->last_count);
  ch->last_count = (int16_t)now;
  signed_delta = (int16_t)(raw_delta * ch->forward_sign);

  ch->total += signed_delta;

  if (period_ms != 0U)
  {
    /* counts/ms -> RPM 的换算：先换成每分钟的计数( *60000/period )，
     * 再除以每转计数 1320。60000 = 1000 ms * 60 s。 */
    /* counts/ms -> RPM:  (delta / period_ms) * 1000 / 1320 * 60 */
    float scale = 60000.0f / ((float)period_ms * BOARD_ENC_COUNTS_PER_REV);
    float inst  = (float)signed_delta * scale;

    /* 一阶低通：y = y + alpha*(x - y)。alpha 越大越跟手、越小越平滑。 */
    ch->filtered = clamp_f(ch->filtered + (ENCODER_FILTER_ALPHA *
                                           (inst - ch->filtered)),
                           -32768.0f, 32767.0f);
    ch->rpm = round_f_to_s16(ch->filtered);
  }

  return signed_delta;
}

/* Which physical channel is the car's LEFT wheel, and does its count need to be
 * flipped?
 *
 * Normally: logical left = s_left, counts as-is.
 *
 * BOARD_DRIVE_FRAME_REVERSED: the car travels towards the driven-wheel end, so
 * (a) the channel wired as "left" is on the travel-right, and (b) both wheels
 * turn the opposite way for the same travel direction.  Hence SWAP AND NEGATE,
 * exactly matching the swap-and-negate in motor.c's apply_outputs().
 *
 * This is a compile-time branch on purpose: at -O0 a pair of helper calls would
 * add ~100 bytes to a build that never uses them, and the default build must
 * stay bit-for-bit the demo-proven one. */
int encoder_sample(uint32_t period_ms, int16_t *delta_left, int16_t *delta_right)
{
  /* Both channels are read on every sample, exactly once each: read_delta()
   * consumes the hardware counter, so skipping one would silently lose counts. */
#if BOARD_DRIVE_FRAME_REVERSED
  int16_t dl = (int16_t)(-read_delta(&s_right, period_ms));
  int16_t dr = (int16_t)(-read_delta(&s_left, period_ms));
#else
  int16_t dl = read_delta(&s_left, period_ms);
  int16_t dr = read_delta(&s_right, period_ms);
#endif

  if (delta_left != NULL)
  {
    *delta_left = dl;
  }
  if (delta_right != NULL)
  {
    *delta_right = dr;
  }
  return (period_ms == 0U) ? -1 : 0;
}

#if BOARD_DRIVE_FRAME_REVERSED
int16_t encoder_left_rpm(void)
{
  return (int16_t)(-s_right.rpm);
}

int16_t encoder_right_rpm(void)
{
  return (int16_t)(-s_left.rpm);
}

int32_t encoder_left_total(void)
{
  return -(int32_t)s_right.total;
}

int32_t encoder_right_total(void)
{
  return -(int32_t)s_left.total;
}
#else
int16_t encoder_left_rpm(void)
{
  return s_left.rpm;
}

int16_t encoder_right_rpm(void)
{
  return s_right.rpm;
}

int32_t encoder_left_total(void)
{
  return s_left.total;
}

int32_t encoder_right_total(void)
{
  return s_right.total;
}
#endif
