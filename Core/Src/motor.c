/* =============================================================================
 * 【中文导读】motor.c —— 执行层：目标转速 -> PID -> H 桥 PWM
 *
 * 这个文件在整条流水线的最末端：path.c 算出"左右轮各要多少 rpm"，
 * 这里每个控制周期（10 ms）把它变成两路 H 桥的 PWM 占空比。
 *
 * 三层结构，从外到内：
 *   1. motor_set_target_rpm()  收目标（带左右轮标定系数、限幅）
 *   2. motor_update()          目标先过斜坡，再逐个轮子跑 PID
 *   3. apply_outputs()         把 PID 输出写成 TIM4/TIM2 的 CCR（占空比）
 *
 * PID 用的是最普通的位置式：
 *     输出 = kp*误差 + ki*误差累积 + kd*误差变化
 * 误差 = 目标 rpm - 编码器实测 rpm。
 *
 * 为什么 ki 必须这么大（这是本文件最值得讲的一个"为什么"）：
 *   实测这台底盘的被控对象增益约为 0.1 rpm/占空比计数，即
 *     稳态时  rpm = 0.1 * kp * (目标 - 实测)
 *   若只有 P（kp=3），稳态只能到目标的 23% 左右——实测 200 mm/s 的指令
 *   只跑出 57 mm/s。剩下的占空比必须由积分项提供，所以 ki 从 0.15 提到 0.5、
 *   积分上限从 120 提到 4000（0.5*4000=2000 counts，足以盖住 840 counts 的
 *   整个输出范围）。这不是"调参调出来的"，是先算清楚再试出来的。
 *
 * 抗积分饱和（anti-windup）：积分项单独限幅 ±4000，输出再限幅到
 * ±pwm_limit。目标为 0 时直接清空积分器——"停车"不能被历史积分拖住。
 * ========================================================================== */

#include "motor.h"
#include "board_pins.h"
#include "main.h"

#include <stddef.h>

/* PID defaults.
 *
 * The Coding Day 2 values (3.0 / 0.15 / 0) were carried over untuned; on THIS
 * chassis they were measured on 2026-11-17 to be unusable, and the reason is
 * arithmetic, not taste:
 *
 *   plant (loaded, measured): 168 duty counts -> 17 rpm  =>  ~0.1 rpm per count
 *   P-only equilibrium     : speed = 0.1 * kp * (target - speed)
 *                            with kp = 3 that is 23 % of the target speed
 *                            (measured: 57 mm/s for a 200 mm/s command = 28 %)
 *
 * A P controller alone can never hold this plant at the setpoint; the integral
 * term has to supply the steady-state duty.  It could not, because
 * MOTOR_INTEGRAL_LIMIT was 120 and ki 0.15, i.e. a maximum contribution of
 * 18 counts out of 840 - the integrator was effectively disabled.
 *
 * New values: keep P for the fast response, give the integrator enough headroom
 * to supply the full duty range (ki * limit with limit 4000 covers 840 counts
 * with margin), and let the output clamp do the anti-windup that matters.
 * Still to be tuned further under load - this is a first-order fix based on the
 * measurement above, not a validated tuning. */
#define MOTOR_KP_DEFAULT          5.0f
#define MOTOR_KI_DEFAULT          0.50f
#define MOTOR_KD_DEFAULT          0.0f
#define MOTOR_INTEGRAL_LIMIT      4000.0f
#define MOTOR_TARGET_RAMP_STEP    4
#define MOTOR_LEFT_SCALE          1.08f
#define MOTOR_RIGHT_SCALE         1.0f

static motor_handle_t s_motor;

/* Describes the left-wheel PWM timer for the calibration helper.  Registers are
 * driven directly, so only Instance/Init.Period/Init.Prescaler are meaningful. */
static TIM_HandleTypeDef s_htim_motor_l = {0};

/* ------------------------------------------------------------------------- */
/* small helpers                                                             */
/* ------------------------------------------------------------------------- */
static int16_t clamp_s16(int32_t v, int16_t lo, int16_t hi)
{
  if (v < (int32_t)lo)
  {
    return lo;
  }
  if (v > (int32_t)hi)
  {
    return hi;
  }
  return (int16_t)v;
}

static int16_t round_f_to_s16(float v)
{
  return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static uint16_t abs_s16(int16_t v)
{
  return (uint16_t)((v >= 0) ? v : -(int32_t)v);
}

static float clamp_f(float v, float lo, float hi)
{
  if (v < lo)
  {
    return lo;
  }
  if (v > hi)
  {
    return hi;
  }
  return v;
}

static int16_t ramp_step_towards(int16_t cur, int16_t target, int16_t step)
{
  if (cur < target)
  {
    cur = (int16_t)(cur + step);
    if (cur > target)
    {
      cur = target;
    }
  }
  else if (cur > target)
  {
    cur = (int16_t)(cur - step);
    if (cur < target)
    {
      cur = target;
    }
  }
  return cur;
}

/* ------------------------------------------------------------------------- */
/* PID                                                                       */
/* ------------------------------------------------------------------------- */
static void pid_reset(motor_pid_t *pid)
{
  pid->integral   = 0.0f;
  pid->last_error = 0.0f;
  pid->output     = 0.0f;
  pid->last_target = 0;
}

static void pid_init(motor_pid_t *pid, float kp, float ki, float kd)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid_reset(pid);
}

/* 单个轮子的 PID 一步。调用频率 = 控制周期 10 ms，所以这里的"积分"和"微分"
 * 都是按周期离散化的：integral 是误差的累加（不是乘 dt 的严格积分），
 * derivative 是"本周期误差 - 上周期误差"（不是除以 dt 的严格微分）。
 * 两者都把 dt 吸收进了 kp/ki/kd 的整定值里——这是嵌入式里常见的做法，
 * 好处是每周期只要几次浮点乘加；代价是改了控制周期就必须重新整定。 */
static int16_t pid_step(motor_pid_t *pid, int16_t target, int16_t feedback,
                        int16_t pwm_limit)
{
  float error;
  float derivative;
  float output;

  /* 目标为 0 就是"停车"：清空积分器，避免下次启动从一个巨大的历史积分开始
   * （否则车会先冲一下再回落，这叫积分饱和 windup）。 */
  if (target == 0)
  {
    pid_reset(pid);
    return 0;
  }

  error = (float)target - (float)feedback;

  /* ANTI-WINDUP (2026-12-06).  The clamp below (4000 x ki 0.5 = 2000 counts)
   * lets the integrator hold 2.4x the full 840-count output, so after a stretch
   * where the wheel could not reach its target the integrator stayed far past
   * saturation.  A pivot commanded while rolling then asked this wheel to
   * reverse, and it kept driving FORWARD at full PWM until ~2300 counts of
   * error had been worked off - the start of the 12-06 loss of control.
   *   (1) the target changed sign: the stored integral describes the opposite
   *       direction and is worse than nothing -> drop it;
   *   (2) conditional integration: when the output is already clipped and the
   *       new error would push it further the same way, do not accumulate. */
  if (((target > 0) && (pid->last_target < 0)) ||
      ((target < 0) && (pid->last_target > 0)))
  {
    pid->integral = 0.0f;
    pid->last_error = 0.0f;
  }
  pid->last_target = target;

  {
    float trial = clamp_f(pid->integral + error, -MOTOR_INTEGRAL_LIMIT, MOTOR_INTEGRAL_LIMIT);
    float raw = (pid->kp * error) + (pid->ki * trial);

    if (((raw > (float)pwm_limit) && (error > 0.0f)) ||
        ((raw < (float)(-pwm_limit)) && (error < 0.0f)))
    {
      pid->windup_holds++;   /* saturated and pushing further: freeze */
    }
    else
    {
      pid->integral = trial;
    }
  }
  derivative = error - pid->last_error;
  output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);
  /* 输出限幅：PWM 最多打到 pwm_limit（840 * 标定系数），这是第二道闸；
   * 输出被削顶时积分器仍在累加，所以第一道闸（积分限幅）不能省。 */
  output = clamp_f(output, (float)(-pwm_limit), (float)pwm_limit);

  pid->last_error = error;
  pid->output = output;

  return clamp_s16(round_f_to_s16(output), (int16_t)(-pwm_limit), pwm_limit);
}

/* ------------------------------------------------------------------------- */
/* H-bridge output                                                           */
/* ------------------------------------------------------------------------- */
/* Write one wheel's two H-bridge inputs.  Only the active input is PWM'd and
 * the inactive one is forced to 0 first, so the bridge is never briefly
 * commanded to short the supply (CODING_STANDARDS 3.3). */
static void apply_wheel(TIM_TypeDef *tim, uint8_t fwd_ch, uint8_t rev_ch,
                        int16_t pwm, int16_t pwm_limit)
{
  int16_t clamped = clamp_s16(pwm, (int16_t)(-pwm_limit), pwm_limit);
  uint16_t duty;

  if (clamped == 0)
  {
    if (fwd_ch == 1U) { tim->CCR1 = 0U; } else { tim->CCR2 = 0U; }
    if (rev_ch == 1U) { tim->CCR1 = 0U; } else { tim->CCR2 = 0U; }
    return;
  }

  /* 把 [-pwm_limit, +pwm_limit] 的 PID 输出线性映射到 [0, PWM_PERIOD] 的 CCR。
   * 加 pwm_limit/2 是四舍五入；用 uint32_t 先乘后除，避免 16 位溢出。
   * 例：pwm=420、limit=840、PERIOD=840 -> duty=420，正好 50%。 */
  duty = (uint16_t)(((uint32_t)abs_s16(clamped) * BOARD_MOTOR_PWM_PERIOD +
                     (uint16_t)pwm_limit / 2U) / (uint16_t)pwm_limit);

  if (clamped > 0)
  {
    if (rev_ch == 1U) { tim->CCR1 = 0U; } else { tim->CCR2 = 0U; }
    if (fwd_ch == 1U) { tim->CCR1 = duty; } else { tim->CCR2 = duty; }
  }
  else
  {
    if (fwd_ch == 1U) { tim->CCR1 = 0U; } else { tim->CCR2 = 0U; }
    if (rev_ch == 1U) { tim->CCR1 = duty; } else { tim->CCR2 = duty; }
  }
}

static void apply_outputs(int16_t left, int16_t right)
{
#if BOARD_DRIVE_FRAME_REVERSED
  /* 【中文】这辆车是"倒着开"的：车头其实是被动万向轮那端，电机在车尾，
   * 所以正的"前进"指令必须让两个轮子反着转，而且接线叫"左"的轮子其实在
   * 行进方向的右边。于是这里做"交换 + 取反"，与 encoder.c 里的交换取反
   * 严格对应。符号错了是对称的、不会报错，车会朝反方向跑——所以下面把
   * 推导写全。 */
  /* DRIVE FRAME REVERSED: the car travels towards the driven-wheel end (the
   * caster trails), so a positive "forward" command has to turn both wheels the
   * OTHER way - and the wheel wired as "left" is on the travel-right.
   *
   * Derivation, because getting the sign wrong here is symmetric and silent:
   *   u = wheel surface velocity along chassis +y (towards the caster, which is
   *       where a positive command used to send the car)
   *   travel forward is -y, so the travel speed is v = -u, and
   *   omega = (v_R - v_L)/track = (u_B - u_A)/track
   *   The controller asks for v_L = v - w*track/2 and v_R = v + w*track/2, and
   *   with the body reversed B is the travel-LEFT wheel and A the travel-RIGHT:
   *       u_B = -v_L = -v + w*track/2
   *       u_A = -v_R = -v - w*track/2
   *   TIM4 is wired inverted, so apply_wheel(arg) produces u_B = -arg. Hence
   *       TIM2 <- -right      TIM4 <- +left
   *
   * Straight-line check: left = right = +V gives u_A = u_B = -V, i.e. the car
   * moves towards the driven-wheel end.  Left-turn check: w > 0 gives
   * u_B - u_A = w*track > 0, which is counter-clockwise.  Both correct. */
  apply_wheel(BOARD_MOTOR_TIMER, BOARD_MOTOR_L_FORWARD_CH, BOARD_MOTOR_L_REVERSE_CH,
              (int16_t)(-right), s_motor.left_pwm_limit);
  apply_wheel(BOARD_MOTOR2_TIMER, BOARD_MOTOR2_FORWARD_CH, BOARD_MOTOR2_REVERSE_CH,
              left, s_motor.right_pwm_limit);
#else
  int16_t right_signed = (BOARD_MOTOR_RIGHT_INVERT != 0) ? (int16_t)(-right) : right;

  apply_wheel(BOARD_MOTOR_TIMER, BOARD_MOTOR_L_FORWARD_CH, BOARD_MOTOR_L_REVERSE_CH,
              left, s_motor.left_pwm_limit);
  apply_wheel(BOARD_MOTOR2_TIMER, BOARD_MOTOR2_FORWARD_CH, BOARD_MOTOR2_REVERSE_CH,
              right_signed, s_motor.right_pwm_limit);
#endif

  s_motor.output_l = left;
  s_motor.output_r = right;
}

/* ------------------------------------------------------------------------- */
/* timer bring-up                                                            */
/* ------------------------------------------------------------------------- */
/* PWM channel configuration shared by both timers:
 *   CCMR1: CH1 and CH2 in PWM mode 1, both with preload enabled
 *   CCER : both outputs enabled, active high, no complementary output
 * PSC/ARR are set by the caller so that the right-wheel timer can inherit the
 * calibrated prescaler of the left one. */
static void config_pwm_channels(TIM_TypeDef *tim)
{
  tim->CCMR1 = (0x6UL << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
               (0x6UL << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  tim->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
}

static void config_pwm_timebase(TIM_TypeDef *tim, uint16_t psc)
{
  tim->CR1  = 0U;
  tim->PSC  = psc;
  tim->ARR  = (uint32_t)(BOARD_MOTOR_PWM_PERIOD - 1U);
  tim->CCR1 = 0U;
  tim->CCR2 = 0U;
  tim->EGR  = TIM_EGR_UG;
  tim->SR   = 0U;
  tim->CR1  = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void gpio_pins_low(GPIO_TypeDef *port, uint16_t pins)
{
  GPIO_InitTypeDef g = {0};

  HAL_GPIO_WritePin(port, pins, GPIO_PIN_RESET);
  g.Pin   = pins;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(port, &g);
}

void motor_init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* ---- 1. safe state: every H-bridge input driven low as plain GPIO ----- */
  gpio_pins_low(BOARD_MOTOR_L_PORT,
                (uint16_t)(BOARD_MOTOR_L_PIN | BOARD_MOTOR_R_PIN));
  gpio_pins_low(BOARD_MOTOR2_FWD_PORT,
                (uint16_t)(BOARD_MOTOR2_FWD_PIN | BOARD_MOTOR2_REV_PIN));

  /* ---- 2. timers at 0 % duty, before the pins become outputs ----------- */
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  config_pwm_channels(BOARD_MOTOR_TIMER);
  config_pwm_channels(BOARD_MOTOR2_TIMER);
  config_pwm_timebase(BOARD_MOTOR_TIMER,  BOARD_MOTOR_PWM_PSC);
  config_pwm_timebase(BOARD_MOTOR2_TIMER, BOARD_MOTOR_PWM_PSC);

  /* ---- 3. pins to alternate function ----------------------------------- */
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_PULLDOWN;
  g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = BOARD_MOTOR_AF;
  g.Pin       = (uint16_t)(BOARD_MOTOR_L_PIN | BOARD_MOTOR_R_PIN);
  HAL_GPIO_Init(BOARD_MOTOR_L_PORT, &g);

  g.Alternate = BOARD_MOTOR2_AF;
  g.Pin       = BOARD_MOTOR2_FWD_PIN;
  HAL_GPIO_Init(BOARD_MOTOR2_FWD_PORT, &g);
  g.Pin       = BOARD_MOTOR2_REV_PIN;
  HAL_GPIO_Init(BOARD_MOTOR2_REV_PORT, &g);

  /* ---- 4. state ---------------------------------------------------------- */
  s_motor.target_limit   = BOARD_MOTOR_TARGET_LIMIT;
  s_motor.ramp_step      = MOTOR_TARGET_RAMP_STEP;
  s_motor.left_scale     = MOTOR_LEFT_SCALE;
  s_motor.right_scale    = MOTOR_RIGHT_SCALE;
  s_motor.left_pwm_limit = clamp_s16(
      round_f_to_s16((float)BOARD_MOTOR_PWM_MAX_LIMIT * MOTOR_LEFT_SCALE),
      0, (int16_t)BOARD_MOTOR_PWM_PERIOD);
  s_motor.right_pwm_limit = clamp_s16(
      round_f_to_s16((float)BOARD_MOTOR_PWM_MAX_LIMIT * MOTOR_RIGHT_SCALE),
      0, (int16_t)BOARD_MOTOR_PWM_PERIOD);
  s_motor.requested_l = 0;
  s_motor.requested_r = 0;
  s_motor.ramped_l    = 0;
  s_motor.ramped_r    = 0;
  s_motor.output_l    = 0;
  s_motor.output_r    = 0;
  pid_init(&s_motor.pid_l, MOTOR_KP_DEFAULT, MOTOR_KI_DEFAULT, MOTOR_KD_DEFAULT);
  pid_init(&s_motor.pid_r, MOTOR_KP_DEFAULT, MOTOR_KI_DEFAULT, MOTOR_KD_DEFAULT);

  s_htim_motor_l.Instance           = BOARD_MOTOR_TIMER;
  s_htim_motor_l.Init.Period        = (uint32_t)(BOARD_MOTOR_PWM_PERIOD - 1U);
  s_htim_motor_l.Init.Prescaler     = BOARD_MOTOR_PWM_PSC;

  motor_stop();
}

TIM_HandleTypeDef *motor_left_timer_handle(void)
{
  return &s_htim_motor_l;
}

void motor_sync_pwm_clock(void)
{
  /* TIM4 has just been calibrated; TIM2 shares its kernel clock, so inherit
   * the prescaler instead of measuring the same clock twice. */
  BOARD_MOTOR2_TIMER->CR1 &= ~TIM_CR1_CEN;
  BOARD_MOTOR2_TIMER->PSC  = BOARD_MOTOR_TIMER->PSC;
  BOARD_MOTOR2_TIMER->EGR  = TIM_EGR_UG;
  BOARD_MOTOR2_TIMER->SR   = 0U;
  BOARD_MOTOR2_TIMER->CR1 |= TIM_CR1_CEN;
}

/* ------------------------------------------------------------------------- */
/* public control API                                                        */
/* ------------------------------------------------------------------------- */
void motor_stop(void)
{
  s_motor.requested_l = 0;
  s_motor.requested_r = 0;
  s_motor.ramped_l    = 0;
  s_motor.ramped_r    = 0;
  pid_reset(&s_motor.pid_l);
  pid_reset(&s_motor.pid_r);
  apply_outputs(0, 0);
}

void motor_emergency_off(void)
{
  /* Both motor channels of both timers (CH1/CH2, see board_pins.h).  CCR = 0 in
   * PWM mode 1 drives the pin low; UG makes it take effect now instead of at
   * the next period even if CCR preload is enabled. */
  BOARD_MOTOR_TIMER->CCR1 = 0U;
  BOARD_MOTOR_TIMER->CCR2 = 0U;
  BOARD_MOTOR2_TIMER->CCR1 = 0U;
  BOARD_MOTOR2_TIMER->CCR2 = 0U;
  BOARD_MOTOR_TIMER->EGR = TIM_EGR_UG;
  BOARD_MOTOR2_TIMER->EGR = TIM_EGR_UG;
}

void motor_set_duty_percent(int16_t left_percent, int16_t right_percent)
{
  left_percent  = clamp_s16(left_percent, -100, 100);
  right_percent = clamp_s16(right_percent, -100, 100);

  apply_outputs((int16_t)((int32_t)left_percent  * BOARD_MOTOR_PWM_PERIOD / 100),
                (int16_t)((int32_t)right_percent * BOARD_MOTOR_PWM_PERIOD / 100));
}

void motor_set_target_rpm(int16_t left_rpm, int16_t right_rpm)
{
  /* 左右轮各自的限幅 = 目标上限 * 该轮标定系数，再受 PWM 上限约束。
   * MOTOR_LEFT_SCALE=1.08 是左轮的经验标定：同样的逻辑转速，左轮多给 8%，
   * 用来补偿左右电机/减速箱的个体差异。它只影响"下发"，不影响编码器读数。 */
  int16_t l_lim = clamp_s16(
      round_f_to_s16((float)s_motor.target_limit * s_motor.left_scale),
      0, s_motor.left_pwm_limit);
  int16_t r_lim = clamp_s16(
      round_f_to_s16((float)s_motor.target_limit * s_motor.right_scale),
      0, s_motor.right_pwm_limit);

  s_motor.requested_l = clamp_s16(
      round_f_to_s16((float)left_rpm * s_motor.left_scale),
      (int16_t)(-l_lim), l_lim);
  s_motor.requested_r = clamp_s16(
      round_f_to_s16((float)right_rpm * s_motor.right_scale),
      (int16_t)(-r_lim), r_lim);
}

void motor_update(int16_t left_rpm_feedback, int16_t right_rpm_feedback)
{
  /* 目标先过斜坡：每个控制周期最多朝目标走 MOTOR_TARGET_RAMP_STEP(4) rpm。
   * 为什么只给加速加斜坡、减速不给：突然加速会让轮子打滑、电流冲击大；
   * 而"停车"必须立刻执行，所以目标为 0 时直接清零（下面的 if）。
   * 注意斜坡作用在"目标"上，PID 仍在跟踪斜坡后的目标，因此不会引入额外滞后。 */
  /* A zero request snaps to zero instead of ramping down: "stop" must be
   * immediate, only accelerations are ramped. */
  if (s_motor.requested_l == 0)
  {
    s_motor.ramped_l = 0;
  }
  else
  {
    s_motor.ramped_l = ramp_step_towards(s_motor.ramped_l, s_motor.requested_l,
                                         s_motor.ramp_step);
  }

  if (s_motor.requested_r == 0)
  {
    s_motor.ramped_r = 0;
  }
  else
  {
    s_motor.ramped_r = ramp_step_towards(s_motor.ramped_r, s_motor.requested_r,
                                         s_motor.ramp_step);
  }

  apply_outputs(pid_step(&s_motor.pid_l, s_motor.ramped_l, left_rpm_feedback,
                         s_motor.left_pwm_limit),
                pid_step(&s_motor.pid_r, s_motor.ramped_r, right_rpm_feedback,
                         s_motor.right_pwm_limit));
}

void motor_get_output(int16_t *left, int16_t *right)
{
  if (left != NULL)
  {
    *left = s_motor.output_l;
  }
  if (right != NULL)
  {
    *right = s_motor.output_r;
  }
}

void motor_get_targets(int16_t *left, int16_t *right)
{
  if (left != NULL)
  {
    *left = s_motor.ramped_l;
  }
  if (right != NULL)
  {
    *right = s_motor.ramped_r;
  }
}

uint32_t motor_windup_holds(void)
{
  return s_motor.pid_l.windup_holds + s_motor.pid_r.windup_holds;
}

void motor_set_pid_gains(float kp, float ki, float kd)
{
  s_motor.pid_l.kp = kp;
  s_motor.pid_l.ki = ki;
  s_motor.pid_l.kd = kd;
  s_motor.pid_r.kp = kp;
  s_motor.pid_r.ki = ki;
  s_motor.pid_r.kd = kd;
  pid_reset(&s_motor.pid_l);
  pid_reset(&s_motor.pid_r);
}
