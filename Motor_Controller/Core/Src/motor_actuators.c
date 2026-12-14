/**
  ******************************************************************************
  * @file    motor_actuators.c
  * @brief   Steering servo slew control, L298N pedal physics, TIM2 encoder,
  *          and closed-loop PI speed control
  ******************************************************************************
  */
#include "motor_actuators.h"
#include "main.h"

#include <stdlib.h>

extern TIM_HandleTypeDef htim2;  /* Encoder */
extern TIM_HandleTypeDef htim3;  /* Servo 50Hz */
extern TIM_HandleTypeDef htim4;  /* Motor PWM 2kHz */

#define PWM_ARR                 999

static volatile int16_t s_steer_permille = 0;
static volatile int     s_trim_offset_us = 0;
static volatile int     s_target_us      = SERVO_CENTER_US;
static volatile int     s_pulse_us       = SERVO_CENTER_US;

static volatile int32_t s_speed_x10      = 0;   /* 0 .. 10000 (0..100.0%) */
static volatile int     s_out_pct        = 0;   /* Applied PWM % */
static volatile int32_t s_rpm_x10        = 0;
static uint16_t         s_last_enc_cnt   = 0U;
static int16_t          s_enc_d[ENC_WINDOW_SAMPLES];
static uint16_t         s_enc_dt[ENC_WINDOW_SAMPLES];
static uint8_t          s_enc_idx        = 0U;
static volatile int16_t s_enc_last_d     = 0;   /* Counts in the newest 20 ms sample */

/* Closed-loop speed mode state (touched only from DriveControlTask, plus
 * ImmediateStop which may also run from CanRxDispatchTask) */
static volatile bool    s_speed_mode     = false;
static volatile int32_t s_target_rpm_x10 = 0;
static int32_t          s_pi_i_mpct      = 0;   /* Integrator, milli-% */
static int              s_kick_ticks     = 0;
static int              s_stall_ticks    = 0;   /* Ticks stalled since the last kick ended */
static int              s_kick_retries   = 0;
static bool             s_was_stalled    = true;

/* Stall / encoder-fault guard */
static volatile bool    s_stall_fault    = false;
static int              s_fault_ticks    = 0;

static inline int clampi(int v, int lo, int hi)
{
  return (v < lo) ? lo : (v > hi) ? hi : v;
}

static inline int approach(int now, int target, int step)
{
  if (now < target) return (now + step > target) ? target : now + step;
  if (now > target) return (now - step < target) ? target : now - step;
  return now;
}

static void servo_hw_write(int pulse_us)
{
  int clamped = clampi(pulse_us, SERVO_ABS_MIN_US, SERVO_ABS_MAX_US);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)clamped);
}

static int compute_servo_us(int steer_permille, int trim_us)
{
  int sp  = clampi(steer_permille, -1000, 1000);
  int end = (sp < 0) ? SERVO_LEFT_US : SERVO_RIGHT_US;
  int us  = SERVO_CENTER_US + ((end - SERVO_CENTER_US) * abs(sp)) / 1000 + trim_us;
  return clampi(us, SERVO_ABS_MIN_US, SERVO_ABS_MAX_US);
}

static void motor_hw_write(int pct)
{
  int clamped  = clampi(pct, -100, 100);
  uint32_t ccr = (uint32_t)abs(clamped) * (PWM_ARR + 1U) / 100U;
  int dir      = MOTOR_DIR_INVERT ? -clamped : clamped;

  HAL_GPIO_WritePin(
      MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(
      MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, ccr);
}

/* Open-loop duty curve in milli-% (same mapping as speed_permille_to_pwm_pct, finer) */
static int32_t open_loop_duty_mpct(int speed_permille)
{
  if (speed_permille < 15) return 0;
  int32_t span = (int32_t)(MOTOR_PWM_MAX_PERCENT - MOTOR_PWM_MIN_PERCENT) * 1000;
  int32_t mp   = (int32_t)MOTOR_PWM_MIN_PERCENT * 1000 + (span * (speed_permille - 15)) / 985;
  int32_t hi   = (int32_t)MOTOR_PWM_MAX_PERCENT * 1000;
  return (mp > hi) ? hi : mp;
}

/* RPM (x10) that a given duty produces under nominal conditions (motor model) */
static int32_t nominal_rpm_x10(int32_t duty_mpct)
{
  int32_t r = ((duty_mpct - (int32_t)PI_FF_BIAS_PCT * 1000) * 10) / PI_FF_MPCT_PER_RPM;
  return (r < 0) ? 0 : r;
}

static int speed_permille_to_pwm_pct(int speed_permille)
{
  if (speed_permille < 15) return 0;
  int span = MOTOR_PWM_MAX_PERCENT - MOTOR_PWM_MIN_PERCENT;
  int pct  = MOTOR_PWM_MIN_PERCENT + (span * (speed_permille - 15)) / 985;
  return clampi(pct, MOTOR_PWM_MIN_PERCENT, MOTOR_PWM_MAX_PERCENT);
}

static int ramp_motor(int out, int target)
{
  if (out == target) return out;
  if (out == 0)
  {
    return (target > 0) ? MOTOR_PWM_MIN_PERCENT : -MOTOR_PWM_MIN_PERCENT;
  }

  int sign = (out > 0) ? 1 : -1;
  int mag  = abs(out);
  int goal = (target * sign > 0) ? abs(target) : 0;

  mag = approach(mag, goal, MOTOR_RAMP_STEP_PCT);
  if (mag < MOTOR_PWM_MIN_PERCENT) mag = 0;
  return sign * mag;
}

static void pi_reset(void)
{
  s_pi_i_mpct      = 0;
  s_kick_ticks     = 0;
  s_stall_ticks    = 0;
  s_kick_retries   = 0;
  s_was_stalled    = true;
  s_target_rpm_x10 = 0;
}

/* One 20 ms PI step. Returns the duty % to apply (0..MOTOR_PWM_MAX_PERCENT). */
static int speed_pi_step(int32_t target_rpm_x10, int out_pct)
{
  int32_t meas = s_rpm_x10;
  int32_t err  = target_rpm_x10 - meas;

  int16_t last_d  = s_enc_last_d;
  bool    turning = (last_d >= KICK_DONE_COUNTS) || (last_d <= -KICK_DONE_COUNTS);
  bool    stalled = !turning && (meas < KICK_DONE_RPM * 10);

  /* Break-away: whatever the integrator piled up while the wheel was stuck is far more
   * than the rolling wheel needs (static >> kinetic friction) and would overshoot. */
  if (s_was_stalled && !stalled)
  {
    s_pi_i_mpct = 0;
  }
  s_was_stalled = stalled;

  /* Load released: the duty the integrator built up to fight the friction now drives a
   * free wheel and surges it. Normal integration unwinds that far too slowly (Ki * error),
   * so once the wheel clearly overspeeds, dump the positive integrator geometrically and
   * let feed-forward (the nominal duty for this target) carry the speed back. */
  int32_t over_x10 = (target_rpm_x10 * PI_OVERSPEED_PCT) / 100;
  if (over_x10 < PI_OVERSPEED_MIN_RPM * 10) over_x10 = PI_OVERSPEED_MIN_RPM * 10;
  if (err < -over_x10 && s_pi_i_mpct > 0)
  {
    s_pi_i_mpct >>= PI_I_DUMP_SHIFT;
  }

  int32_t ff_mpct = (int32_t)PI_FF_BIAS_PCT * 1000 + (PI_FF_MPCT_PER_RPM * target_rpm_x10) / 10;
  int32_t p_mpct  = (PI_KP_X1000 * err) / 10;
  int32_t i_next  = s_pi_i_mpct + (PI_KI_X1000 * err * 20) / 10000;
  int32_t i_lim   = (int32_t)PI_I_LIMIT_PCT * 1000;
  if (i_next >  i_lim) i_next =  i_lim;
  if (i_next < -i_lim) i_next = -i_lim;

  int32_t u_mpct  = ff_mpct + p_mpct + i_next;
  int32_t max_mpct = (int32_t)MOTOR_PWM_MAX_PERCENT * 1000;

  /* Conditional integration: freeze the integrator while it would push further into saturation */
  bool sat_hi = (u_mpct > max_mpct) && (err > 0);
  bool sat_lo = (u_mpct < 0) && (err < 0);
  if (!sat_hi && !sat_lo)
  {
    s_pi_i_mpct = i_next;
  }

  int u = clampi((int)((u_mpct + 500) / 1000), 0, MOTOR_PWM_MAX_PERCENT);

  /* Stiction kick: from standstill give a short high duty. It ends on the newest 20 ms
   * encoder sample (the 100 ms RPM window would lag and over-kick). */
  if (stalled && s_kick_ticks < KICK_MAX_TICKS)
  {
    s_kick_ticks++;
    return (u > KICK_PCT) ? u : KICK_PCT;
  }
  s_kick_ticks = KICK_MAX_TICKS;  /* Moving (or kick spent) */

  /* Kick failed to break the wheel loose: retry a limited number of times */
  if (stalled)
  {
    if (++s_stall_ticks >= KICK_RETRY_TICKS && s_kick_retries < KICK_MAX_RETRIES)
    {
      s_kick_retries++;
      s_stall_ticks = 0;
      s_kick_ticks  = 0;
    }
  }
  else
  {
    s_stall_ticks  = 0;
    s_kick_retries = 0;
  }

  /* Rate-limit only increases; dropping duty (e.g. right after the kick) is immediate */
  return (u > out_pct) ? approach(out_pct, u, PI_SLEW_PCT_PER_TICK) : u;
}

void MotorActuators_Init(void)
{
  MotorActuators_ImmediateStop();
  s_steer_permille = 0;
  s_trim_offset_us = 0;
  s_pulse_us       = SERVO_CENTER_US;
  s_target_us      = SERVO_CENTER_US;
  servo_hw_write(SERVO_CENTER_US);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  s_last_enc_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
}

void MotorActuators_ImmediateStop(void)
{
  s_speed_x10 = 0;
  s_out_pct   = 0;
  pi_reset();
  motor_hw_write(0);
}

bool MotorActuators_RequestSpeedMode(bool enable)
{
  if (enable != s_speed_mode)
  {
    int32_t rpm = s_rpm_x10;
    bool standstill = (s_speed_x10 == 0) && (s_out_pct == 0) &&
                      (rpm < SPEED_MODE_STOP_RPM_X10) && (rpm > -SPEED_MODE_STOP_RPM_X10);
    if (standstill)
    {
      s_speed_mode = enable;
      pi_reset();
    }
  }
  return s_speed_mode;
}

bool    MotorActuators_IsSpeedMode(void)      { return s_speed_mode; }
bool    MotorActuators_IsStallFault(void)     { return s_stall_fault; }
int32_t MotorActuators_GetTargetRpmX10(void)  { return s_target_rpm_x10; }

void MotorActuators_SetSteeringTarget(int16_t steer_permille)
{
  int sp = clampi((int)steer_permille, -1000, 1000);
  s_steer_permille = (int16_t)sp;
  s_target_us      = compute_servo_us(sp, s_trim_offset_us);
}

void MotorActuators_HoldSteering(void)
{
  s_target_us = s_pulse_us;
}

void MotorActuators_AdjustTrim(int delta_us, bool apply_now)
{
  s_trim_offset_us = clampi(s_trim_offset_us + delta_us, -SERVO_TRIM_LIMIT_US, SERVO_TRIM_LIMIT_US);
  if (apply_now)
  {
    s_target_us = compute_servo_us(s_steer_permille, s_trim_offset_us);
  }
}

void MotorActuators_ResetTrim(bool apply_now)
{
  s_trim_offset_us = 0;
  if (apply_now)
  {
    s_target_us = compute_servo_us(s_steer_permille, 0);
  }
}

void MotorActuators_StepDrive(uint16_t accel_permille, uint16_t brake_permille)
{
  int32_t spd   = s_speed_x10;
  int32_t accel = (int32_t)accel_permille;
  int32_t brake = (int32_t)brake_permille;

  /* Latched stall / encoder fault: motor stays off until the driver releases the accel */
  if (s_stall_fault)
  {
    if (accel < 20)
    {
      s_stall_fault = false;
      s_fault_ticks = 0;
    }
    else
    {
      MotorActuators_ImmediateStop();
      return;
    }
  }

  if (brake >= 20)
  {
    /* Active braking: engine brake + proportional brake force (Brake Override) */
    int32_t dec = ENGINE_BRAKE_X10_PER_TICK + (BRAKE_DECEL_X10_PER_TICK * brake) / 1000;
    if (brake >= 850) dec += BRAKE_DECEL_X10_PER_TICK;
    spd = (spd > dec) ? (spd - dec) : 0;
  }
  else
  {
    int32_t target_x10 = (accel >= 20) ? (accel * 10) : 0;

    if (spd < target_x10)
    {
      int32_t inc = ACCEL_BASE_X10_PER_TICK + (ACCEL_GAIN_X10_PER_TICK * accel) / 1000;
      spd += inc;
      if (spd > target_x10) spd = target_x10;
    }
    else if (spd > target_x10)
    {
      int32_t dec = ENGINE_BRAKE_X10_PER_TICK + (spd / ENGINE_DRAG_DIVISOR);
      spd -= dec;
      if (spd < target_x10) spd = target_x10;
    }
  }

  if (spd < 0)     spd = 0;
  if (spd > 10000) spd = 10000;

  s_speed_x10 = spd;

  if (!s_speed_mode)
  {
    /* Open loop: virtual speed -> fixed 40..80 % duty map + ramp */
    int target_pct = speed_permille_to_pwm_pct((int)(spd / 10));
    s_out_pct      = ramp_motor(s_out_pct, target_pct);
  }
  else if (brake >= 20 || (spd / 10) < 15)
  {
    /* Closed loop: brake or (near-)zero target cuts drive at once and clears the PI state */
    pi_reset();
    s_out_pct = 0;
  }
  else
  {
    /* Closed loop: virtual speed -> same open-loop duty -> its nominal RPM = target,
     * then PI (+ feed-forward, kick) picks the duty that actually achieves it */
    s_target_rpm_x10 = nominal_rpm_x10(open_loop_duty_mpct((int)(spd / 10)));
    s_out_pct        = speed_pi_step(s_target_rpm_x10, s_out_pct);
  }

  /* Stall / encoder-fault guard (both modes) */
  int16_t last_d = s_enc_last_d;
  bool no_motion = (last_d < KICK_DONE_COUNTS) && (last_d > -KICK_DONE_COUNTS) &&
                   (s_rpm_x10 < KICK_DONE_RPM * 10) && (s_rpm_x10 > -KICK_DONE_RPM * 10);
  if (s_out_pct >= STALL_FAULT_PCT && no_motion)
  {
    if (++s_fault_ticks >= STALL_FAULT_TICKS)
    {
      s_stall_fault = true;
      MotorActuators_ImmediateStop();
      return;
    }
  }
  else
  {
    s_fault_ticks = 0;
  }

  motor_hw_write(s_out_pct);
}

void MotorActuators_StepServo(void)
{
  s_pulse_us = approach(s_pulse_us, s_target_us, SERVO_SLEW_US);
  servo_hw_write(s_pulse_us);
}

/* Call every control tick (20 ms): RPM over the last ENC_WINDOW_SAMPLES samples */
void MotorActuators_SampleEncoder(uint32_t dt_ms)
{
  if (dt_ms == 0U) return;
  uint16_t c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  s_enc_d[s_enc_idx]  = (int16_t)(uint16_t)(c - s_last_enc_cnt);
  s_enc_last_d        = s_enc_d[s_enc_idx];
  s_enc_dt[s_enc_idx] = (uint16_t)((dt_ms > 1000U) ? 1000U : dt_ms);
  s_last_enc_cnt = c;
  s_enc_idx = (uint8_t)((s_enc_idx + 1U) % ENC_WINDOW_SAMPLES);

  int32_t  d_sum  = 0;
  uint32_t dt_sum = 0U;
  for (int k = 0; k < ENC_WINDOW_SAMPLES; k++)
  {
    d_sum  += s_enc_d[k];
    dt_sum += s_enc_dt[k];
  }
  if (dt_sum == 0U) return;
  s_rpm_x10 = (int32_t)((int64_t)d_sum * 6000000LL / ((int64_t)dt_sum * ENC_COUNTS_PER_REV_X10));
}

int16_t MotorActuators_GetSteerPermille(void) { return s_steer_permille; }
int     MotorActuators_GetPulseUs(void)       { return s_pulse_us; }
int32_t MotorActuators_GetSpeedX10(void)      { return s_speed_x10; }
int     MotorActuators_GetOutPct(void)        { return s_out_pct; }
int32_t MotorActuators_GetRpmX10(void)        { return s_rpm_x10; }
