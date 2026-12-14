/**
  ******************************************************************************
  * @file    motor_actuators.h
  * @brief   Steering servo (TIM3), rear L298N drive motor (TIM4), longitudinal
  *          pedal dynamics, TIM2 quadrature encoder RPM measurement, and the
  *          closed-loop (PI) speed controller
  ******************************************************************************
  */
#ifndef MOTOR_ACTUATORS_H
#define MOTOR_ACTUATORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ===================== Steering Servo Settings ===================== */
#define SERVO_CENTER_US             1850
#define SERVO_LEFT_US               1280
#define SERVO_RIGHT_US              2280
#define SERVO_ABS_MIN_US            700
#define SERVO_ABS_MAX_US            2300
#define SERVO_SLEW_US               35      /* Max us change per 20 ms tick */
#define SERVO_FINE_US               10      /* ',' / '.' fine trim step (us) */
#define SERVO_TRIM_LIMIT_US         300

/* ===================== Rear Drive Motor Settings =================== */
#define MOTOR_PWM_MIN_PERCENT       40      /* Minimum duty to overcome friction */
#define MOTOR_PWM_MAX_PERCENT       80      /* Max duty on 8V supply */
#define MOTOR_RAMP_STEP_PCT         2       /* Smooth PWM slew per 20 ms tick */

/* Real-car longitudinal pedal dynamics per 20 ms tick (speed_x10: 0 .. 10000) */
#define ACCEL_BASE_X10_PER_TICK     12      /* Gentle initial acceleration response */
#define ACCEL_GAIN_X10_PER_TICK     55      /* Full throttle -> 0..100% in ~3.0s */
#define ENGINE_BRAKE_X10_PER_TICK   28      /* Releasing accel -> coast stop in ~5.0s */
#define ENGINE_DRAG_DIVISOR         350     /* Speed-proportional coasting drag */
#define BRAKE_DECEL_X10_PER_TICK    260     /* Active brake -> proportional stop (~0.4s full) */

/* Encoder parameters */
#define ENC_PPR_MOTOR_SHAFT         11
#define GEAR_RATIO_X10              96
#define ENC_COUNTS_PER_REV_X10      (ENC_PPR_MOTOR_SHAFT * 4 * GEAR_RATIO_X10)

#define MOTOR_DIR_INVERT            0

/* Encoder RPM = counts over a sliding window of N x 20 ms samples (100 ms total):
 * one count in 100 ms is ~1.4 RPM, fine enough for the 50 Hz PI loop. */
#define ENC_WINDOW_SAMPLES          5

/* ============ Closed-loop speed mode (PI + feed-forward) ============
 * The pedal dynamics above still shape the virtual speed (0..10000). Both modes map it
 * through the SAME open-loop duty curve (40..80 %). Open loop applies that duty as is;
 * closed loop turns it into the RPM that duty gives under nominal conditions (the motor
 * model below) and holds that RPM with PI from encoder feedback. Same pedal -> same
 * intended speed, so the two modes can be compared directly.
 * Units: rpm on the gearbox output shaft, duty in % (internally milli-%).
 * Motor model fitted to the 8 V log drive_20261209_153342 (~130 rpm @ 42 %,
 * ~300 rpm @ 68 %): rpm ~= 6.5 x (duty - 22). Targets: 40 % -> ~117 rpm,
 * 80 % -> ~377 rpm. The same model is the feed-forward; the PI only trims. */
#define PI_FF_BIAS_PCT              22      /* Model / feed-forward: duty at which speed ~ 0 */
#define PI_FF_MPCT_PER_RPM          154     /* Model / feed-forward slope: 0.154 %/rpm */
#define PI_KP_X1000                 40      /* 0.04 %/rpm */
#define PI_KI_X1000                 150     /* 0.15 %/(rpm*s) */
#define PI_I_LIMIT_PCT              40      /* Integrator clamp (anti-windup) */
#define PI_SLEW_PCT_PER_TICK        4       /* Max duty increase per 20 ms (decrease is immediate) */
#define PI_OVERSPEED_PCT            5       /* Load released: RPM above target by > 5 % ... */
#define PI_OVERSPEED_MIN_RPM        10      /* ... and by at least 10 rpm (noise at low speed) */
#define PI_I_DUMP_SHIFT             1       /* ... halves a positive integrator every 20 ms */
#define KICK_PCT                    80      /* Stiction break-away duty from standstill */
#define KICK_MAX_TICKS              15      /* ... applied for at most 300 ms */
#define KICK_RETRY_TICKS            25      /* Still stalled 500 ms after a kick -> kick again */
#define KICK_MAX_RETRIES            5       /* Then leave it to the PI (limits stall heating) */
#define KICK_DONE_RPM               10      /* Kick ends as soon as the wheel turns ... */
#define KICK_DONE_COUNTS            2       /* ... or the newest 20 ms sample sees >= 2 counts */
#define SPEED_MODE_STOP_RPM_X10     50      /* |rpm| below 5 counts as standstill */

/* Stall / encoder-fault guard (both modes): high duty but no encoder counts means the
 * wheel is jammed or the encoder is lost. In closed loop the latter would otherwise drive
 * the PI to full duty. Cut the motor and latch until the accel pedal is released. */
#define STALL_FAULT_PCT             60      /* Duty at or above which a stall is suspicious */
#define STALL_FAULT_TICKS           100     /* ... for 2.0 s with no encoder movement */

void    MotorActuators_Init(void);
void    MotorActuators_ImmediateStop(void);

void    MotorActuators_SetSteeringTarget(int16_t steer_permille);
void    MotorActuators_HoldSteering(void);
void    MotorActuators_AdjustTrim(int delta_us, bool apply_now);
void    MotorActuators_ResetTrim(bool apply_now);

void    MotorActuators_StepDrive(uint16_t accel_permille, uint16_t brake_permille);
void    MotorActuators_StepServo(void);
void    MotorActuators_SampleEncoder(uint32_t dt_ms);

/* Requests closed-loop speed mode; the switch happens only at standstill.
 * Returns the mode actually in effect. */
bool    MotorActuators_RequestSpeedMode(bool enable);
bool    MotorActuators_IsSpeedMode(void);
bool    MotorActuators_IsStallFault(void);
int32_t MotorActuators_GetTargetRpmX10(void);

int16_t MotorActuators_GetSteerPermille(void);
int     MotorActuators_GetPulseUs(void);
int32_t MotorActuators_GetSpeedX10(void);
int     MotorActuators_GetOutPct(void);
int32_t MotorActuators_GetRpmX10(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_ACTUATORS_H */
