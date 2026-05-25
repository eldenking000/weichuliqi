#include "encoder.h"
#include <math.h>
#include <stddef.h>

#define LEFT_ENCODER_SIGN   1
#define RIGHT_ENCODER_SIGN -1
#define TIMER_PERIOD       65535  // 16位定时器溢出值

static TIM_HandleTypeDef *s_left_timer;
static TIM_HandleTypeDef *s_right_timer;
static int16_t s_left_last;
static int16_t s_right_last;
static bool s_left_overflow_flag;
static bool s_right_overflow_flag;
static EncoderState_t s_state;

void Encoder_Init(TIM_HandleTypeDef *left_timer, TIM_HandleTypeDef *right_timer)
{
  s_left_timer = left_timer;
  s_right_timer = right_timer;

  HAL_TIM_Encoder_Start(s_left_timer, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(s_right_timer, TIM_CHANNEL_ALL);

  s_left_last = (int16_t)__HAL_TIM_GET_COUNTER(s_left_timer);
  s_right_last = (int16_t)__HAL_TIM_GET_COUNTER(s_right_timer);

  s_left_overflow_flag = false;
  s_right_overflow_flag = false;

  s_state.left_count = 0;
  s_state.right_count = 0;
  s_state.left_delta = 0;
  s_state.right_delta = 0;
  s_state.left_rpm = 0.0f;
  s_state.right_rpm = 0.0f;
  s_state.left_speed_mps = 0.0f;
  s_state.right_speed_mps = 0.0f;
  s_state.robot_speed_mps = 0.0f;
  s_state.robot_omega_rads = 0.0f;
  s_state.left_overflow = false;
  s_state.right_overflow = false;
}

void Encoder_Update(void)
{
  if (s_left_timer == NULL || s_right_timer == NULL) return;

  int16_t left_now  = (int16_t)__HAL_TIM_GET_COUNTER(s_left_timer);
  int16_t right_now = (int16_t)__HAL_TIM_GET_COUNTER(s_right_timer);

  int16_t left_diff  = left_now  - s_left_last;
  int16_t right_diff = right_now - s_right_last;

  // 溢出检测：差值超过半量程说明发生了回绕
  if (left_diff > (int16_t)(TIMER_PERIOD / 2))
  {
    left_diff -= (TIMER_PERIOD + 1);
    s_left_overflow_flag = true;
  }
  else if (left_diff < -(int16_t)(TIMER_PERIOD / 2))
  {
    left_diff += (TIMER_PERIOD + 1);
    s_left_overflow_flag = true;
  }

  if (right_diff > (int16_t)(TIMER_PERIOD / 2))
  {
    right_diff -= (TIMER_PERIOD + 1);
    s_right_overflow_flag = true;
  }
  else if (right_diff < -(int16_t)(TIMER_PERIOD / 2))
  {
    right_diff += (TIMER_PERIOD + 1);
    s_right_overflow_flag = true;
  }

  s_state.left_delta  = LEFT_ENCODER_SIGN  * left_diff;
  s_state.right_delta = RIGHT_ENCODER_SIGN * right_diff;

  s_state.left_count  += s_state.left_delta;
  s_state.right_count += s_state.right_delta;

  s_state.left_overflow  = s_left_overflow_flag;
  s_state.right_overflow = s_right_overflow_flag;
  s_left_overflow_flag  = false;
  s_right_overflow_flag = false;

  // 速度计算
  float left_rev  = (float)s_state.left_delta  / (float)ENCODER_PULSES_PER_REV;
  float right_rev = (float)s_state.right_delta / (float)ENCODER_PULSES_PER_REV;

  // RPM
  float left_rpm  = left_rev  / ENCODER_UPDATE_PERIOD_S * 60.0f;
  float right_rpm = right_rev / ENCODER_UPDATE_PERIOD_S * 60.0f;

  s_state.left_rpm  = left_rpm;
  s_state.right_rpm = right_rpm;

  // 线速度 m/s
  float circumference_m = 2.0f * (float)M_PI * (ENCODER_WHEEL_RADIUS_MM / 1000.0f);
  s_state.left_speed_mps  = left_rpm  * circumference_m / 60.0f;
  s_state.right_speed_mps = right_rpm * circumference_m / 60.0f;

  // 机器人中心速度
  s_state.robot_speed_mps = (s_state.left_speed_mps + s_state.right_speed_mps) * 0.5f;

  // 机器人角速度 rad/s
  s_state.robot_omega_rads = (s_state.right_speed_mps - s_state.left_speed_mps)
                           / (ENCODER_WHEELBASE_MM / 1000.0f);

  s_left_last  = left_now;
  s_right_last = right_now;
}

EncoderState_t Encoder_GetState(void)
{
  return s_state;
}

void Encoder_Reset(void)
{
  if (s_left_timer == NULL || s_right_timer == NULL) return;

  __HAL_TIM_SET_COUNTER(s_left_timer, 0);
  __HAL_TIM_SET_COUNTER(s_right_timer, 0);

  s_left_last  = 0;
  s_right_last = 0;
  s_left_overflow_flag  = false;
  s_right_overflow_flag = false;

  s_state.left_count = 0;
  s_state.right_count = 0;
  s_state.left_delta = 0;
  s_state.right_delta = 0;
  s_state.left_rpm = 0.0f;
  s_state.right_rpm = 0.0f;
  s_state.left_speed_mps = 0.0f;
  s_state.right_speed_mps = 0.0f;
  s_state.robot_speed_mps = 0.0f;
  s_state.robot_omega_rads = 0.0f;
}

void Encoder_GetSpeed(float *left_rpm, float *right_rpm,
                     float *left_mps, float *right_mps)
{
  if (left_rpm  != NULL) *left_rpm  = s_state.left_rpm;
  if (right_rpm != NULL) *right_rpm = s_state.right_rpm;
  if (left_mps  != NULL) *left_mps  = s_state.left_speed_mps;
  if (right_mps != NULL) *right_mps = s_state.right_speed_mps;
}

void Encoder_GetRobotMotion(float *speed_mps, float *omega_rads)
{
  if (speed_mps  != NULL) *speed_mps  = s_state.robot_speed_mps;
  if (omega_rads != NULL) *omega_rads = s_state.robot_omega_rads;
}
