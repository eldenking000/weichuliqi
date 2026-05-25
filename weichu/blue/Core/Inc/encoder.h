#ifndef ENCODER_H
#define ENCODER_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define ENCODER_PULSES_PER_REV  390U    // 每转脉冲数
#define ENCODER_WHEEL_RADIUS_MM  33.0f   // 轮子半径 mm
#define ENCODER_WHEELBASE_MM     100.0f  // 轮间距 mm（左右轮中心距）
#define ENCODER_UPDATE_PERIOD_S   0.02f   // 更新周期 20ms

typedef struct {
  int32_t left_count;         // 累计计数（左轮）
  int32_t right_count;        // 累计计数（右轮）
  int32_t left_delta;         // 本次增量（左轮）
  int32_t right_delta;        // 本次增量（右轮）
  float   left_rpm;           // 左轮转速 RPM
  float   right_rpm;          // 右轮转速 RPM
  float   left_speed_mps;     // 左轮线速度 m/s
  float   right_speed_mps;    // 右轮线速度 m/s
  float   robot_speed_mps;    // 机器人中心速度 m/s
  float   robot_omega_rads;   // 机器人角速度 rad/s
  bool    left_overflow;      // 左轮溢出标志
  bool    right_overflow;     // 右轮溢出标志
} EncoderState_t;

void Encoder_Init(TIM_HandleTypeDef *left_timer, TIM_HandleTypeDef *right_timer);
void Encoder_Update(void);
EncoderState_t Encoder_GetState(void);
void Encoder_Reset(void);

// 新增：速度快捷接口
void Encoder_GetSpeed(float *left_rpm, float *right_rpm,
                      float *left_mps, float *right_mps);
void Encoder_GetRobotMotion(float *speed_mps, float *omega_rads);

#endif /* ENCODER_H */
