#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define MOTOR_PWM_MAX 999U

void Motor_Init(TIM_HandleTypeDef *pwm_timer);
void Motor_Forward(uint16_t speed);
void Motor_Backward(uint16_t speed);
void Motor_Left(uint16_t speed);
void Motor_Right(uint16_t speed);
void Motor_Stop(void);
void Motor_SetWheelPwm(int16_t left_pwm, int16_t right_pwm);
uint16_t Motor_ClampSpeed(uint16_t speed);

#endif /* MOTOR_H */
