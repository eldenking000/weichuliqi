#include "motor.h"
#include "main.h"
#include <stddef.h>

static TIM_HandleTypeDef *s_pwm_timer;

#define LEFT_BACKWARD_MIN_PWM 500U
#define LEFT_FORWARD_MAX_PWM MOTOR_PWM_MAX
#define MOTOR_PWM_OFF 0U

static uint16_t Motor_AbsClamp(int16_t pwm)
{
  int32_t value = pwm;
  if (value < 0)
  {
    value = -value;
  }
  return Motor_ClampSpeed((uint16_t)value);
}

uint16_t Motor_ClampSpeed(uint16_t speed)
{
  return (speed > MOTOR_PWM_MAX) ? MOTOR_PWM_MAX : speed;
}

void Motor_Init(TIM_HandleTypeDef *pwm_timer)
{
  s_pwm_timer = pwm_timer;
  HAL_TIM_PWM_Start(s_pwm_timer, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(s_pwm_timer, TIM_CHANNEL_2);
  Motor_Stop();
}

void Motor_Forward(uint16_t speed)
{
  speed = Motor_ClampSpeed(speed);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, speed);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, speed);
}

void Motor_Backward(uint16_t speed)
{
  speed = Motor_ClampSpeed(speed);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, speed);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, speed);
}

void Motor_Left(uint16_t speed)
{
  speed = Motor_ClampSpeed(speed);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, speed);
}

void Motor_Right(uint16_t speed)
{
  speed = Motor_ClampSpeed(speed);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, speed);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, 0);
}

void Motor_Stop(void)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
  if (s_pwm_timer != NULL)
  {
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, 0);
  }
}

void Motor_SetWheelPwm(int16_t left_pwm, int16_t right_pwm)
{
  uint16_t left_abs = Motor_AbsClamp(left_pwm);
  uint16_t right_abs = Motor_AbsClamp(right_pwm);
  uint16_t left_compare = left_abs;

  if (left_pwm < 0 && left_abs < LEFT_BACKWARD_MIN_PWM)
  {
    left_abs = LEFT_BACKWARD_MIN_PWM;
  }
  if (left_pwm > 0 && left_abs > LEFT_FORWARD_MAX_PWM)
  {
    left_abs = LEFT_FORWARD_MAX_PWM;
  }

  if (left_pwm > 0)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    left_compare = (uint16_t)(MOTOR_PWM_MAX - left_abs);
  }
  else if (left_pwm < 0)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    left_compare = MOTOR_PWM_OFF;
  }

  if (right_pwm > 0)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
  }
  else if (right_pwm < 0)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
  }
  else
  {
    if (left_pwm < 0)
    {
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    }
    else
    {
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    }
  }

  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, left_compare);
  __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, right_abs);
}
