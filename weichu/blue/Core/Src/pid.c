#include "pid.h"

void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
  pid->out_min = out_min;
  pid->out_max = out_max;
}

void PID_Reset(PID_t *pid)
{
  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
}

float PID_Update(PID_t *pid, float target, float measured, float dt_s)
{
  float error = target - measured;
  pid->integral += error * dt_s;
  float derivative = (error - pid->prev_error) / dt_s;
  float output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;

  if (output > pid->out_max)
  {
    output = pid->out_max;
  }
  else if (output < pid->out_min)
  {
    output = pid->out_min;
  }

  pid->prev_error = error;
  return output;
}
