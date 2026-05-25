#ifndef PID_H
#define PID_H

typedef struct {
  float kp;
  float ki;
  float kd;
  float integral;
  float prev_error;
  float out_min;
  float out_max;
} PID_t;

void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);
void PID_Reset(PID_t *pid);
float PID_Update(PID_t *pid, float target, float measured, float dt_s);

#endif /* PID_H */
