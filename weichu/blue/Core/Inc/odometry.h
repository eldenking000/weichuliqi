#ifndef ODOMETRY_H
#define ODOMETRY_H

#include "robot_state.h"
#include <stdbool.h>
#include <stdint.h>

/* Odometry calibration parameters.
 * TODO: Measure or confirm these values on the real chassis before relying on
 * odometry for mapping, planning, or return-to-start.
 */
#define ODOM_WHEEL_RADIUS_MM        33.0f
#define ODOM_WHEEL_BASE_MM          100.0f
#define ODOM_ENCODER_TICKS_PER_REV  1560.0f
#define ODOM_GEAR_RATIO             1.0f
#define ODOM_LEFT_DIR_SIGN          1.0f
#define ODOM_RIGHT_DIR_SIGN         1.0f
#define ODOM_LEFT_DISTANCE_SCALE    1.0f
#define ODOM_RIGHT_DISTANCE_SCALE   1.0f

typedef struct {
  float x_mm;
  float y_mm;
  float theta_rad;
  float theta_deg;
  float v_linear_mm_s;
  float v_angular_rad_s;
  float total_distance_mm;
  float left_distance_mm;
  float right_distance_mm;
  float center_distance_mm;
  int32_t left_delta_ticks;
  int32_t right_delta_ticks;
  uint32_t update_ms;
  bool valid;
} OdometryPose_t;

void Odometry_Init(void);
void Odometry_Reset(float x_mm, float y_mm, float theta_rad);
void Odometry_Update(int32_t left_delta_ticks, int32_t right_delta_ticks, uint32_t now_ms);
OdometryPose_t Odometry_GetPose(void);
void Odometry_CopyToRobotStatus(RobotStatus_t *status);

#endif /* ODOMETRY_H */
