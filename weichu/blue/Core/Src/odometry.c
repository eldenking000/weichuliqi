#include "odometry.h"
#include <math.h>
#include <string.h>

#define ODOM_PI 3.14159265358979323846f

static OdometryPose_t s_pose;
static uint32_t s_last_update_ms;

static float Odometry_NormalizeAngle(float angle_rad)
{
  while (angle_rad > ODOM_PI)
  {
    angle_rad -= 2.0f * ODOM_PI;
  }
  while (angle_rad < -ODOM_PI)
  {
    angle_rad += 2.0f * ODOM_PI;
  }
  return angle_rad;
}

static float Odometry_TicksToMm(int32_t ticks, float dir_sign, float scale)
{
  const float ticks_per_wheel_rev = ODOM_ENCODER_TICKS_PER_REV * ODOM_GEAR_RATIO;
  const float wheel_circumference_mm = 2.0f * ODOM_PI * ODOM_WHEEL_RADIUS_MM;

  if (ticks_per_wheel_rev <= 0.0f)
  {
    return 0.0f;
  }

  return ((float)ticks / ticks_per_wheel_rev) * wheel_circumference_mm * dir_sign * scale;
}

void Odometry_Init(void)
{
  Odometry_Reset(0.0f, 0.0f, 0.0f);
}

void Odometry_Reset(float x_mm, float y_mm, float theta_rad)
{
  memset(&s_pose, 0, sizeof(s_pose));
  s_pose.x_mm = x_mm;
  s_pose.y_mm = y_mm;
  s_pose.theta_rad = Odometry_NormalizeAngle(theta_rad);
  s_pose.theta_deg = s_pose.theta_rad * 180.0f / ODOM_PI;
  s_pose.valid = true;
  s_last_update_ms = 0U;
}

void Odometry_Update(int32_t left_delta_ticks, int32_t right_delta_ticks, uint32_t now_ms)
{
  float left_mm = Odometry_TicksToMm(left_delta_ticks,
                                     ODOM_LEFT_DIR_SIGN,
                                     ODOM_LEFT_DISTANCE_SCALE);
  float right_mm = Odometry_TicksToMm(right_delta_ticks,
                                      ODOM_RIGHT_DIR_SIGN,
                                      ODOM_RIGHT_DISTANCE_SCALE);
  float center_mm = 0.5f * (left_mm + right_mm);
  float dtheta = 0.0f;

  if (ODOM_WHEEL_BASE_MM > 0.0f)
  {
    dtheta = (right_mm - left_mm) / ODOM_WHEEL_BASE_MM;
  }

  float theta_mid = s_pose.theta_rad + (0.5f * dtheta);
  s_pose.x_mm += center_mm * cosf(theta_mid);
  s_pose.y_mm += center_mm * sinf(theta_mid);
  s_pose.theta_rad = Odometry_NormalizeAngle(s_pose.theta_rad + dtheta);
  s_pose.theta_deg = s_pose.theta_rad * 180.0f / ODOM_PI;

  s_pose.left_delta_ticks = left_delta_ticks;
  s_pose.right_delta_ticks = right_delta_ticks;
  s_pose.left_distance_mm = left_mm;
  s_pose.right_distance_mm = right_mm;
  s_pose.center_distance_mm = center_mm;

  if (s_last_update_ms != 0U)
  {
    uint32_t dt_ms = now_ms - s_last_update_ms;
    if (dt_ms > 0U)
    {
      float dt_s = (float)dt_ms / 1000.0f;
      s_pose.v_linear_mm_s = center_mm / dt_s;
      s_pose.v_angular_rad_s = dtheta / dt_s;
    }
  }
  else
  {
    s_pose.v_linear_mm_s = 0.0f;
    s_pose.v_angular_rad_s = 0.0f;
  }

  if (center_mm >= 0.0f)
  {
    s_pose.total_distance_mm += center_mm;
  }
  else
  {
    s_pose.total_distance_mm -= center_mm;
  }

  s_pose.update_ms = now_ms;
  s_pose.valid = true;
  s_last_update_ms = now_ms;
}

OdometryPose_t Odometry_GetPose(void)
{
  return s_pose;
}

void Odometry_CopyToRobotStatus(RobotStatus_t *status)
{
  if (status == NULL)
  {
    return;
  }

  status->odometry.x = s_pose.x_mm;
  status->odometry.y = s_pose.y_mm;
  status->odometry.theta = s_pose.theta_rad;
  status->odometry.theta_deg = s_pose.theta_deg;
  status->odometry.v_linear = s_pose.v_linear_mm_s;
  status->odometry.v_angular = s_pose.v_angular_rad_s;
  status->odometry.distance = s_pose.total_distance_mm;
  status->odometry.left_distance_mm = s_pose.left_distance_mm;
  status->odometry.right_distance_mm = s_pose.right_distance_mm;
  status->odometry.center_distance_mm = s_pose.center_distance_mm;
  status->odometry.left_delta_ticks = s_pose.left_delta_ticks;
  status->odometry.right_delta_ticks = s_pose.right_delta_ticks;
  status->odometry.update_ms = s_pose.update_ms;
  status->odometry.valid = s_pose.valid;
}
