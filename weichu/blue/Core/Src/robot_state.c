#include "robot_state.h"
#include <string.h>

// 鏈哄櫒浜哄弬鏁帮紙鏍规嵁瀹為檯纭欢璋冩暣锛?
#define WHEEL_BASE_MM         105.0f   // 宸﹀彸杞腑蹇冭窛 (mm)
#define WHEEL_CIRCUMFERENCE_MM 220.0f  // 杞瓙鍛ㄩ暱 (mm)
#define ENCODER_PULSES_PER_REV 400U    // 缂栫爜鍣ㄦ瘡杞剦鍐叉暟
#define GEAR_RATIO             30U     // 鍑忛€熸瘮

// 绠€鍗曠殑涓夎杩戜技鍑芥暟锛堥伩鍏嶉摼鎺ath搴擄級
static inline float fast_cos(float x)
{
  // 褰掍竴鍖栧埌 [-PI, PI]
  while (x > 3.14159f) x -= 2.0f * 3.14159f;
  while (x < -3.14159f) x += 2.0f * 3.14159f;
  
  // 浜屾杩戜技: cos(x) 鈮?1 - x^2/2
  float x2 = x * x;
  return 1.0f - x2 * 0.5f + x2 * x2 * 0.04167f;
}

static inline float fast_sin(float x)
{
  // 褰掍竴鍖栧埌 [-PI, PI]
  while (x > 3.14159f) x -= 2.0f * 3.14159f;
  while (x < -3.14159f) x += 2.0f * 3.14159f;
  
  // 浜屾杩戜技: sin(x) 鈮?x - x^3/6
  float x2 = x * x;
  return x - x * x2 * 0.16667f + x * x2 * x2 * 0.00833f;
}

void RobotStatus_Init(RobotStatus_t *status)
{
  memset(status, 0, sizeof(RobotStatus_t));
  
  status->mode = ROBOT_MODE_IDLE;
  status->nav_state = NAV_STATE_IDLE;
  status->manual_speed = ROBOT_DEFAULT_MANUAL_SPEED;
  
  // 浼犳劅鍣ㄥ仴搴风姸鎬?- 鍒濆鍖栦负绂荤嚎
  status->sensor_health.lidar = SENSOR_OFFLINE;
  status->sensor_health.imu = SENSOR_OFFLINE;
  status->sensor_health.encoder_left = SENSOR_OFFLINE;
  status->sensor_health.encoder_right = SENSOR_OFFLINE;
  status->sensor_health.battery = SENSOR_OK;
  
  // 鏁呴殰鐘舵€?
  status->active_fault = FAULT_NONE;
  status->fault_count = 0;
  
  // 鐢垫睜鐘舵€?- 鍋囪12V閿傜數姹狅紝婊＄數绾?2.6V
  status->battery_voltage_mv = 12600;
  status->battery_percent = 100;
  
  // 閲岀▼璁?
  status->odometry.x = 0.0f;
  status->odometry.y = 0.0f;
  status->odometry.theta = 0.0f;
  status->odometry.theta_deg = 0.0f;
  status->odometry.v_linear = 0.0f;
  status->odometry.v_angular = 0.0f;
  status->odometry.distance = 0.0f;
  status->odometry.left_distance_mm = 0.0f;
  status->odometry.right_distance_mm = 0.0f;
  status->odometry.center_distance_mm = 0.0f;
  status->odometry.left_delta_ticks = 0;
  status->odometry.right_delta_ticks = 0;
  status->odometry.update_ms = 0U;
  status->odometry.valid = false;
  
  // PID鍙傛暟锛堥粯璁わ級
  status->left_pid_params.kp = 0.4f;
  status->left_pid_params.ki = 0.0f;
  status->left_pid_params.kd = 0.0f;
  status->left_pid_params.output_min = -120.0f;
  status->left_pid_params.output_max = 120.0f;
  
  memcpy(&status->right_pid_params, &status->left_pid_params, sizeof(PID_Params_t));
  
  status->last_update_ms = 0;
}

const char *RobotMode_ToString(RobotMode_t mode)
{
  switch (mode)
  {
    case ROBOT_MODE_IDLE:       return "IDLE";
    case ROBOT_MODE_MANUAL:     return "MANUAL";
    case ROBOT_MODE_AUTO_AVOID: return "AUTOAV";
    case ROBOT_MODE_EXPLORE:    return "EXPLR";
    case ROBOT_MODE_RETURN_HOME: return "RTRN";
    case ROBOT_MODE_NAVIGATE:   return "NAV";
    case ROBOT_MODE_FAULT:      return "FAULT";
    case ROBOT_MODE_ESTOP:      return "ESTOP";
    case ROBOT_MODE_PWM_TEST:   return "PWM";
    default:                    return "???";
  }
}

const char *NavState_ToString(NavState_t state)
{
  switch (state)
  {
    case NAV_STATE_IDLE:         return "IDLE";
    case NAV_STATE_EXPLORING:    return "EXPLG";
    case NAV_STATE_PLANNING:     return "PLAN";
    case NAV_STATE_NAVIGATING:   return "NAV";
    case NAV_STATE_RETURNING:    return "RTRN";
    case NAV_STATE_REACHED_GOAL: return "DONE";
    case NAV_STATE_FAILED:       return "FAIL";
    default:                     return "???";
  }
}

const char *SensorStatus_ToString(SensorStatus_t status)
{
  switch (status)
  {
    case SENSOR_OK:       return "OK";
    case SENSOR_TIMEOUT:  return "TIMEOUT";
    case SENSOR_ERROR:    return "ERROR";
    case SENSOR_OFFLINE:  return "OFFLINE";
    default:              return "UNKNOWN";
  }
}

const char *FaultType_ToString(FaultType_t fault)
{
  switch (fault)
  {
    case FAULT_NONE:          return "NONE";
    case FAULT_LIDAR_TIMEOUT: return "LID_TMO";
    case FAULT_LIDAR_ERROR:   return "LID_ERR";
    case FAULT_IMU_ERROR:     return "IMU_ERR";
    case FAULT_MOTOR_STALL:   return "STALL";
    case FAULT_PLANNING_FAILED: return "PLAN_ERR";
    case FAULT_COLLISION:     return "COLLIDE";
    case FAULT_LOW_VOLTAGE:   return "LOW_VOLT";
    case FAULT_ESTOP:         return "ESTOP";
    case FAULT_ENCODER_ERROR: return "ENC_ERR";
    case FAULT_RTOS_ERROR:    return "RTOS_ERR";
    default:                  return "???";
  }
}

void RobotStatus_UpdateOdometry(RobotStatus_t *status, int32_t left_delta, int32_t right_delta)
{
  // 璁＄畻鑴夊啿杞搴︼紙寮у害锛?
  float pulses_per_rad = (ENCODER_PULSES_PER_REV * GEAR_RATIO) / (2.0f * 3.14159f);
  
  float left_angle = (float)left_delta / pulses_per_rad;
  float right_angle = (float)right_delta / pulses_per_rad;
  
  // 璁＄畻绾块€熷害鍜岃閫熷害
  float wheel_separation = WHEEL_BASE_MM;
  float v_left = (float)left_delta / (ENCODER_PULSES_PER_REV * GEAR_RATIO) * WHEEL_CIRCUMFERENCE_MM;
  float v_right = (float)right_delta / (ENCODER_PULSES_PER_REV * GEAR_RATIO) * WHEEL_CIRCUMFERENCE_MM;
  
  status->odometry.v_linear = (v_left + v_right) / 2.0f;  // mm/s
  status->odometry.v_angular = (v_right - v_left) / wheel_separation;  // rad/s
  
  // 鏇存柊浣嶅Э
  float d_distance = (v_left + v_right) / 2.0f;  // 鏈閲囨牱鐨勫钩鍧囩Щ鍔ㄨ窛绂?
  
  // 绉垎璁＄畻閲岀▼
  status->odometry.x += d_distance * fast_cos(status->odometry.theta);
  status->odometry.y += d_distance * fast_sin(status->odometry.theta);
  status->odometry.theta += (right_angle - left_angle);
  
  // 瑙掑害褰掍竴鍖栧埌 [-PI, PI]
  while (status->odometry.theta > 3.14159f) status->odometry.theta -= 2.0f * 3.14159f;
  while (status->odometry.theta < -3.14159f) status->odometry.theta += 2.0f * 3.14159f;
  
  // 绱姞鎬昏椹惰窛绂?
  if (d_distance > 0)  // 鍙疮鍔犳鍚戠Щ鍔?
  {
    status->odometry.distance += d_distance;
  }
}

void RobotStatus_SetFault(RobotStatus_t *status, FaultType_t fault)
{
  if (status->active_fault == FAULT_NONE)
  {
    status->active_fault = fault;
    status->fault_count++;
  }
}

void RobotStatus_ClearFault(RobotStatus_t *status)
{
  status->active_fault = FAULT_NONE;
}

bool RobotStatus_HasActiveFault(RobotStatus_t *status)
{
  return status->active_fault != FAULT_NONE;
}

