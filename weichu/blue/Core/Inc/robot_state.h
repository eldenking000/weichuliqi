#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdint.h>
#include <stdbool.h>

#define ROBOT_DEFAULT_MANUAL_SPEED 300U

// ============================================================
// 任务阶段（用于三阶段任务流程）
// ============================================================
typedef enum {
  TASK_PHASE_NONE = 0,        // 无任务
  TASK_PHASE_EXPLORING,        // 第一阶段：避障探索中
  TASK_PHASE_NAVIGATING,       // 第二阶段：导航到终点
  TASK_PHASE_RETURN_HOME        // 第三阶段：返回起点
} TaskPhase_t;

// 杩愯妯″紡
typedef enum {
  ROBOT_MODE_IDLE = 0,
  ROBOT_MODE_MANUAL,
  ROBOT_MODE_AUTO_AVOID,
  ROBOT_MODE_EXPLORE,
  ROBOT_MODE_RETURN_HOME,
  ROBOT_MODE_NAVIGATE,      // 瀵艰埅鍒板嚭鍙?
  ROBOT_MODE_FAULT,
  ROBOT_MODE_ESTOP,
  ROBOT_MODE_PWM_TEST
} RobotMode_t;

// 瀵艰埅鐘舵€?
typedef enum {
  NAV_STATE_IDLE = 0,
  NAV_STATE_EXPLORING,
  NAV_STATE_PLANNING,
  NAV_STATE_NAVIGATING,
  NAV_STATE_RETURNING,
  NAV_STATE_REACHED_GOAL,
  NAV_STATE_FAILED
} NavState_t;

// 浼犳劅鍣ㄧ姸鎬?
typedef enum {
  SENSOR_OK = 0,
  SENSOR_TIMEOUT = 1,
  SENSOR_ERROR = 2,
  SENSOR_OFFLINE = 3
} SensorStatus_t;

// 鏁呴殰绫诲瀷
typedef enum {
  FAULT_NONE = 0,
  FAULT_LIDAR_TIMEOUT,      // LiDAR瓒呮椂
  FAULT_LIDAR_ERROR,        // LiDAR閿欒
  FAULT_IMU_ERROR,          // IMU閿欒
  FAULT_MOTOR_STALL,        // 鐢垫満鍫佃浆
  FAULT_PLANNING_FAILED,    // 璺緞瑙勫垝澶辫触
  FAULT_COLLISION,          // 纰版挒妫€娴?
  FAULT_LOW_VOLTAGE,        // 浣庣數鍘嬪憡璀?
  FAULT_ESTOP,              // 鎬ュ仠瑙﹀彂
  FAULT_ENCODER_ERROR,      // 缂栫爜鍣ㄩ敊璇?
  FAULT_RTOS_ERROR          // FreeRTOS runtime error
} FaultType_t;

// 浼犳劅鍣ㄧ姸鎬佺粨鏋勪綋
typedef struct {
  SensorStatus_t lidar;
  SensorStatus_t imu;
  SensorStatus_t encoder_left;
  SensorStatus_t encoder_right;
  SensorStatus_t battery;
} SensorHealth_t;

// 閲岀▼璁℃暟鎹粨鏋?
typedef struct {
  float x;          // 浣嶇疆X (mm)
  float y;          // 浣嶇疆Y (mm)
  float theta;      // 瑙掑害 (rad)
  float theta_deg;  // angle (deg)
  float v_linear;   // 绾块€熷害 (mm/s)
  float v_angular;  // 瑙掗€熷害 (rad/s)
  float distance;   // 鎬昏椹惰窛绂?(mm)
  float left_distance_mm;
  float right_distance_mm;
  float center_distance_mm;
  int32_t left_delta_ticks;
  int32_t right_delta_ticks;
  uint32_t update_ms;
  bool valid;
} Odometry_t;

// PID鍙傛暟缁撴瀯
typedef struct {
  float kp;
  float ki;
  float kd;
  float output_min;
  float output_max;
} PID_Params_t;

// 绯荤粺鐘舵€佺粨鏋?
typedef struct {
  RobotMode_t mode;
  NavState_t nav_state;
  uint16_t manual_speed;
  
  // 浼犳劅鍣ㄦ暟鎹?
  uint32_t lidar_frames;
  uint32_t lidar_last_update_ms;
  uint32_t uart_errors;
  float lidar_angle_deg;
  float lidar_distance_mm;
  uint16_t obstacle_front_mm;
  uint16_t obstacle_front_left_mm;
  uint16_t obstacle_front_right_mm;
  uint16_t obstacle_left_mm;
  uint16_t obstacle_right_mm;
  int16_t imu_accel_x;
  int16_t imu_accel_y;
  int16_t imu_accel_z;
  int16_t imu_gyro_x;
  int16_t imu_gyro_y;
  int16_t imu_gyro_z;
  int16_t imu_temperature;
  uint32_t imu_update_count;
  
  // 缂栫爜鍣ㄦ暟鎹?
  int32_t left_encoder_count;
  int32_t right_encoder_count;
  int32_t left_encoder_delta;
  int32_t right_encoder_delta;
  int32_t left_target_delta;
  int32_t right_target_delta;
  int16_t left_pwm;
  int16_t right_pwm;
  
  // 浼犳劅鍣ㄥ仴搴风姸鎬?
  SensorHealth_t sensor_health;
  
  // 鏁呴殰鐘舵€?
  FaultType_t active_fault;
  uint32_t fault_count;
  
  // 閲岀▼璁?
  Odometry_t odometry;
  
  // 鐢垫睜/鐢垫簮
  uint16_t battery_voltage_mv;   // 鐢垫睜鐢靛帇 (mV)
  uint8_t battery_percent;       // 鐢垫睜鐧惧垎姣?
  
  // PID鍙傛暟寮曠敤
  PID_Params_t left_pid_params;
  PID_Params_t right_pid_params;
  
  // 鏃堕棿鎴?
  uint32_t last_update_ms;
} RobotStatus_t;

void RobotStatus_Init(RobotStatus_t *status);
const char *RobotMode_ToString(RobotMode_t mode);
const char *NavState_ToString(NavState_t state);
const char *SensorStatus_ToString(SensorStatus_t status);
const char *FaultType_ToString(FaultType_t fault);
void RobotStatus_UpdateOdometry(RobotStatus_t *status, int32_t left_delta, int32_t right_delta);
void RobotStatus_SetFault(RobotStatus_t *status, FaultType_t fault);
void RobotStatus_ClearFault(RobotStatus_t *status);
bool RobotStatus_HasActiveFault(RobotStatus_t *status);

#endif /* ROBOT_STATE_H */


