#ifndef MPU6500_H
#define MPU6500_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define MPU6500_I2C_TIMEOUT 100U
#define MPU6500_I2C_ADDR   0x68

typedef struct {
  int16_t accel_x;
  int16_t accel_y;
  int16_t accel_z;
  int16_t gyro_x;
  int16_t gyro_y;
  int16_t gyro_z;
  int16_t temperature;
} MPU6500_RawData_t;

typedef struct {
  float accel_x_g;
  float accel_y_g;
  float accel_z_g;
  float gyro_x_dps;
  float gyro_y_dps;
  float gyro_z_dps;
  float temperature_c;
} MPU6500_Data_t;

typedef enum {
  MPU6500_ACCEL_RANGE_2G = 0,
  MPU6500_ACCEL_RANGE_4G,
  MPU6500_ACCEL_RANGE_8G,
  MPU6500_ACCEL_RANGE_16G
} MPU6500_AccelRange_t;

typedef enum {
  MPU6500_GYRO_RANGE_250DPS = 0,
  MPU6500_GYRO_RANGE_500DPS,
  MPU6500_GYRO_RANGE_1000DPS,
  MPU6500_GYRO_RANGE_2000DPS
} MPU6500_GyroRange_t;

typedef struct {
  I2C_HandleTypeDef *i2c;
  uint8_t device_addr;
  MPU6500_AccelRange_t accel_range;
  MPU6500_GyroRange_t gyro_range;
  float accel_scale;
  float gyro_scale;

  // 滤波参数
  float alpha_accel;
  float alpha_gyro;

  // 校准偏移
  int16_t accel_bias[3];
  int16_t gyro_bias[3];

  // 融合角度
  float yaw_angle;          // 累积 yaw 角 (rad)
  uint32_t last_update_us;  // 上次更新时间 (us)
  bool    calibrated;       // 是否已校准
} MPU6500_Handle_t;

#define MPU6500_WHO_AM_I          0x75
#define MPU6500_WHO_AM_I_VALUE    0x70
#define MPU6500_PWR_MGMT_1        0x6B
#define MPU6500_PWR_MGMT_1_RESET  0x80
#define MPU6500_PWR_MGMT_1_SLEEP  0x40
#define MPU6500_PWR_MGMT_1_CLKSEL_XGYRO 0x01
#define MPU6500_ACCEL_CONFIG      0x1C
#define MPU6500_ACCEL_CONFIG2     0x1D
#define MPU6500_GYRO_CONFIG       0x1B
#define MPU6500_SMPLRT_DIV        0x19
#define MPU6500_ACCEL_XOUT_H      0x3B
#define MPU6500_ACCEL_XOUT_L      0x3C
#define MPU6500_ACCEL_YOUT_H      0x3D
#define MPU6500_ACCEL_YOUT_L      0x3E
#define MPU6500_ACCEL_ZOUT_H      0x3F
#define MPU6500_ACCEL_ZOUT_L      0x40
#define MPU6500_TEMP_OUT_H        0x41
#define MPU6500_TEMP_OUT_L        0x42
#define MPU6500_GYRO_XOUT_H       0x43
#define MPU6500_GYRO_XOUT_L       0x44
#define MPU6500_GYRO_YOUT_H       0x45
#define MPU6500_GYRO_YOUT_L       0x46
#define MPU6500_GYRO_ZOUT_H       0x47
#define MPU6500_GYRO_ZOUT_L       0x48

bool MPU6500_Init(MPU6500_Handle_t *handle,
                  I2C_HandleTypeDef *i2c,
                  uint8_t device_addr,
                  MPU6500_AccelRange_t accel_range,
                  MPU6500_GyroRange_t gyro_range);

bool MPU6500_ReadRawData(MPU6500_Handle_t *handle, MPU6500_RawData_t *data);
bool MPU6500_ReadData(MPU6500_Handle_t *handle, MPU6500_Data_t *data);
bool MPU6500_SelfTest(MPU6500_Handle_t *handle);

// 新增：带滤波和融合的数据读取
bool MPU6500_ReadFiltered(MPU6500_Handle_t *handle, MPU6500_Data_t *data);

// 新增：航向角融合更新（调用此函数更新 yaw_angle）
void MPU6500_UpdateYaw(MPU6500_Handle_t *handle);

// 新增：获取融合 yaw 角（rad）
float MPU6500_GetYawAngle(MPU6500_Handle_t *handle);

// 新增：获取 yaw 角（角度）
float MPU6500_GetYawAngleDeg(MPU6500_Handle_t *handle);

// 新增：在线校准（静止时调用 200 次）
void MPU6500_Calibrate(MPU6500_Handle_t *handle, uint16_t samples);

// 新增：重置 yaw 角
void MPU6500_ResetYaw(MPU6500_Handle_t *handle);

// 新增：设置滤波系数（0.0~1.0，越小越平滑）
void MPU6500_SetFilterAlpha(MPU6500_Handle_t *handle, float alpha);

static inline float MPU6500_GetAccelScale(MPU6500_AccelRange_t range)
{
  switch (range) {
    case MPU6500_ACCEL_RANGE_2G:  return 2.0f / 32768.0f;
    case MPU6500_ACCEL_RANGE_4G:  return 4.0f / 32768.0f;
    case MPU6500_ACCEL_RANGE_8G:  return 8.0f / 32768.0f;
    case MPU6500_ACCEL_RANGE_16G: return 16.0f / 32768.0f;
    default: return 2.0f / 32768.0f;
  }
}

static inline float MPU6500_GetGyroScale(MPU6500_GyroRange_t range)
{
  switch (range) {
    case MPU6500_GYRO_RANGE_250DPS:  return 250.0f / 32768.0f;
    case MPU6500_GYRO_RANGE_500DPS:  return 500.0f / 32768.0f;
    case MPU6500_GYRO_RANGE_1000DPS: return 1000.0f / 32768.0f;
    case MPU6500_GYRO_RANGE_2000DPS: return 2000.0f / 32768.0f;
    default: return 250.0f / 32768.0f;
  }
}

#endif /* MPU6500_H */
