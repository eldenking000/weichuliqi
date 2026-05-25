#include "mpu6500.h"
#include <math.h>
#include <string.h>

#define IMU_FILTER_ALPHA     0.15f   // 低通滤波系数，越小越平滑
#define DEG_TO_RAD           0.01745329f
#define RAD_TO_DEG           57.2957795f

static bool MPU6500_WriteRegister(MPU6500_Handle_t *handle, uint8_t reg, uint8_t value)
{
  uint8_t tx_data[2] = {reg, value};
  return (HAL_I2C_Master_Transmit(handle->i2c,
                                  (uint16_t)(handle->device_addr << 1),
                                  tx_data, 2, MPU6500_I2C_TIMEOUT) == HAL_OK);
}

static uint8_t MPU6500_ReadRegister(MPU6500_Handle_t *handle, uint8_t reg)
{
  uint8_t tx_data[1] = {reg};
  uint8_t rx_data[1] = {0};

  if (HAL_I2C_Master_Transmit(handle->i2c,
                              (uint16_t)(handle->device_addr << 1),
                              tx_data, 1, MPU6500_I2C_TIMEOUT) != HAL_OK) return 0xFF;
  if (HAL_I2C_Master_Receive(handle->i2c,
                             (uint16_t)(handle->device_addr << 1),
                             rx_data, 1, MPU6500_I2C_TIMEOUT) != HAL_OK) return 0xFF;
  return rx_data[0];
}

static bool MPU6500_ReadRegisters(MPU6500_Handle_t *handle, uint8_t reg, uint8_t *data, uint8_t len)
{
  uint8_t tx_data[1] = {reg};
  if (HAL_I2C_Master_Transmit(handle->i2c,
                              (uint16_t)(handle->device_addr << 1),
                              tx_data, 1, MPU6500_I2C_TIMEOUT) != HAL_OK) return false;
  if (HAL_I2C_Master_Receive(handle->i2c,
                             (uint16_t)(handle->device_addr << 1),
                             data, len, MPU6500_I2C_TIMEOUT) != HAL_OK) return false;
  return true;
}

static inline float NormalizeAngle(float a)
{
  while (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
  while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
  return a;
}

static inline float LowPassFilter(float new_val, float old_val, float alpha)
{
  return old_val + alpha * (new_val - old_val);
}

bool MPU6500_Init(MPU6500_Handle_t *handle,
                  I2C_HandleTypeDef *i2c,
                  uint8_t device_addr,
                  MPU6500_AccelRange_t accel_range,
                  MPU6500_GyroRange_t gyro_range)
{
  if (handle == NULL || i2c == NULL) return false;

  memset(handle, 0, sizeof(MPU6500_Handle_t));
  handle->i2c = i2c;
  handle->device_addr = device_addr;
  handle->accel_range = accel_range;
  handle->gyro_range = gyro_range;
  handle->accel_scale = MPU6500_GetAccelScale(accel_range);
  handle->gyro_scale = MPU6500_GetGyroScale(gyro_range);
  handle->alpha_accel = IMU_FILTER_ALPHA;
  handle->alpha_gyro  = IMU_FILTER_ALPHA;
  handle->calibrated = false;
  handle->yaw_angle = 0.0f;
  handle->last_update_us = 0U;

  HAL_Delay(100);

  uint8_t who_am_i = MPU6500_ReadRegister(handle, MPU6500_WHO_AM_I);
  if (who_am_i != MPU6500_WHO_AM_I_VALUE) return false;

  MPU6500_WriteRegister(handle, MPU6500_PWR_MGMT_1, MPU6500_PWR_MGMT_1_RESET);
  HAL_Delay(100);
  MPU6500_WriteRegister(handle, MPU6500_PWR_MGMT_1, MPU6500_PWR_MGMT_1_CLKSEL_XGYRO);
  HAL_Delay(10);

  uint8_t accel_config_val = 0;
  switch (accel_range) {
    case MPU6500_ACCEL_RANGE_2G:  accel_config_val = 0; break;
    case MPU6500_ACCEL_RANGE_4G:  accel_config_val = 1 << 3; break;
    case MPU6500_ACCEL_RANGE_8G:  accel_config_val = 2 << 3; break;
    case MPU6500_ACCEL_RANGE_16G: accel_config_val = 3 << 3; break;
  }
  MPU6500_WriteRegister(handle, MPU6500_ACCEL_CONFIG, accel_config_val);

  uint8_t gyro_config_val = 0;
  switch (gyro_range) {
    case MPU6500_GYRO_RANGE_250DPS:  gyro_config_val = 0; break;
    case MPU6500_GYRO_RANGE_500DPS:  gyro_config_val = 1 << 3; break;
    case MPU6500_GYRO_RANGE_1000DPS: gyro_config_val = 2 << 3; break;
    case MPU6500_GYRO_RANGE_2000DPS: gyro_config_val = 3 << 3; break;
  }
  MPU6500_WriteRegister(handle, MPU6500_GYRO_CONFIG, gyro_config_val);
  MPU6500_WriteRegister(handle, MPU6500_SMPLRT_DIV, 0);

  return true;
}

bool MPU6500_ReadRawData(MPU6500_Handle_t *handle, MPU6500_RawData_t *data)
{
  if (handle == NULL || data == NULL) return false;

  uint8_t raw_data[14];
  if (!MPU6500_ReadRegisters(handle, MPU6500_ACCEL_XOUT_H, raw_data, 14)) return false;

  data->accel_x = (int16_t)((raw_data[0] << 8) | raw_data[1]);
  data->accel_y = (int16_t)((raw_data[2] << 8) | raw_data[3]);
  data->accel_z = (int16_t)((raw_data[4] << 8) | raw_data[5]);
  data->temperature = (int16_t)((raw_data[6] << 8) | raw_data[7]);
  data->gyro_x = (int16_t)((raw_data[8] << 8) | raw_data[9]);
  data->gyro_y = (int16_t)((raw_data[10] << 8) | raw_data[11]);
  data->gyro_z = (int16_t)((raw_data[12] << 8) | raw_data[13]);

  return true;
}

bool MPU6500_ReadData(MPU6500_Handle_t *handle, MPU6500_Data_t *data)
{
  if (handle == NULL || data == NULL) return false;

  MPU6500_RawData_t raw;
  if (!MPU6500_ReadRawData(handle, &raw)) return false;

  data->accel_x_g = (float)(raw.accel_x - handle->accel_bias[0]) * handle->accel_scale;
  data->accel_y_g = (float)(raw.accel_y - handle->accel_bias[1]) * handle->accel_scale;
  data->accel_z_g = (float)(raw.accel_z - handle->accel_bias[2]) * handle->accel_scale;
  data->gyro_x_dps = (float)(raw.gyro_x - handle->gyro_bias[0]) * handle->gyro_scale;
  data->gyro_y_dps = (float)(raw.gyro_y - handle->gyro_bias[1]) * handle->gyro_scale;
  data->gyro_z_dps = (float)(raw.gyro_z - handle->gyro_bias[2]) * handle->gyro_scale;
  data->temperature_c = ((float)raw.temperature / 333.87f) + 21.0f;

  return true;
}

bool MPU6500_SelfTest(MPU6500_Handle_t *handle)
{
  if (handle == NULL) return false;
  uint8_t who_am_i = MPU6500_ReadRegister(handle, MPU6500_WHO_AM_I);
  return (who_am_i == MPU6500_WHO_AM_I_VALUE);
}

bool MPU6500_ReadFiltered(MPU6500_Handle_t *handle, MPU6500_Data_t *data)
{
  if (handle == NULL || data == NULL) return false;

  MPU6500_Data_t raw_data;
  if (!MPU6500_ReadData(handle, &raw_data)) return false;

  static float f_ax = 0, f_ay = 0, f_az = 0;
  static float f_gx = 0, f_gy = 0, f_gz = 0;

  f_ax = LowPassFilter(raw_data.accel_x_g, f_ax, handle->alpha_accel);
  f_ay = LowPassFilter(raw_data.accel_y_g, f_ay, handle->alpha_accel);
  f_az = LowPassFilter(raw_data.accel_z_g, f_az, handle->alpha_accel);
  f_gx = LowPassFilter(raw_data.gyro_x_dps, f_gx, handle->alpha_gyro);
  f_gy = LowPassFilter(raw_data.gyro_y_dps, f_gy, handle->alpha_gyro);
  f_gz = LowPassFilter(raw_data.gyro_z_dps, f_gz, handle->alpha_gyro);

  data->accel_x_g = f_ax;
  data->accel_y_g = f_ay;
  data->accel_z_g = f_az;
  data->gyro_x_dps = f_gx;
  data->gyro_y_dps = f_gy;
  data->gyro_z_dps = f_gz;
  data->temperature_c = raw_data.temperature_c;

  return true;
}

void MPU6500_UpdateYaw(MPU6500_Handle_t *handle)
{
  if (handle == NULL) return;

  uint32_t now_us = HAL_GetTick() * 1000U;
  if (handle->last_update_us == 0U)
  {
    handle->last_update_us = now_us;
    return;
  }

  uint32_t dt_us = now_us - handle->last_update_us;
  if (dt_us == 0 || dt_us > 100000U) // 超过100ms 不积分
  {
    handle->last_update_us = now_us;
    return;
  }

  float dt_s = (float)dt_us / 1000000.0f;

  MPU6500_Data_t data;
  if (MPU6500_ReadFiltered(handle, &data))
  {
    // Z轴角速度积分更新 yaw
    // 添加阈值过滤：只对明显的旋转进行积分
    float gyro_z = data.gyro_z_dps;
    if (gyro_z > 2.0f || gyro_z < -2.0f)  // 忽略小于2°/s的噪声
    {
      handle->yaw_angle += gyro_z * DEG_TO_RAD * dt_s;
      handle->yaw_angle = NormalizeAngle(handle->yaw_angle);
    }
  }

  handle->last_update_us = now_us;
}

float MPU6500_GetYawAngle(MPU6500_Handle_t *handle)
{
  if (handle == NULL) return 0.0f;
  return handle->yaw_angle;
}

float MPU6500_GetYawAngleDeg(MPU6500_Handle_t *handle)
{
  if (handle == NULL) return 0.0f;
  return handle->yaw_angle * RAD_TO_DEG;
}

void MPU6500_Calibrate(MPU6500_Handle_t *handle, uint16_t samples)
{
  if (handle == NULL || samples == 0) return;

  int32_t sum_ax = 0, sum_ay = 0, sum_az = 0;
  int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;

  for (uint16_t i = 0; i < samples; i++)
  {
    MPU6500_RawData_t raw;
    if (MPU6500_ReadRawData(handle, &raw))
    {
      sum_ax += raw.accel_x;
      sum_ay += raw.accel_y;
      sum_az += raw.accel_z;
      sum_gx += raw.gyro_x;
      sum_gy += raw.gyro_y;
      sum_gz += raw.gyro_z;
      HAL_Delay(5);
    }
  }

  handle->accel_bias[0] = (int16_t)(sum_ax / samples);
  handle->accel_bias[1] = (int16_t)(sum_ay / samples);
  handle->accel_bias[2] = (int16_t)(sum_az / samples) - 16384; // 假设 Z 轴朝上
  handle->gyro_bias[0]  = (int16_t)(sum_gx / samples);
  handle->gyro_bias[1]  = (int16_t)(sum_gy / samples);
  handle->gyro_bias[2]  = (int16_t)(sum_gz / samples);

  handle->calibrated = true;
}

void MPU6500_ResetYaw(MPU6500_Handle_t *handle)
{
  if (handle == NULL) return;
  handle->yaw_angle = 0.0f;
}

void MPU6500_SetFilterAlpha(MPU6500_Handle_t *handle, float alpha)
{
  if (handle == NULL || alpha < 0.0f || alpha > 1.0f) return;
  handle->alpha_gyro = alpha;
}
