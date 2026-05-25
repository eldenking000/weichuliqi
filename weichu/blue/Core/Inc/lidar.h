#ifndef LIDAR_H
#define LIDAR_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  float angle_deg;
  float distance_mm;
  uint8_t quality;
  bool is_new_circle;
} LidarMeasurement_t;

// ============================================================
// 状态监控
// ============================================================
typedef struct {
  uint32_t frame_count;     // 成功解析帧数
  uint32_t error_count;     // 解析错误数
  uint32_t timeout_count;   // 超时次数（无新数据）
  bool     connected;        // 连接状态
  uint32_t last_update_ms;  // 上次更新时间
  bool     dma_enabled;      // USART RX DMA 是否启用
  uint32_t dma_bytes;        // DMA 搬运到解析缓冲的字节数
} LidarStatus_t;

void Lidar_Init(UART_HandleTypeDef *uart);
void Lidar_StartScan(void);
void Lidar_OnRxCplt(UART_HandleTypeDef *uart);
void Lidar_OnError(UART_HandleTypeDef *uart);
void Lidar_Process(void);

// 获取单帧数据（非阻塞）
bool Lidar_GetLatestMeasurement(LidarMeasurement_t *measurement);

// 获取一整圈扫描数据（带滤波）
// 返回值：scan->count 表示有效点数，0 表示无完整数据
typedef struct {
  float angles[360];      // 0~359° 对应索引
  float distances[360];   // 单位 mm，0 表示无效
  uint16_t count;         // 有效点数
  bool    complete;       // 是否完成一圈
  uint32_t timestamp_ms;  // 本圈时间戳
} LidarScan_t;
bool Lidar_GetScan(LidarScan_t *scan);

// 状态查询
LidarStatus_t Lidar_GetStatus(void);
uint32_t Lidar_GetFrameCount(void);
uint32_t Lidar_GetErrorCount(void);
bool     Lidar_IsConnected(void);

// 超时设置（ms）
void Lidar_SetTimeout(uint32_t timeout_ms);

#endif /* LIDAR_H */
