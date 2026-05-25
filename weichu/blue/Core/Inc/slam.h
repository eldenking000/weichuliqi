#ifndef SLAM_H
#define SLAM_H

#include <stdbool.h>
#include <stdint.h>

// ============================================================
// 地图配置（SLAM用，精度高）
// ============================================================
// 5cm格子: 100×100网格 = 5m×5m覆盖范围
// 适合5×5迷宫(3.5m×3.5m) + A*导航
#define OGM_WIDTH      100U   // 网格列数 (x)
#define OGM_HEIGHT     100U   // 网格行数 (y)
#define OGM_CELL_SIZE  0.05f  // 每格边长 5cm (m) - 高精度
#define OGM_MAX_VAL    100U   // 最大占据值
#define OGM_MIN_VAL    0U     // 最小占据值
#define OGM_UNKOWN     50U    // 未知区域：中性概率，避免被误判为墙

// ============================================================
// 2D 位姿
// ============================================================
typedef struct {
  float x;       // 世界坐标 X (m)
  float y;       // 世界坐标 Y (m)
  float theta;   // 朝向角 (rad), X正方向=0, CCW+
} Pose2D_t;

// ============================================================
// 栅格地图
// ============================================================
typedef struct {
  uint8_t cells[OGM_HEIGHT][OGM_WIDTH]; // 占据概率 0~100
  bool    initialized;
} OGM_Map_t;

// ============================================================
// SLAM 状态
// ============================================================
typedef struct {
  Pose2D_t    pose;           // 机器人当前位姿
  OGM_Map_t   map;            // 占用栅格地图
  uint32_t    update_count;   // 地图更新次数
  bool        lidar_connected; // LiDAR 连接状态
} SLAM_State_t;

// ============================================================
// API
// ============================================================
void SLAM_Init(void);
void SLAM_Reset(void);

// 里程计更新（每周期调用）
void SLAM_UpdateOdometry(float left_delta, float right_delta,
                         float wheelbase_m);

// 获取当前位姿
Pose2D_t SLAM_GetPose(void);
void     SLAM_GetPosePtr(Pose2D_t *pose);

// 手动设置位姿（重置起点）
void SLAM_SetPose(float x, float y, float theta);

// LiDAR 单点更新地图（angle_deg, distance_mm）
void SLAM_UpdateCell(float angle_deg, float distance_mm);

// 整帧扫描更新地图（0°~360°）
void SLAM_UpdateScan(const float *angles, const float *distances, uint16_t count);

// 坐标转换
bool SLAM_WorldToGrid(float wx, float wy, int16_t *gx, int16_t *gy);
bool SLAM_GridToWorld(int16_t gx, int16_t gy, float *wx, float *wy);

// 地图访问
uint8_t SLAM_GetCell(int16_t gx, int16_t gy);
void    SLAM_SetCell(int16_t gx, int16_t gy, uint8_t val);
void    SLAM_AddLogOdds(int16_t gx, int16_t gy, int8_t delta);

// 获取地图指针（用于 OLED 绘制）
const OGM_Map_t* SLAM_GetMap(void);

// 获取机器人网格位置
void SLAM_GetPoseGrid(int16_t *gx, int16_t *gy);

bool SLAM_ScanMatch(const float* angles, const float* distances, uint16_t count);

#endif /* SLAM_H */
