#ifndef ASTAR_H
#define ASTAR_H

#include <stdbool.h>
#include <stdint.h>
#include "slam.h"

// ============================================================
// A* 导航配置
// ============================================================

// 最大路径长度（格子数）
#define ASTAR_MAX_PATH_LENGTH  200

// 障碍物膨胀半径（格子数），确保小车安全通过
#define ASTAR_INFLATION_RADIUS 1

// 到达目标阈值（格子数）
#define ASTAR_ARRIVAL_THRESHOLD 2

// ============================================================
// 节点状态
// ============================================================
typedef enum {
  ASTAR_NODE_OPEN = 0,
  ASTAR_NODE_CLOSED,
  ASTAR_NODE_OBSTACLE
} AStarNodeState_t;

// ============================================================
// A* 节点（紧凑版，用于路径规划）
// ============================================================
typedef struct {
  int16_t g;          // 从起点到当前节点的实际代价
  int16_t x;          // 网格 x 坐标
  int16_t y;          // 网格 y 坐标
  int16_t parent_idx; // 父节点索引
  uint8_t state;      // 0=未访问, 1=开放, 2=关闭
} AStarNode_t;

// ============================================================
// 路径点
// ============================================================
typedef struct {
  int16_t x;    // 网格 x 坐标
  int16_t y;    // 网格 y 坐标
} AStarWaypoint_t;

// ============================================================
// 导航状态
// ============================================================
typedef enum {
  ASTAR_STATE_IDLE = 0,       // 空闲，无路径
  ASTAR_STATE_RUNNING,        // 正在跟踪路径
  ASTAR_STATE_ARRIVED,        // 已到达目标
  ASTAR_STATE_NO_PATH,        // 无法到达目标
  ASTAR_STATE_BLOCKED         // 路径被阻塞
} AStarState_t;

// ============================================================
// 导航结果
// ============================================================
typedef struct {
  AStarState_t state;
  uint8_t waypoint_count;
  AStarWaypoint_t waypoints[ASTAR_MAX_PATH_LENGTH];
  uint8_t current_waypoint_index;
  int16_t target_x;
  int16_t target_y;
} AStarPath_t;

// ============================================================
// API
// ============================================================

/**
 * @brief 初始化 A* 模块
 */
void AStar_Init(void);

/**
 * @brief 请求导航到指定网格坐标
 * @param target_gx 目标网格 x 坐标
 * @param target_gy 目标网格 y 坐标
 * @return true 请求成功
 */
bool AStar_RequestPath(int16_t target_gx, int16_t target_gy);

/**
 * @brief 请求导航到世界坐标（自动转换为网格坐标）
 * @param target_x_m 目标世界 x 坐标 (米)
 * @param target_y_m 目标世界 y 坐标 (米)
 * @return true 请求成功
 */
bool AStar_RequestPathWorld(float target_x_m, float target_y_m);

/**
 * @brief 取消当前导航
 */
void AStar_CancelPath(void);

/**
 * @brief 更新导航状态，跟踪路径
 * @param current_gx 当前网格 x 坐标
 * @param current_gy 当前网格 y 坐标
 * @param current_theta 当前朝向角 (弧度)
 * @return 当前导航状态
 */
AStarState_t AStar_Update(int16_t current_gx, int16_t current_gy, float current_theta);

/**
 * @brief 获取当前路径
 * @return 路径指针
 */
const AStarPath_t* AStar_GetPath(void);

/**
 * @brief 获取当前导航状态
 * @return 导航状态
 */
AStarState_t AStar_GetState(void);

/**
 * @brief 检查是否正在导航
 * @return true 正在导航
 */
bool AStar_IsNavigating(void);

/**
 * @brief 获取下一个航点（网格坐标）
 * @param out_x 输出 x 坐标
 * @param out_y 输出 y 坐标
 * @return true 有有效航点
 */
bool AStar_GetNextWaypoint(int16_t *out_x, int16_t *out_y);

/**
 * @brief 获取下一个航点的世界坐标
 * @param out_x_m 输出世界 x 坐标 (米)
 * @param out_y_m 输出世界 y 坐标 (米)
 * @return true 有有效航点
 */
bool AStar_GetNextWaypointWorld(float *out_x_m, float *out_y_m);

/**
 * @brief 判断是否已到达当前航点
 * @param current_gx 当前网格 x 坐标
 * @param current_gy 当前网格 y 坐标
 * @return true 已到达
 */
bool AStar_IsAtWaypoint(int16_t current_gx, int16_t current_gy);

/**
 * @brief 前进到下一个航点
 */
void AStar_NextWaypoint(void);

/**
 * @brief 将障碍物地图膨胀（确保安全通行）
 * @note 内部自动调用，也可手动调用
 */
void AStar_InflateObstacles(void);

/**
 * @brief 获取朝向下一个航点的目标角度
 * @param current_x 当前 x
 * @param current_y 当前 y
 * @return 目标角度 (弧度)
 */
float AStar_GetTargetAngle(int16_t current_x, int16_t current_y);

#endif /* ASTAR_H */
