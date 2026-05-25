#ifndef AVOIDANCE_H
#define AVOIDANCE_H

#include "lidar_scan.h"
#include <stdbool.h>
#include <stdint.h>

/* 避障状态：
 *   FORWARD    - 正常前进
 *   STOP       - 停车，等待决策
 *   TURN_LEFT  - 左转绕障
 *   TURN_RIGHT - 右转绕障（左侧被堵时的替代方案）
 *   TURN_AROUND- 掉头（左右都堵时的最后手段）
 */
typedef enum {
  AVOIDANCE_STATE_FORWARD = 0,
  AVOIDANCE_STATE_STOP,
  AVOIDANCE_STATE_TURN_LEFT,
  AVOIDANCE_STATE_TURN_RIGHT,
  AVOIDANCE_STATE_TURN_AROUND,
} AvoidanceState_t;

typedef enum {
  TURN_DIR_LEFT  = 0,
  TURN_DIR_RIGHT = 1,
} TurnDirection_t;

/* 避障决策历史：用于检测死循环（同一个位置反复触发同一方向） */
#define AVOID_HISTORY_LEN  4
typedef struct {
  uint8_t  index;         /* 环形缓冲区写指针 */
  uint8_t  turn_dir[AVOID_HISTORY_LEN];   /* 历史转向方向 */
  uint16_t front_mm[AVOID_HISTORY_LEN];   /* 触发时前方距离 */
} AvoidanceHistory_t;

typedef struct {
  uint16_t front_stop_mm;
  uint16_t side_stop_mm;   /* 侧向（left/right）障碍阈值，mm */
  uint32_t stop_wait_ms;
  int32_t  forward_delta;
} AvoidanceConfig_t;

typedef struct {
  int32_t  left_target_delta;
  int32_t  right_target_delta;
  AvoidanceState_t state;
  TurnDirection_t turn_dir;   /* 本次避障选定的转向方向 */
  bool     should_stop;
} AvoidanceCommand_t;

void Avoidance_Init(void);
void Avoidance_Reset(void);
void Avoidance_GetDefaultConfig(AvoidanceConfig_t *cfg);
AvoidanceCommand_t Avoidance_Update(const LidarScanSectors_t *sectors, uint32_t now_ms);
AvoidanceState_t   Avoidance_GetState(void);
const char         *Avoidance_GetStateString(void);

/* ── MPU 转弯 ── */
void TurnByMPU_Init(float yaw_deg);
void TurnByMPU_Update(float yaw_deg, uint32_t now_ms,
                       int32_t *left_target, int32_t *right_target,
                       bool *done, bool is_left);
bool TurnByMPU_IsTurning(void);

/* ── 掉头（180°）── */
void TurnAround_Init(float yaw_deg);
void TurnAround_Update(float yaw_deg, uint32_t now_ms,
                        int32_t *left_target, int32_t *right_target,
                        bool *done);
bool TurnAround_IsTurning(void);

#endif /* AVOIDANCE_H */
