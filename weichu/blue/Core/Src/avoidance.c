#include "avoidance.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* ================================================================
   配置
   ================================================================ */
static AvoidanceConfig_t s_cfg;

/* ================================================================
   主状态机
   ================================================================ */
static AvoidanceState_t  s_state;
static uint32_t          s_state_since_ms;
static bool              s_started;

/* ── 决策历史：检测死循环 ──
   如果同一个位置连续 N 次触发同一方向的避障，说明在绕圈子，
   此时强制掉头而非继续重复。 */
static AvoidanceHistory_t s_history;

#define HIST_TURN_LEN  4   /* 历史窗口大小 */

/* ================================================================
   内部工具函数
   ================================================================ */
static bool IsFrontBlocked(const LidarScanSectors_t *s)
{
  return s->front_mm != 0U && s->front_mm <= s_cfg.front_stop_mm;
}

static bool IsLeftBlocked(const LidarScanSectors_t *s)
{
  return s->left_mm != 0U && s->left_mm <= s_cfg.side_stop_mm;
}

static bool IsRightBlocked(const LidarScanSectors_t *s)
{
  return s->right_mm != 0U && s->right_mm <= s_cfg.side_stop_mm;
}

/* 环形缓冲区写入 */
static void HistoryPush(uint8_t turn_dir, uint16_t front_mm)
{
  s_history.turn_dir[s_history.index]  = turn_dir;
  s_history.front_mm[s_history.index]   = front_mm;
  s_history.index = (s_history.index + 1) % HIST_TURN_LEN;
}

/* 检查最近 N 次避障是否全部是同一方向且触发距离相近。
   返回 true 表示疑似陷入死循环，应直接掉头。 */
static bool HistoryIsRepeatingSameDir(void)
{
  if (s_history.index == 0) return false;   /* 历史不足 */

  uint8_t first_dir  = s_history.turn_dir[0];
  uint16_t first_dist = s_history.front_mm[0];

  for (int i = 1; i < HIST_TURN_LEN; i++)
  {
    int idx = (s_history.index - HIST_TURN_LEN + i + HIST_TURN_LEN) % HIST_TURN_LEN;
    if (s_history.turn_dir[idx] != first_dir)  return false;
    /* 触发距离相差超过 300mm 认为不是同一障碍 */
    if (abs((int)s_history.front_mm[idx] - (int)first_dist) > 300) return false;
  }
  return true;   /* 连续 N 次同一方向 → 死循环 */
}

/* ================================================================
   初始化 / 重置
   ================================================================ */
void Avoidance_GetDefaultConfig(AvoidanceConfig_t *cfg)
{
  if (cfg == NULL) return;
  cfg->front_stop_mm  = 600U;
  cfg->side_stop_mm   = 300U;   /* 侧向危险距离，窄通道提前感知 */
  cfg->stop_wait_ms   = 0U;
  cfg->forward_delta  = 55;
}

void Avoidance_Init(void)
{
  Avoidance_GetDefaultConfig(&s_cfg);
  Avoidance_Reset();
}

void Avoidance_Reset(void)
{
  s_state       = AVOIDANCE_STATE_FORWARD;
  s_state_since_ms = 0U;
  s_started     = false;
  memset(&s_history, 0, sizeof(s_history));
}

/* ================================================================
   内部动作
   ================================================================ */
static void ApplyForward(AvoidanceCommand_t *cmd)
{
  cmd->state             = AVOIDANCE_STATE_FORWARD;
  // 右轮补偿：右偏时增大右轮速度
  cmd->left_target_delta  = s_cfg.forward_delta - 3;
  cmd->right_target_delta = s_cfg.forward_delta + 6;
  cmd->should_stop        = false;
}

static void ApplyStop(AvoidanceCommand_t *cmd)
{
  cmd->state             = AVOIDANCE_STATE_STOP;
  cmd->left_target_delta  = 0;
  cmd->right_target_delta = 0;
  cmd->should_stop        = false;
}

/* ── 主更新函数 ──
   避障状态机只管 FORWARD / STOP。
   TURN_LEFT / TURN_RIGHT / TURN_AROUND 由外部（main.c）处理。 */
AvoidanceCommand_t Avoidance_Update(const LidarScanSectors_t *sectors, uint32_t now_ms)
{
  AvoidanceCommand_t cmd;
  memset(&cmd, 0, sizeof(cmd));

  if (sectors == NULL || !sectors->valid)
  {
    ApplyStop(&cmd);
    return cmd;
  }

  if (!s_started)
  {
    s_started      = true;
    s_state        = AVOIDANCE_STATE_FORWARD;
    s_state_since_ms = now_ms;
    ApplyForward(&cmd);
    return cmd;
  }

  switch (s_state)
  {
    /* ── FORWARD ── */
    case AVOIDANCE_STATE_FORWARD:
    {
      if (IsFrontBlocked(sectors))
      {
        ApplyStop(&cmd);
        s_state_since_ms = now_ms;
        s_state          = AVOIDANCE_STATE_STOP;

        /* ── 决策：左转 or 右转 or 掉头 ──
           优先级：左转 → 右转 → 掉头（左右都堵）
           死循环检测：连续 HIST_TURN_LEN 次同一方向则强制掉头 */
        if (HistoryIsRepeatingSameDir())
        {
          cmd.state    = AVOIDANCE_STATE_TURN_AROUND;
          cmd.turn_dir  = TURN_DIR_LEFT;   /* 掉头时方向无所谓 */
        }
        else if (!IsLeftBlocked(sectors))
        {
          cmd.state   = AVOIDANCE_STATE_TURN_LEFT;
          cmd.turn_dir = TURN_DIR_LEFT;
        }
        else if (!IsRightBlocked(sectors))
        {
          cmd.state   = AVOIDANCE_STATE_TURN_RIGHT;
          cmd.turn_dir = TURN_DIR_RIGHT;
        }
        else
        {
          cmd.state    = AVOIDANCE_STATE_TURN_AROUND;
          cmd.turn_dir  = TURN_DIR_LEFT;
        }

        /* 记录本次真实决策方向，用于死循环检测 */
        HistoryPush((uint8_t)cmd.turn_dir, sectors->front_mm);
      }
      else
      {
        ApplyForward(&cmd);
      }
      break;
    }

    /* ── STOP ── */
    case AVOIDANCE_STATE_STOP:
      ApplyStop(&cmd);
      break;

    /* TURN_LEFT / TURN_RIGHT / TURN_AROUND 不在此处理 */
    case AVOIDANCE_STATE_TURN_LEFT:
    case AVOIDANCE_STATE_TURN_RIGHT:
    case AVOIDANCE_STATE_TURN_AROUND:
      break;

    default:
      ApplyForward(&cmd);
      s_state = AVOIDANCE_STATE_FORWARD;
      break;
  }

  return cmd;
}

AvoidanceState_t Avoidance_GetState(void)
{
  return s_state;
}

const char *Avoidance_GetStateString(void)
{
  switch (s_state)
  {
    case AVOIDANCE_STATE_FORWARD:    return "FWD";
    case AVOIDANCE_STATE_STOP:       return "STOP";
    case AVOIDANCE_STATE_TURN_LEFT:   return "TL";
    case AVOIDANCE_STATE_TURN_RIGHT:  return "TR";
    case AVOIDANCE_STATE_TURN_AROUND: return "AROUND";
    default: return "?";
  }
}

/* ================================================================
   MPU 90° 转弯（原地旋转）
   ================================================================ */
#define TURN_DELTA   45
#define TURN_MAX_MS  2000U   /* 超时 2s 强制停止，防止卡死 */

static bool    s_turn_active;
static float   s_turn_start_yaw;
static uint32_t s_turn_since_ms;

void TurnByMPU_Init(float yaw_deg)
{
  s_turn_active   = true;
  s_turn_start_yaw = yaw_deg;
  s_turn_since_ms  = 0U;
}

bool TurnByMPU_IsTurning(void)
{
  return s_turn_active;
}

void TurnByMPU_Update(float yaw_deg, uint32_t now_ms,
                       int32_t *left_target, int32_t *right_target,
                       bool *done, bool is_left)
{
  if (!s_turn_active)
  {
    *left_target  = 0;
    *right_target = 0;
    *done = true;
    return;
  }

  if (s_turn_since_ms == 0U) s_turn_since_ms = now_ms;

  float diff = yaw_deg - s_turn_start_yaw;
  while (diff >  180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;

  bool angle_ok = is_left ? (diff <= -90.0f) : (diff >= 90.0f);
  bool timeout  = ((now_ms - s_turn_since_ms) >= TURN_MAX_MS);

  if (angle_ok || timeout)
  {
    s_turn_active    = false;
    *left_target     = 0;
    *right_target    = 0;
    *done = true;
  }
  else
  {
    if (is_left)
    {
      *left_target  = -TURN_DELTA;
      *right_target =  TURN_DELTA;
    }
    else
    {
      *left_target  =  TURN_DELTA;
      *right_target = -TURN_DELTA;
    }
    *done = false;
  }
}

/* ================================================================
   MPU 180° 掉头（原地旋转 180°）
   ================================================================ */
#define AROUND_DELTA  45
#define AROUND_MAX_MS 3500U   /* 掉头更慢，给更长超时 */

static bool    s_around_active;
static float   s_around_start_yaw;
static uint32_t s_around_since_ms;

void TurnAround_Init(float yaw_deg)
{
  s_around_active   = true;
  s_around_start_yaw = yaw_deg;
  s_around_since_ms  = 0U;
}

bool TurnAround_IsTurning(void)
{
  return s_around_active;
}

void TurnAround_Update(float yaw_deg, uint32_t now_ms,
                        int32_t *left_target, int32_t *right_target,
                        bool *done)
{
  if (!s_around_active)
  {
    *left_target  = 0;
    *right_target = 0;
    *done = true;
    return;
  }

  if (s_around_since_ms == 0U) s_around_since_ms = now_ms;

  float diff = yaw_deg - s_around_start_yaw;
  while (diff >  180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;

  /* 需要转够 180°（无论左转还是右转取最短路径，这里统一用右转方向） */
  bool angle_ok = (diff >=  180.0f) || (diff <= -180.0f);
  bool timeout  = ((now_ms - s_around_since_ms) >= AROUND_MAX_MS);

  if (angle_ok || timeout)
  {
    s_around_active = false;
    *left_target    = 0;
    *right_target   = 0;
    *done = true;
  }
  else
  {
    /* 统一右转方向掉头（180° = 原地右转 180°） */
    *left_target  =  AROUND_DELTA;
    *right_target = -AROUND_DELTA;
    *done = false;
  }
}
