#include "astar.h"
#include "slam.h"
#include "bluetooth.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

// ============================================================
// A* 使用较粗网格进行路径规划，节省内存
// SLAM地图保持高精度（5cm），用于感知和定位
// ============================================================
#define ASTAR_GRID_W 50   // 路径规划网格 50格
#define ASTAR_GRID_H 50   // 覆盖 5m×5m 区域 (50×10cm)
#define ASTAR_CELL_SIZE 0.10f  // 每格10cm，适合实物迷宫窄通道
#define ASTAR_OCC_THRESHOLD 65U
#define ASTAR_FREE_THRESHOLD 35U
#define ASTAR_UNKNOWN_PENALTY 8

// ============================================================
// 静态变量
// ============================================================
static AStarPath_t s_path;
static uint8_t s_grid[ASTAR_GRID_H][ASTAR_GRID_W];
static uint8_t s_grid_penalty[ASTAR_GRID_H][ASTAR_GRID_W];
static AStarNode_t s_nodes[ASTAR_GRID_H][ASTAR_GRID_W];

// 开放列表
#define OPEN_LIST_MAX (ASTAR_GRID_W * ASTAR_GRID_H)
static int16_t s_open_x[OPEN_LIST_MAX];
static int16_t s_open_y[OPEN_LIST_MAX];
static int16_t s_open_f[OPEN_LIST_MAX];
static uint16_t s_open_count;

// 方向
#define NUM_DIRS 8
static const int8_t s_dx[NUM_DIRS] = {0, 1, 1, 1, 0, -1, -1, -1};
static const int8_t s_dy[NUM_DIRS] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int16_t s_cost[NUM_DIRS] = {10, 14, 10, 14, 10, 14, 10, 14};

// ============================================================
// 内部函数
// ============================================================

static inline int16_t Heuristic(int16_t x1, int16_t y1, int16_t x2, int16_t y2)
{
  int16_t dx = abs(x1 - x2);
  int16_t dy = abs(y1 - y2);
  int16_t min_d = (dx < dy) ? dx : dy;
  int16_t max_d = (dx > dy) ? dx : dy;
  return (int16_t)(10 * max_d + 4 * min_d);
}

static inline bool InBounds(int16_t x, int16_t y)
{
  return (x >= 0 && x < ASTAR_GRID_W && y >= 0 && y < ASTAR_GRID_H);
}

static inline bool IsBlocked(int16_t x, int16_t y)
{
  return !InBounds(x, y) || s_grid[y][x];
}

static bool IsAStarCellBlocked(float center_x, float center_y, uint8_t *penalty)
{
  const float half = ASTAR_CELL_SIZE * 0.5f;
  const float sample_step = OGM_CELL_SIZE;
  int16_t center_gx, center_gy;
  int16_t sample_count = 0;
  int16_t uncertain_count = 0;

  if (penalty != NULL)
  {
    *penalty = 0;
  }

  if (!SLAM_WorldToGrid(center_x, center_y, &center_gx, &center_gy))
  {
    return true;
  }

  for (float wy = center_y - half; wy <= center_y + half; wy += sample_step)
  {
    for (float wx = center_x - half; wx <= center_x + half; wx += sample_step)
    {
      int16_t slam_gx, slam_gy;
      if (!SLAM_WorldToGrid(wx, wy, &slam_gx, &slam_gy))
      {
        return true;
      }

      uint8_t occ = SLAM_GetCell(slam_gx, slam_gy);
      if (occ > ASTAR_OCC_THRESHOLD)
      {
        return true;
      }
      if (occ >= ASTAR_FREE_THRESHOLD)
      {
        uncertain_count++;
      }
      sample_count++;
    }
  }

  if (penalty != NULL && sample_count > 0 && uncertain_count > sample_count / 2)
  {
    *penalty = ASTAR_UNKNOWN_PENALTY;
  }
  return false;
}

static void InitGrid(void)
{
  // 清零
  memset(s_grid, 0, sizeof(s_grid));
  memset(s_grid_penalty, 0, sizeof(s_grid_penalty));

  // 从SLAM地图采样，标记障碍物
  for (int y = 0; y < ASTAR_GRID_H; y++)
  {
    for (int x = 0; x < ASTAR_GRID_W; x++)
    {
      // 转换到SLAM地图坐标
      float world_x = ((float)x - ASTAR_GRID_W/2.0f) * ASTAR_CELL_SIZE;
      float world_y = ((float)y - ASTAR_GRID_H/2.0f) * ASTAR_CELL_SIZE;

      uint8_t penalty = 0;
      if (IsAStarCellBlocked(world_x, world_y, &penalty))
      {
        s_grid[y][x] = 1;  // 标记为障碍
      }
      s_grid_penalty[y][x] = penalty;
    }
  }
}

static void InflateObstacles(void)
{
  static uint8_t inflated[ASTAR_GRID_H][ASTAR_GRID_W];
  memcpy(inflated, s_grid, sizeof(s_grid));

  for (int y = 0; y < ASTAR_GRID_H; y++)
  {
    for (int x = 0; x < ASTAR_GRID_W; x++)
    {
      if (s_grid[y][x])
      {
        for (int8_t dy = -ASTAR_INFLATION_RADIUS; dy <= ASTAR_INFLATION_RADIUS; dy++)
        {
          for (int8_t dx = -ASTAR_INFLATION_RADIUS; dx <= ASTAR_INFLATION_RADIUS; dx++)
          {
            int16_t nx = x + dx;
            int16_t ny = y + dy;
            if (InBounds(nx, ny))
              inflated[ny][nx] = 1;
          }
        }
      }
    }
  }
  memcpy(s_grid, inflated, sizeof(s_grid));
}

static void ClearNodes(void)
{
  for (int y = 0; y < ASTAR_GRID_H; y++)
    for (int x = 0; x < ASTAR_GRID_W; x++)
    {
      s_nodes[y][x].g = 32767;
      s_nodes[y][x].parent_idx = -1;
      s_nodes[y][x].state = 0;
    }
}

static void OpenListClear(void) { s_open_count = 0; }

static void OpenListPush(int16_t x, int16_t y, int16_t f)
{
  if (s_open_count >= OPEN_LIST_MAX) return;

  uint16_t i = s_open_count++;
  s_open_x[i] = x;
  s_open_y[i] = y;
  s_open_f[i] = f;

  while (i > 0 && s_open_f[i] > s_open_f[i-1])
  {
    int16_t tmp;
    tmp = s_open_x[i]; s_open_x[i] = s_open_x[i-1]; s_open_x[i-1] = tmp;
    tmp = s_open_y[i]; s_open_y[i] = s_open_y[i-1]; s_open_y[i-1] = tmp;
    tmp = s_open_f[i]; s_open_f[i] = s_open_f[i-1]; s_open_f[i-1] = tmp;
    i--;
  }
}

static bool OpenListPop(int16_t *x, int16_t *y)
{
  if (s_open_count == 0) return false;
  *x = s_open_x[--s_open_count];
  *y = s_open_y[s_open_count];
  return true;
}

static bool DiagonalOk(int16_t x, int16_t y, int8_t dx, int8_t dy)
{
  return !IsBlocked(x + dx, y) && !IsBlocked(x, y + dy);
}

static bool FindPath(int16_t sx, int16_t sy, int16_t gx, int16_t gy)
{
  if (!InBounds(sx, sy) || !InBounds(gx, gy))
    return false;

  // 允许起点和终点是障碍物（可能被膨胀了），清除它们
  uint8_t saved_start = s_grid[sy][sx];
  uint8_t saved_goal = s_grid[gy][gx];
  s_grid[sy][sx] = 0;
  s_grid[gy][gx] = 0;

  ClearNodes();
  OpenListClear();

  s_nodes[sy][sx].g = 0;
  s_nodes[sy][sx].parent_idx = -1;
  s_nodes[sy][sx].state = 1;
  OpenListPush(sx, sy, Heuristic(sx, sy, gx, gy));

  bool found = false;

  while (s_open_count > 0)
  {
    int16_t cx, cy;
    if (!OpenListPop(&cx, &cy)) break;

    if (s_nodes[cy][cx].state == 2) continue;
    s_nodes[cy][cx].state = 2;

    if (cx == gx && cy == gy)
    {
      found = true;
      break;
    }

    for (uint8_t d = 0; d < NUM_DIRS; d++)
    {
      int16_t nx = cx + s_dx[d];
      int16_t ny = cy + s_dy[d];

      if (!InBounds(nx, ny) || IsBlocked(nx, ny) || s_nodes[ny][nx].state == 2)
        continue;

      if (s_dx[d] && s_dy[d] && !DiagonalOk(cx, cy, s_dx[d], s_dy[d]))
        continue;

      int16_t new_g = s_nodes[cy][cx].g + s_cost[d] + (int16_t)s_grid_penalty[ny][nx];

      if (new_g < s_nodes[ny][nx].g)
      {
        s_nodes[ny][nx].g = new_g;
        s_nodes[ny][nx].parent_idx = cy * ASTAR_GRID_W + cx;
        s_nodes[ny][nx].state = 1;
        OpenListPush(nx, ny, new_g + Heuristic(nx, ny, gx, gy));
      }
    }
  }

  // 恢复原始值
  s_grid[sy][sx] = saved_start;
  s_grid[gy][gx] = saved_goal;

  return found;
}

static uint8_t Backtrace(int16_t gx, int16_t gy)
{
  uint8_t count = 0;
  int16_t cx = gx;
  int16_t cy = gy;

  while (cx >= 0 && count < ASTAR_MAX_PATH_LENGTH)
  {
    // A*网格坐标转SLAM网格坐标
    float world_x = ((float)cx - ASTAR_GRID_W/2.0f) * ASTAR_CELL_SIZE;
    float world_y = ((float)cy - ASTAR_GRID_H/2.0f) * ASTAR_CELL_SIZE;

    int16_t slam_gx, slam_gy;
    if (SLAM_WorldToGrid(world_x, world_y, &slam_gx, &slam_gy))
    {
      s_path.waypoints[count].x = slam_gx;
      s_path.waypoints[count].y = slam_gy;
      count++;
    }

    int16_t pi = s_nodes[cy][cx].parent_idx;
    if (pi < 0) break;
    cx = pi % ASTAR_GRID_W;
    cy = pi / ASTAR_GRID_W;
  }

  // 反转
  for (uint8_t i = 0; i < count/2; i++)
  {
    AStarWaypoint_t tmp = s_path.waypoints[i];
    s_path.waypoints[i] = s_path.waypoints[count-1-i];
    s_path.waypoints[count-1-i] = tmp;
  }

  return count;
}

static inline int16_t WorldToAStarGrid(float world_pos)
{
  float grid = world_pos / ASTAR_CELL_SIZE + ASTAR_GRID_W / 2.0f;
  if (grid >= 0.0f)
  {
    return (int16_t)(grid + 0.5f);
  }
  return (int16_t)(grid - 0.5f);
}

// ============================================================
// 公共API
// ============================================================

void AStar_Init(void)
{
  memset(&s_path, 0, sizeof(s_path));
  memset(s_grid, 0, sizeof(s_grid));
  memset(s_nodes, 0, sizeof(s_nodes));
  s_open_count = 0;
}

void AStar_InflateObstacles(void)
{
  InitGrid();
  InflateObstacles();
}

bool AStar_RequestPath(int16_t target_gx, int16_t target_gy)
{
  // 获取世界坐标
  Pose2D_t pose = SLAM_GetPose();

  AStar_InflateObstacles();

  // 转换到A*网格坐标
  int16_t sx = WorldToAStarGrid(pose.x);
  int16_t sy = WorldToAStarGrid(pose.y);

  // 目标世界坐标
  float twx, twy;
  if (!SLAM_GridToWorld(target_gx, target_gy, &twx, &twy))
  {
    s_path.state = ASTAR_STATE_NO_PATH;
    s_path.waypoint_count = 0;
    return false;
  }

  int16_t gx = WorldToAStarGrid(twx);
  int16_t gy = WorldToAStarGrid(twy);

  if (!FindPath(sx, sy, gx, gy))
  {
    s_path.state = ASTAR_STATE_NO_PATH;
    s_path.waypoint_count = 0;
    return false;
  }

  s_path.waypoint_count = Backtrace(gx, gy);
  if (s_path.waypoint_count == 0)
  {
    s_path.state = ASTAR_STATE_NO_PATH;
    return false;
  }
  s_path.state = ASTAR_STATE_RUNNING;
  s_path.current_waypoint_index = 0;
  s_path.target_x = target_gx;
  s_path.target_y = target_gy;

  return true;
}

bool AStar_RequestPathWorld(float target_x_m, float target_y_m)
{
  int16_t target_gx, target_gy;
  if (!SLAM_WorldToGrid(target_x_m, target_y_m, &target_gx, &target_gy))
    return false;
  return AStar_RequestPath(target_gx, target_gy);
}

void AStar_CancelPath(void)
{
  s_path.state = ASTAR_STATE_IDLE;
  s_path.waypoint_count = 0;
  s_path.current_waypoint_index = 0;
}

AStarState_t AStar_Update(int16_t current_gx, int16_t current_gy, float current_theta)
{
  (void)current_theta;

  if (s_path.state != ASTAR_STATE_RUNNING)
    return s_path.state;

  if (s_path.waypoint_count == 0)
  {
    s_path.state = ASTAR_STATE_IDLE;
    return s_path.state;
  }

  if (AStar_IsAtWaypoint(current_gx, current_gy))
  {
    s_path.current_waypoint_index++;
    if (s_path.current_waypoint_index >= s_path.waypoint_count)
    {
      s_path.state = ASTAR_STATE_ARRIVED;
      return s_path.state;
    }
  }

  return s_path.state;
}

const AStarPath_t* AStar_GetPath(void) { return &s_path; }
AStarState_t AStar_GetState(void) { return s_path.state; }
bool AStar_IsNavigating(void) { return s_path.state == ASTAR_STATE_RUNNING; }

bool AStar_GetNextWaypoint(int16_t *x, int16_t *y)
{
  if (s_path.state != ASTAR_STATE_RUNNING || s_path.current_waypoint_index >= s_path.waypoint_count)
    return false;
  *x = s_path.waypoints[s_path.current_waypoint_index].x;
  *y = s_path.waypoints[s_path.current_waypoint_index].y;
  return true;
}

bool AStar_GetNextWaypointWorld(float *x, float *y)
{
  int16_t gx, gy;
  if (!AStar_GetNextWaypoint(&gx, &gy)) return false;
  float wx, wy;
  if (!SLAM_GridToWorld(gx, gy, &wx, &wy)) return false;
  *x = wx;
  *y = wy;
  return true;
}

bool AStar_IsAtWaypoint(int16_t current_gx, int16_t current_gy)
{
  if (s_path.state != ASTAR_STATE_RUNNING) return false;
  if (s_path.current_waypoint_index >= s_path.waypoint_count) return true;

  int16_t dx = abs(current_gx - s_path.waypoints[s_path.current_waypoint_index].x);
  int16_t dy = abs(current_gy - s_path.waypoints[s_path.current_waypoint_index].y);
  return (dx <= ASTAR_ARRIVAL_THRESHOLD && dy <= ASTAR_ARRIVAL_THRESHOLD);
}

void AStar_NextWaypoint(void)
{
  if (s_path.current_waypoint_index < s_path.waypoint_count)
    s_path.current_waypoint_index++;
}

float AStar_GetTargetAngle(int16_t cx, int16_t cy)
{
  int16_t tx, ty;
  if (!AStar_GetNextWaypoint(&tx, &ty)) return 0.0f;
  int16_t dx = tx - cx;
  int16_t dy = ty - cy;  // A* Y增加=向下，需要反转
  if (dx == 0 && dy == 0) return 0.0f;
  return atan2f((float)(-dy), (float)dx);  // 反转Y轴
}
