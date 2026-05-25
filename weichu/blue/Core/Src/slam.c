#include "slam.h"
#include "encoder.h"
#include <math.h>
#include <string.h>

// ============================================================
// 参数定义（直接使用 encoder.h 里的定义，避免重复）
// ============================================================

// 对数赔率参数 (log-odds)
#define LOG_ODDS_FREE      -1      // 空闲增加 log-odds
#define LOG_ODDS_OCCUPIED  2       // 占据增加 log-odds
#define LOG_ODDS_MAX       127
#define LOG_ODDS_MIN      -127

// LiDAR 射线最大距离 (m)
#define LIDAR_MAX_RANGE_M  3.0f

// 占据阈值
#define OCCUPANCY_THRESHOLD 55     // >55 视为占据

// 匹配时的降采样点数 (72个点，约每5度一个点，适配5cm格子)
#define MATCH_POINTS_COUNT 72

// 局部爬山搜索的步长 (适配5cm格子)
#define SEARCH_STEP_XY_M   0.01f   // 位置搜索步长: 1cm
#define SEARCH_STEP_TH_RAD 0.017f  // 角度搜索步长: 约 1 度 (0.017 rad)
#define SCAN_MATCH_MIN_POINTS       40U
#define SCAN_MATCH_MIN_MAP_UPDATES  5U
#define SCAN_MATCH_MIN_SCORE_GAIN   4
#define SCAN_MATCH_MAX_XY_M         0.015f
#define SCAN_MATCH_MAX_TH_RAD       0.030f

// ============================================================
// 静态变量
// ============================================================
static SLAM_State_t s_slam;
static int8_t s_log_odds[OGM_HEIGHT][OGM_WIDTH]; // 有符号 8 位对数赔率地图，防止负数下溢
static int16_t s_robot_gx;
static int16_t s_robot_gy;
static float s_wheelbase_m = 0.100f;

// ============================================================
// 数学辅助函数
// ============================================================
static inline float NormalizeAngle(float a)
{
  while (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
  while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
  return a;
}

static inline int16_t ClampGridX(int32_t v)
{
  if (v < 0) return 0;
  if (v >= OGM_WIDTH) return OGM_WIDTH - 1;
  return (int16_t)v;
}

static inline int16_t ClampGridY(int32_t v)
{
  if (v < 0) return 0;
  if (v >= OGM_HEIGHT) return OGM_HEIGHT - 1;
  return (int16_t)v;
}

static inline int32_t RoundToGrid(float v)
{
  return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

// ============================================================
// 占用概率转换 (Log-Odds 映射到 0~100 概率)
// ============================================================
static uint8_t LogOddsToProbability(int16_t log_odds)
{
  if (log_odds > LOG_ODDS_MAX) log_odds = LOG_ODDS_MAX;
  if (log_odds < LOG_ODDS_MIN) log_odds = LOG_ODDS_MIN;

  // 映射关系：LOG_ODDS_MIN(-127)->0%, 0->50%, LOG_ODDS_MAX(127)->100%
  float prob = 50.0f + 50.0f * ((float)log_odds / (float)LOG_ODDS_MAX);
  if (prob < 0.0f) prob = 0.0f;
  if (prob > 100.0f) prob = 100.0f;
  return (uint8_t)(prob + 0.5f);
}

// ============================================================
// 射线投射更新算法 (Bresenham 均匀步进法)
// ============================================================
static void RaycastUpdate(float start_x, float start_y, float angle_rad, float dist_m)
{
  if (dist_m < 0.02f || dist_m > LIDAR_MAX_RANGE_M) return;

  // 计算激光打到的终点（障碍物世界坐标）
  float end_x = start_x + dist_m * cosf(angle_rad);
  float end_y = start_y + dist_m * sinf(angle_rad);

  float dx = end_x - start_x;
  float dy = end_y - start_y;
  float total_dist = sqrtf(dx * dx + dy * dy);
  if (total_dist < 0.001f) return;

  // 均匀步进，每 2cm 一个采样点进行空闲概率更新
  float step = 0.02f;
  int16_t num_steps = (int16_t)(total_dist / step);

  for (int16_t i = 0; i <= num_steps; i++)
  {
    float t = (i == 0) ? 0.0f : (float)i * step / total_dist;
    float wx = start_x + t * dx;
    float wy = start_y + t * dy;

    int16_t gx, gy;
    if (!SLAM_WorldToGrid(wx, wy, &gx, &gy)) continue;

    // 最后一个点是激光击中的障碍物点，沿途的点均为空闲路面
    if (i == num_steps)
    {
      SLAM_AddLogOdds(gx, gy, LOG_ODDS_OCCUPIED);
    }
    else
    {
      SLAM_AddLogOdds(gx, gy, LOG_ODDS_FREE);
    }
  }
}

// ============================================================
// 内部辅助函数：计算某个假设姿态下的点云与现有地图的重合得分
// ============================================================
static int32_t CalculatePoseScore(float test_x, float test_y, float test_theta,
                                  const float* angles, const float* distances, uint16_t count)
{
  int32_t score = 0;
  const float LIDAR_OFFSET_X = -0.07f; // LiDAR 物理中心向后偏移 7cm

  // 计算假设姿态下的 LiDAR 物理中心坐标
  float lidar_x = test_x + LIDAR_OFFSET_X * cosf(test_theta);
  float lidar_y = test_y + LIDAR_OFFSET_X * sinf(test_theta);

  uint16_t step = count / MATCH_POINTS_COUNT;
  if (step == 0) step = 1;

  for (uint16_t i = 0; i < count; i += step)
  {
    float dist_m = distances[i] / 1000.0f;
    if (dist_m < 0.1f || dist_m > 3.0f) continue;

    float angle_rad = angles[i] * (float)M_PI / 180.0f;

    // 【核心修复】：使用减号保证扫描匹配与建图模块的镜像反转完全一致
    float hit_x = lidar_x + dist_m * cosf(test_theta - angle_rad);
    float hit_y = lidar_y + dist_m * sinf(test_theta - angle_rad);

    int16_t gx, gy;
    if (SLAM_WorldToGrid(hit_x, hit_y, &gx, &gy))
    {
      uint8_t cell_prob = SLAM_GetCell(gx, gy);
      if (cell_prob > OCCUPANCY_THRESHOLD) {
        score += cell_prob; // 若落入已知障碍物网格，增加重合得分
      }
    }
  }
  return score;
}

// ============================================================
// 公共 API 实现
// ============================================================

void SLAM_Init(void)
{
  memset(&s_slam, 0, sizeof(SLAM_State_t));
  memset(s_log_odds, 0, sizeof(s_log_odds));

  s_slam.pose.x = 0.0f;
  s_slam.pose.y = 0.0f;
  s_slam.pose.theta = 0.0f;

  s_robot_gx = OGM_WIDTH / 2;
  s_robot_gy = OGM_HEIGHT / 2;

  s_slam.map.initialized = true;
  s_slam.lidar_connected = false;
  s_slam.update_count = 0;

  for (uint16_t y = 0; y < OGM_HEIGHT; y++)
  {
    for (uint16_t x = 0; x < OGM_WIDTH; x++)
    {
      s_slam.map.cells[y][x] = OGM_UNKOWN;
    }
  }
}

void SLAM_Reset(void)
{
  SLAM_Init();
}

void SLAM_UpdateOdometry(float left_delta, float right_delta, float wheelbase_m)
{
  s_wheelbase_m = wheelbase_m;

  float wheel_circumference = 2.0f * (float)M_PI * (ENCODER_WHEEL_RADIUS_MM / 1000.0f);
  float left_dist  = (float)left_delta  / ENCODER_PULSES_PER_REV * wheel_circumference;
  float right_dist = (float)right_delta / ENCODER_PULSES_PER_REV * wheel_circumference;

  float delta_theta = (right_dist - left_dist) / s_wheelbase_m;
  float delta_s = (left_dist + right_dist) * 0.5f;

  s_slam.pose.theta = NormalizeAngle(s_slam.pose.theta + delta_theta);
  s_slam.pose.x += delta_s * cosf(s_slam.pose.theta);
  s_slam.pose.y += delta_s * sinf(s_slam.pose.theta);

  SLAM_GetPoseGrid(&s_robot_gx, &s_robot_gy);
}

Pose2D_t SLAM_GetPose(void)
{
  return s_slam.pose;
}

void SLAM_GetPosePtr(Pose2D_t *pose)
{
  if (pose != NULL) *pose = s_slam.pose;
}

void SLAM_SetPose(float x, float y, float theta)
{
  s_slam.pose.x = x;
  s_slam.pose.y = y;
  s_slam.pose.theta = NormalizeAngle(theta);
  SLAM_GetPoseGrid(&s_robot_gx, &s_robot_gy);
}

void SLAM_UpdateCell(float angle_deg, float distance_mm)
{
  float angle_rad = NormalizeAngle(angle_deg * (float)M_PI / 180.0f);
  float dist_m = distance_mm / 1000.0f;

  // 严格过滤近距离车体阴影与远距离无效噪点
  if (dist_m < 0.1f || dist_m > 3.0f)
  {
    return;
  }

  const float LIDAR_OFFSET_X = -0.07f;
  float lidar_world_x = s_slam.pose.x + LIDAR_OFFSET_X * cosf(s_slam.pose.theta);
  float lidar_world_y = s_slam.pose.y + LIDAR_OFFSET_X * sinf(s_slam.pose.theta);

  // 【核心修改】：使用减号修复雷达顺时针带来的左右镜像问题
  float hit_world_x = lidar_world_x + dist_m * cosf(s_slam.pose.theta - angle_rad);
  float hit_world_y = lidar_world_y + dist_m * sinf(s_slam.pose.theta - angle_rad);

  int16_t gx, gy;
  if (!SLAM_WorldToGrid(hit_world_x, hit_world_y, &gx, &gy))
  {
      return; // 越界保护
  }

  // 执行射线追踪更新网格，同样传入减号
  RaycastUpdate(lidar_world_x, lidar_world_y, s_slam.pose.theta - angle_rad, dist_m);
}

bool SLAM_ScanMatch(const float* angles, const float* distances, uint16_t count)
{
  if (angles == NULL || distances == NULL ||
      count < SCAN_MATCH_MIN_POINTS ||
      s_slam.update_count < SCAN_MATCH_MIN_MAP_UPDATES)
  {
    return false;
  }

  float best_x = s_slam.pose.x;
  float best_y = s_slam.pose.y;
  float best_theta = s_slam.pose.theta;

  // 计算里程计初始估计姿态的分数
  int32_t best_score = CalculatePoseScore(best_x, best_y, best_theta, angles, distances, count);
  int32_t base_score = best_score;

  // 爬山法微调：搜索当前姿态周边的 3x3x3 空间网格
  float dx[] = {0.0f, -SEARCH_STEP_XY_M, SEARCH_STEP_XY_M};
  float dy[] = {0.0f, -SEARCH_STEP_XY_M, SEARCH_STEP_XY_M};
  float dth[] = {0.0f, -SEARCH_STEP_TH_RAD, SEARCH_STEP_TH_RAD};

  for(int i = 0; i < 3; i++) {
    for(int j = 0; j < 3; j++) {
      for(int k = 0; k < 3; k++) {
        if(i == 0 && j == 0 && k == 0) continue;

        float test_x = s_slam.pose.x + dx[i];
        float test_y = s_slam.pose.y + dy[j];
        float test_theta = s_slam.pose.theta + dth[k];

        int32_t score = CalculatePoseScore(test_x, test_y, test_theta, angles, distances, count);

        // 寻找最优匹配位姿
        if (score > best_score) {
          best_score = score;
          best_x = test_x;
          best_y = test_y;
          best_theta = test_theta;
        }
      }
    }
  }

  float dx_m = best_x - s_slam.pose.x;
  float dy_m = best_y - s_slam.pose.y;
  float dtheta_rad = NormalizeAngle(best_theta - s_slam.pose.theta);
  float xy_m = sqrtf(dx_m * dx_m + dy_m * dy_m);
  if ((best_score - base_score) < SCAN_MATCH_MIN_SCORE_GAIN ||
      xy_m > SCAN_MATCH_MAX_XY_M ||
      fabsf(dtheta_rad) > SCAN_MATCH_MAX_TH_RAD)
  {
    return false;
  }

  // 用匹配得分最高的物理位姿覆盖纯轮式里程计的值，强行消除漂移
  s_slam.pose.x = best_x;
  s_slam.pose.y = best_y;
  s_slam.pose.theta = NormalizeAngle(best_theta);
  SLAM_GetPoseGrid(&s_robot_gx, &s_robot_gy);
  return true;
}

void SLAM_UpdateScan(const float *angles, const float *distances, uint16_t count)
{
  for (uint16_t i = 0; i < count; i++)
  {
    SLAM_UpdateCell(angles[i], distances[i]);
  }
  s_slam.update_count++;
}

bool SLAM_WorldToGrid(float wx, float wy, int16_t *gx, int16_t *gy)
{
  int32_t cx = OGM_WIDTH / 2;
  int32_t cy = OGM_HEIGHT / 2;

  int32_t gxi = cx + RoundToGrid(wx / OGM_CELL_SIZE);
  int32_t gyi = cy - RoundToGrid(wy / OGM_CELL_SIZE);

  if (gx != NULL) *gx = ClampGridX(gxi);
  if (gy != NULL) *gy = ClampGridY(gyi);

  return (gxi >= 0 && gxi < (int32_t)OGM_WIDTH &&
          gyi >= 0 && gyi < (int32_t)OGM_HEIGHT);
}

bool SLAM_GridToWorld(int16_t gx, int16_t gy, float *wx, float *wy)
{
  if (gx < 0 || gx >= (int16_t)OGM_WIDTH ||
      gy < 0 || gy >= (int16_t)OGM_HEIGHT)
  {
    return false;
  }

  int32_t cx = OGM_WIDTH / 2;
  int32_t cy = OGM_HEIGHT / 2;

  if (wx != NULL) *wx = (float)((int32_t)gx - cx) * OGM_CELL_SIZE;
  if (wy != NULL) *wy = (float)((int32_t)cy - (int32_t)gy) * OGM_CELL_SIZE;
  return true;
}

uint8_t SLAM_GetCell(int16_t gx, int16_t gy)
{
  if (gx < 0 || gx >= (int16_t)OGM_WIDTH ||
      gy < 0 || gy >= (int16_t)OGM_HEIGHT)
  {
    return OGM_UNKOWN;
  }
  return s_slam.map.cells[gy][gx];
}

void SLAM_SetCell(int16_t gx, int16_t gy, uint8_t val)
{
  if (gx < 0 || gx >= (int16_t)OGM_WIDTH ||
      gy < 0 || gy >= (int16_t)OGM_HEIGHT)
  {
    return;
  }
  s_slam.map.cells[gy][gx] = val;
}

void SLAM_AddLogOdds(int16_t gx, int16_t gy, int8_t delta)
{
  if (gx < 0 || gx >= (int16_t)OGM_WIDTH ||
      gy < 0 || gy >= (int16_t)OGM_HEIGHT)
  {
    return;
  }

  int16_t new_lo = (int16_t)s_log_odds[gy][gx] + (int16_t)delta;
  if (new_lo > LOG_ODDS_MAX) new_lo = LOG_ODDS_MAX;
  if (new_lo < LOG_ODDS_MIN) new_lo = LOG_ODDS_MIN;

  s_log_odds[gy][gx] = (int8_t)new_lo;
  s_slam.map.cells[gy][gx] = LogOddsToProbability(new_lo);
}

const OGM_Map_t* SLAM_GetMap(void)
{
  return &s_slam.map;
}

void SLAM_GetPoseGrid(int16_t *gx, int16_t *gy)
{
  int32_t cx = OGM_WIDTH / 2;
  int32_t cy = OGM_HEIGHT / 2;

  int32_t gxi = cx + RoundToGrid(s_slam.pose.x / OGM_CELL_SIZE);
  int32_t gyi = cy - RoundToGrid(s_slam.pose.y / OGM_CELL_SIZE);

  if (gx != NULL) *gx = ClampGridX(gxi);
  if (gy != NULL) *gy = ClampGridY(gyi);
}
