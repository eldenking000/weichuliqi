#include "lidar_scan.h"
#include <string.h>

#define LIDAR_SCAN_INVALID_MM     0xFFFFU
#define LIDAR_SCAN_MIN_QUALITY    10U
#define LIDAR_SCAN_MIN_DIST_MM    20.0f
#define LIDAR_SCAN_MAX_DIST_MM    4000.0f
#define LIDAR_SCAN_WINDOW_MS      200U

typedef struct {
  uint16_t front_mm;
  uint16_t front_left_mm;
  uint16_t front_right_mm;
  uint16_t left_mm;
  uint16_t right_mm;
  bool has_front;
  bool has_front_left;
  bool has_front_right;
  bool has_left;
  bool has_right;
} LidarScanAccumulator_t;

static LidarScanAccumulator_t s_current;
static LidarScanSectors_t s_last;
static uint32_t s_window_start_ms;

static float NormalizeAngle(float angle_deg)
{
  while (angle_deg < 0.0f)
  {
    angle_deg += 360.0f;
  }
  while (angle_deg >= 360.0f)
  {
    angle_deg -= 360.0f;
  }
  return angle_deg;
}

static bool AngleInRange(float angle_deg, float start_deg, float end_deg)
{
  angle_deg = NormalizeAngle(angle_deg);
  start_deg = NormalizeAngle(start_deg);
  end_deg = NormalizeAngle(end_deg);

  if (start_deg <= end_deg)
  {
    return (angle_deg >= start_deg && angle_deg <= end_deg);
  }

  return (angle_deg >= start_deg || angle_deg <= end_deg);
}

static uint16_t ClampDistanceToU16(float distance_mm)
{
  if (distance_mm <= 0.0f)
  {
    return 0U;
  }
  if (distance_mm > 65535.0f)
  {
    return 65535U;
  }
  return (uint16_t)(distance_mm + 0.5f);
}

static void MinUpdate(uint16_t *slot, bool *has_value, uint16_t value)
{
  if (!(*has_value) || value < *slot)
  {
    *slot = value;
    *has_value = true;
  }
}

static void ResetAccumulator(LidarScanAccumulator_t *acc)
{
  memset(acc, 0, sizeof(*acc));
  acc->front_mm = LIDAR_SCAN_INVALID_MM;
  acc->front_left_mm = LIDAR_SCAN_INVALID_MM;
  acc->front_right_mm = LIDAR_SCAN_INVALID_MM;
  acc->left_mm = LIDAR_SCAN_INVALID_MM;
  acc->right_mm = LIDAR_SCAN_INVALID_MM;
}

static uint16_t FinalDistance(uint16_t value, bool has_value)
{
  return has_value ? value : 0U;
}

static void PublishWindow(uint32_t timestamp_ms)
{
  s_last.front_mm = FinalDistance(s_current.front_mm, s_current.has_front);
  s_last.front_left_mm = FinalDistance(s_current.front_left_mm, s_current.has_front_left);
  s_last.front_right_mm = FinalDistance(s_current.front_right_mm, s_current.has_front_right);
  s_last.left_mm = FinalDistance(s_current.left_mm, s_current.has_left);
  s_last.right_mm = FinalDistance(s_current.right_mm, s_current.has_right);
  s_last.frame_count++;
  s_last.last_update_ms = timestamp_ms;
  s_last.valid = true;
  ResetAccumulator(&s_current);
  s_window_start_ms = timestamp_ms;
}

void LidarScan_Init(void)
{
  LidarScan_Reset();
}

void LidarScan_Reset(void)
{
  ResetAccumulator(&s_current);
  memset(&s_last, 0, sizeof(s_last));
  s_window_start_ms = 0U;
}

void LidarScan_UpdatePoint(float angle_deg, float distance_mm, uint8_t quality, uint32_t timestamp_ms)
{
  if (quality < LIDAR_SCAN_MIN_QUALITY ||
      distance_mm < LIDAR_SCAN_MIN_DIST_MM ||
      distance_mm > LIDAR_SCAN_MAX_DIST_MM)
  {
    return;
  }

  if (s_window_start_ms == 0U)
  {
    s_window_start_ms = timestamp_ms;
  }
  else if ((uint32_t)(timestamp_ms - s_window_start_ms) >= LIDAR_SCAN_WINDOW_MS)
  {
    PublishWindow(timestamp_ms);
  }

  float angle = NormalizeAngle(angle_deg);
  uint16_t distance = ClampDistanceToU16(distance_mm);

  /* Calibrated on chassis: 0 deg is front, 90 deg is right, 270 deg is left. */
  if (AngleInRange(angle, 345.0f, 15.0f))
  {
    MinUpdate(&s_current.front_mm, &s_current.has_front, distance);
  }
  if (AngleInRange(angle, 300.0f, 345.0f))
  {
    MinUpdate(&s_current.front_left_mm, &s_current.has_front_left, distance);
  }
  if (AngleInRange(angle, 15.0f, 60.0f))
  {
    MinUpdate(&s_current.front_right_mm, &s_current.has_front_right, distance);
  }
  if (AngleInRange(angle, 240.0f, 300.0f))
  {
    MinUpdate(&s_current.left_mm, &s_current.has_left, distance);
  }
  if (AngleInRange(angle, 60.0f, 120.0f))
  {
    MinUpdate(&s_current.right_mm, &s_current.has_right, distance);
  }
}

bool LidarScan_GetSectors(LidarScanSectors_t *out)
{
  if (out == NULL)
  {
    return false;
  }

  *out = s_last;

  if (!out->valid)
  {
    out->front_mm = FinalDistance(s_current.front_mm, s_current.has_front);
    out->front_left_mm = FinalDistance(s_current.front_left_mm, s_current.has_front_left);
    out->front_right_mm = FinalDistance(s_current.front_right_mm, s_current.has_front_right);
    out->left_mm = FinalDistance(s_current.left_mm, s_current.has_left);
    out->right_mm = FinalDistance(s_current.right_mm, s_current.has_right);
    out->last_update_ms = s_window_start_ms;
    out->valid = (out->front_mm != 0U ||
                  out->front_left_mm != 0U ||
                  out->front_right_mm != 0U ||
                  out->left_mm != 0U ||
                  out->right_mm != 0U);
  }

  return out->valid;
}

bool LidarScan_IsTimeout(uint32_t now_ms, uint32_t timeout_ms)
{
  uint32_t last_update = s_last.last_update_ms;
  if (last_update == 0U)
  {
    last_update = s_window_start_ms;
  }
  if (last_update == 0U)
  {
    return true;
  }
  return ((uint32_t)(now_ms - last_update) > timeout_ms);
}

