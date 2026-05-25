#ifndef LIDAR_SCAN_H
#define LIDAR_SCAN_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint16_t front_mm;
  uint16_t front_left_mm;
  uint16_t front_right_mm;
  uint16_t left_mm;
  uint16_t right_mm;
  uint32_t frame_count;
  uint32_t last_update_ms;
  bool valid;
} LidarScanSectors_t;

void LidarScan_Init(void);
void LidarScan_Reset(void);
void LidarScan_UpdatePoint(float angle_deg, float distance_mm, uint8_t quality, uint32_t timestamp_ms);
bool LidarScan_GetSectors(LidarScanSectors_t *out);
bool LidarScan_IsTimeout(uint32_t now_ms, uint32_t timeout_ms);

#endif /* LIDAR_SCAN_H */
