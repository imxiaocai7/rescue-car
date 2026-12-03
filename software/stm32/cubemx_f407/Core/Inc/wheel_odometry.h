#ifndef RESCUEBOT_WHEEL_ODOMETRY_H
#define RESCUEBOT_WHEEL_ODOMETRY_H

#include <stdint.h>

#define ENCODER_COUNTS_PER_WHEEL_REV 1560U

typedef struct
{
  float x_mm;
  float y_mm;
  float yaw_deg;
  float imu_heading_offset_deg;
  uint8_t imu_tracking;
} WheelOdometry_t;

void WheelOdometry_Init(WheelOdometry_t *pose);
void WheelOdometry_Update(WheelOdometry_t *pose, int32_t left_counts,
                          int32_t right_counts, float imu_yaw_deg,
                          uint8_t imu_fresh);

#endif
