#include "wheel_odometry.h"

#include <math.h>

#define WHEEL_DIAMETER_MM 70.0f
#define WHEEL_TRACK_MM 150.0f
#define PI 3.14159265359f
#define DEG_TO_RAD (PI / 180.0f)
#define MM_PER_COUNT (PI * WHEEL_DIAMETER_MM / ENCODER_COUNTS_PER_WHEEL_REV)

static float WrapDegrees(float angle)
{
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

void WheelOdometry_Init(WheelOdometry_t *pose)
{
  *pose = (WheelOdometry_t){150.0f, 150.0f, 0.0f, 0.0f, 0U};
}

void WheelOdometry_Update(WheelOdometry_t *pose, int32_t left_counts,
                          int32_t right_counts, float imu_yaw_deg,
                          uint8_t imu_fresh)
{
  const float left_mm = (float)left_counts * MM_PER_COUNT;
  const float right_mm = (float)right_counts * MM_PER_COUNT;
  const float distance_mm = 0.5f * (left_mm + right_mm);
  const float wheel_turn_deg = (right_mm - left_mm) / (WHEEL_TRACK_MM * DEG_TO_RAD);
  float turn_deg = wheel_turn_deg;
  float midpoint_rad;

  if (imu_fresh != 0U && isfinite(imu_yaw_deg))
  {
    if (pose->imu_tracking != 0U)
    {
      const float heading_deg = WrapDegrees(imu_yaw_deg + pose->imu_heading_offset_deg);
      turn_deg = WrapDegrees(heading_deg - pose->yaw_deg);
    }
    else
    {
      /* Align the IMU to the current wheel heading on startup or recovery. */
      pose->imu_heading_offset_deg = WrapDegrees(pose->yaw_deg + turn_deg - imu_yaw_deg);
      pose->imu_tracking = 1U;
    }
  }
  else
  {
    pose->imu_tracking = 0U;
  }

  midpoint_rad = (pose->yaw_deg + 0.5f * turn_deg) * DEG_TO_RAD;
  pose->x_mm -= distance_mm * sinf(midpoint_rad);
  pose->y_mm += distance_mm * cosf(midpoint_rad);
  pose->yaw_deg = WrapDegrees(pose->yaw_deg + turn_deg);
}
