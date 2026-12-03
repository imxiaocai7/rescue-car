#ifndef RESCUEBOT_QUATERNION_EKF_H
#define RESCUEBOT_QUATERNION_EKF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /* EKF state: quaternion [w,x,y,z] followed by gyro x/y bias (rad/s). */
  float x[6];
  float P[36];
  float accel[3];
  float q[4];
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  float innovation;
  uint32_t update_count;
  uint16_t error_count;
  uint8_t initialized;
  uint8_t converged;
} QuaternionEkf_t;

void QuaternionEKF_Init(QuaternionEkf_t *ekf);
void QuaternionEKF_Update(QuaternionEkf_t *ekf,
                          float gx, float gy, float gz,
                          float ax, float ay, float az, float dt);

#ifdef __cplusplus
}
#endif

#endif
