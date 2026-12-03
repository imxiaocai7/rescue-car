#include "quaternion_ekf.h"
#include <math.h>
#include <string.h>

/* Parameters match the reference QuaternionEKF Init(10, 0.001, 1e7, 1, 0). */
#define QEKF_PROCESS_Q 10.0f
#define QEKF_BIAS_Q 0.001f
#define QEKF_MEASURE_R 10000000.0f
#define QEKF_CHI_SQUARE_LIMIT 1.0e-8f
#define QEKF_DEG_PER_RAD 57.29577951308232f

static void multiply6(const float a[36], const float b[36], float out[36])
{
  unsigned int row, col, k;
  for (row = 0U; row < 6U; ++row)
  {
    for (col = 0U; col < 6U; ++col)
    {
      float sum = 0.0f;
      for (k = 0U; k < 6U; ++k)
        sum += a[row * 6U + k] * b[k * 6U + col];
      out[row * 6U + col] = sum;
    }
  }
}

static int inverse3(const float a[9], float out[9])
{
  const float c00 = a[4] * a[8] - a[5] * a[7];
  const float c01 = a[5] * a[6] - a[3] * a[8];
  const float c02 = a[3] * a[7] - a[4] * a[6];
  float determinant = a[0] * c00 + a[1] * c01 + a[2] * c02;

  if (fabsf(determinant) < 1.0e-20f) return 0;
  determinant = 1.0f / determinant;
  out[0] = c00 * determinant;
  out[1] = (a[2] * a[7] - a[1] * a[8]) * determinant;
  out[2] = (a[1] * a[5] - a[2] * a[4]) * determinant;
  out[3] = c01 * determinant;
  out[4] = (a[0] * a[8] - a[2] * a[6]) * determinant;
  out[5] = (a[2] * a[3] - a[0] * a[5]) * determinant;
  out[6] = c02 * determinant;
  out[7] = (a[1] * a[6] - a[0] * a[7]) * determinant;
  out[8] = (a[0] * a[4] - a[1] * a[3]) * determinant;
  return 1;
}

static void normalize_quaternion(float q[4])
{
  const float norm_sq = q[0] * q[0] + q[1] * q[1] +
                        q[2] * q[2] + q[3] * q[3];
  if (norm_sq > 1.0e-12f)
  {
    const float inv_norm = 1.0f / sqrtf(norm_sq);
    q[0] *= inv_norm;
    q[1] *= inv_norm;
    q[2] *= inv_norm;
    q[3] *= inv_norm;
  }
  else
  {
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
  }
}

static void publish_euler(QuaternionEkf_t *ekf)
{
  const float q0 = ekf->x[0];
  const float q1 = ekf->x[1];
  const float q2 = ekf->x[2];
  const float q3 = ekf->x[3];
  float sin_roll = -2.0f * (q1 * q3 - q0 * q2);
  sin_roll = sin_roll < -1.0f ? -1.0f :
             (sin_roll > 1.0f ? 1.0f : sin_roll);
  ekf->q[0] = q0;
  ekf->q[1] = q1;
  ekf->q[2] = q2;
  ekf->q[3] = q3;
  ekf->roll_deg = asinf(sin_roll) * QEKF_DEG_PER_RAD;
  ekf->pitch_deg = atan2f(2.0f * (q0 * q1 + q2 * q3),
                          2.0f * (q0 * q0 + q3 * q3) - 1.0f) * QEKF_DEG_PER_RAD;
  ekf->yaw_deg = atan2f(2.0f * (q0 * q3 + q1 * q2),
                        2.0f * (q0 * q0 + q1 * q1) - 1.0f) * QEKF_DEG_PER_RAD;
}

void QuaternionEKF_Init(QuaternionEkf_t *ekf)
{
  unsigned int i;
  memset(ekf, 0, sizeof(*ekf));
  ekf->x[0] = 1.0f;
  for (i = 0U; i < 36U; ++i) ekf->P[i] = 0.1f;
  for (i = 0U; i < 4U; ++i) ekf->P[i * 6U + i] = 100000.0f;
  ekf->P[28] = 100.0f;
  ekf->P[35] = 100.0f;
  ekf->initialized = 1U;
  publish_euler(ekf);
}

void QuaternionEKF_Update(QuaternionEkf_t *ekf,
                          float gx, float gy, float gz,
                          float ax, float ay, float az, float dt)
{
  float f[36] = {0.0f};
  float ft[36];
  float fp[36];
  float p_minus[36];
  float h[18] = {0.0f};
  float hp[18];
  float s[9];
  float s_inv[9];
  float pht[18];
  float k_gain[18];
  float residual[3];
  float predicted[3];
  float normalized_accel[3];
  float accel_norm;
  float gyro_norm;
  float chi_square = 0.0f;
  float adaptive_gain = 1.0f;
  float x_minus[6];
  float x_new[6];
  float p_new[36];
  float gx_corr, gy_corr, gz_corr;
  unsigned int row, col, i;

  if (ekf == NULL || dt <= 0.0f || dt > 0.1f ||
      !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
      !isfinite(ax) || !isfinite(ay) || !isfinite(az)) return;
  if (ekf->initialized == 0U) QuaternionEKF_Init(ekf);

  gx_corr = gx - ekf->x[4];
  gy_corr = gy - ekf->x[5];
  gz_corr = gz;
  gyro_norm = sqrtf(gx_corr * gx_corr + gy_corr * gy_corr + gz_corr * gz_corr);

  if (ekf->update_count == 0U)
  {
    ekf->accel[0] = ax;
    ekf->accel[1] = ay;
    ekf->accel[2] = az;
  }
  /* Reference low-pass coefficient is zero, so this resolves to raw accel. */
  ekf->accel[0] = ax;
  ekf->accel[1] = ay;
  ekf->accel[2] = az;
  accel_norm = sqrtf(ax * ax + ay * ay + az * az);
  if (accel_norm < 1.0e-6f) return;
  normalized_accel[0] = ax / accel_norm;
  normalized_accel[1] = ay / accel_norm;
  normalized_accel[2] = az / accel_norm;

  /* Reference transition matrix: q(k|k-1)=F*q(k-1), bias states persist. */
  for (i = 0U; i < 6U; ++i) f[i * 6U + i] = 1.0f;
  f[1] = -0.5f * gx_corr * dt;
  f[2] = -0.5f * gy_corr * dt;
  f[3] = -0.5f * gz_corr * dt;
  f[6] = 0.5f * gx_corr * dt;
  f[8] = 0.5f * gz_corr * dt;
  f[9] = -0.5f * gy_corr * dt;
  f[12] = 0.5f * gy_corr * dt;
  f[13] = -0.5f * gz_corr * dt;
  f[15] = 0.5f * gx_corr * dt;
  f[18] = 0.5f * gz_corr * dt;
  f[19] = 0.5f * gy_corr * dt;
  f[20] = -0.5f * gx_corr * dt;

  for (row = 0U; row < 6U; ++row)
  {
    float sum = 0.0f;
    for (col = 0U; col < 6U; ++col) sum += f[row * 6U + col] * ekf->x[col];
    x_minus[row] = sum;
  }
  normalize_quaternion(x_minus);

  /* Linearize quaternion dependence on gyro x/y bias at predicted attitude. */
  f[4] = x_minus[1] * dt * 0.5f;
  f[5] = x_minus[2] * dt * 0.5f;
  f[10] = -x_minus[0] * dt * 0.5f;
  f[11] = x_minus[3] * dt * 0.5f;
  f[16] = -x_minus[3] * dt * 0.5f;
  f[17] = -x_minus[0] * dt * 0.5f;
  f[22] = x_minus[2] * dt * 0.5f;
  f[23] = -x_minus[1] * dt * 0.5f;

  ekf->P[28] /= 1.0f; /* lambda=1 in the reference setup */
  ekf->P[35] /= 1.0f;
  if (ekf->P[28] > 10000.0f) ekf->P[28] = 10000.0f;
  if (ekf->P[35] > 10000.0f) ekf->P[35] = 10000.0f;
  multiply6(f, ekf->P, fp);
  for (row = 0U; row < 6U; ++row)
    for (col = 0U; col < 6U; ++col) ft[row * 6U + col] = f[col * 6U + row];
  multiply6(fp, ft, p_minus);
  for (i = 0U; i < 6U; ++i)
    p_minus[i * 6U + i] += (i < 4U ? QEKF_PROCESS_Q : QEKF_BIAS_Q) * dt;

  /* Gravity observation model and its Jacobian H, matching source QEKF. */
  h[0] = -2.0f * x_minus[2]; h[1] =  2.0f * x_minus[3];
  h[2] = -2.0f * x_minus[0]; h[3] =  2.0f * x_minus[1];
  h[6] =  2.0f * x_minus[1]; h[7] =  2.0f * x_minus[0];
  h[8] =  2.0f * x_minus[3]; h[9] =  2.0f * x_minus[2];
  h[12] = 2.0f * x_minus[0]; h[13] = -2.0f * x_minus[1];
  h[14] = -2.0f * x_minus[2]; h[15] = 2.0f * x_minus[3];
  predicted[0] = 2.0f * (x_minus[1] * x_minus[3] - x_minus[0] * x_minus[2]);
  predicted[1] = 2.0f * (x_minus[0] * x_minus[1] + x_minus[2] * x_minus[3]);
  predicted[2] = x_minus[0] * x_minus[0] - x_minus[1] * x_minus[1] -
                 x_minus[2] * x_minus[2] + x_minus[3] * x_minus[3];
  for (i = 0U; i < 3U; ++i) residual[i] = normalized_accel[i] - predicted[i];

  /* S = H*Pminus*H' + R and K = Pminus*H'*inv(S). */
  for (row = 0U; row < 3U; ++row)
    for (col = 0U; col < 6U; ++col)
    {
      float sum = 0.0f;
      for (i = 0U; i < 6U; ++i) sum += h[row * 6U + i] * p_minus[i * 6U + col];
      hp[row * 6U + col] = sum;
    }
  for (row = 0U; row < 3U; ++row)
    for (col = 0U; col < 3U; ++col)
    {
      float sum = row == col ? QEKF_MEASURE_R : 0.0f;
      for (i = 0U; i < 6U; ++i) sum += hp[row * 6U + i] * h[col * 6U + i];
      s[row * 3U + col] = sum;
    }
  if (!inverse3(s, s_inv)) return;
  for (row = 0U; row < 6U; ++row)
    for (col = 0U; col < 3U; ++col)
    {
      float sum = 0.0f;
      for (i = 0U; i < 6U; ++i) sum += p_minus[row * 6U + i] * h[col * 6U + i];
      pht[row * 3U + col] = sum;
    }
  for (row = 0U; row < 6U; ++row)
    for (col = 0U; col < 3U; ++col)
    {
      float sum = 0.0f;
      for (i = 0U; i < 3U; ++i) sum += pht[row * 3U + i] * s_inv[i * 3U + col];
      k_gain[row * 3U + col] = sum;
    }
  for (row = 0U; row < 3U; ++row)
    for (col = 0U; col < 3U; ++col)
      chi_square += residual[row] * s_inv[row * 3U + col] * residual[col];
  ekf->innovation = chi_square;

  if (chi_square < 0.5f * QEKF_CHI_SQUARE_LIMIT) ekf->converged = 1U;
  if (chi_square > QEKF_CHI_SQUARE_LIMIT && ekf->converged != 0U)
  {
    if (gyro_norm < 0.3f && accel_norm > 9.3f && accel_norm < 10.3f)
    {
      if (ekf->error_count < 65535U) ++ekf->error_count;
    }
    else ekf->error_count = 0U;
    if (ekf->error_count > 50U) ekf->converged = 0U;
    else
    {
      memcpy(ekf->x, x_minus, sizeof(x_minus));
      memcpy(ekf->P, p_minus, sizeof(p_minus));
      ++ekf->update_count;
      publish_euler(ekf);
      return;
    }
  }
  else
  {
    if (chi_square > 0.1f * QEKF_CHI_SQUARE_LIMIT && ekf->converged != 0U)
      adaptive_gain = (QEKF_CHI_SQUARE_LIMIT - chi_square) /
                      (0.9f * QEKF_CHI_SQUARE_LIMIT);
    ekf->error_count = 0U;
  }

  /* Adapt bias correction by observability, and do not correct yaw quaternion. */
  for (row = 0U; row < 6U; ++row)
    for (col = 0U; col < 3U; ++col) k_gain[row * 3U + col] *= adaptive_gain;
  for (row = 4U; row < 6U; ++row)
    for (col = 0U; col < 3U; ++col)
    {
      float gravity_axis = fabsf(predicted[col]);
      float orientation = acosf(gravity_axis > 1.0f ? 1.0f : gravity_axis);
      if (orientation > 1.5707963f) orientation = 1.5707963f;
      k_gain[row * 3U + col] *= orientation / 1.5707963f;
    }
  for (row = 0U; row < 6U; ++row)
  {
    float correction = 0.0f;
    for (col = 0U; col < 3U; ++col) correction += k_gain[row * 3U + col] * residual[col];
    if (row >= 4U && ekf->converged != 0U)
      correction = correction < -0.01f * dt ? -0.01f * dt :
                   (correction > 0.01f * dt ? 0.01f * dt : correction);
    if (row == 3U) correction = 0.0f;
    x_new[row] = x_minus[row] + correction;
  }
  normalize_quaternion(x_new);

  /* Joseph-equivalent simplified covariance update used by the source EKF. */
  for (row = 0U; row < 6U; ++row)
    for (col = 0U; col < 6U; ++col)
    {
      float khp = 0.0f;
      for (i = 0U; i < 3U; ++i)
      {
        float hp_col = 0.0f;
        unsigned int j;
        for (j = 0U; j < 6U; ++j) hp_col += h[i * 6U + j] * p_minus[j * 6U + col];
        khp += k_gain[row * 3U + i] * hp_col;
      }
      p_new[row * 6U + col] = p_minus[row * 6U + col] - khp;
    }
  for (row = 0U; row < 6U; ++row)
  {
    if (p_new[row * 6U + row] < 0.0f) p_new[row * 6U + row] = 0.0f;
    for (col = row + 1U; col < 6U; ++col)
    {
      const float symmetric = 0.5f * (p_new[row * 6U + col] + p_new[col * 6U + row]);
      p_new[row * 6U + col] = symmetric;
      p_new[col * 6U + row] = symmetric;
    }
  }
  memcpy(ekf->x, x_new, sizeof(x_new));
  memcpy(ekf->P, p_new, sizeof(p_new));
  ++ekf->update_count;
  publish_euler(ekf);
}
