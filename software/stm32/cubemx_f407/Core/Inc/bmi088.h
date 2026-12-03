#ifndef __BMI088_H__
#define __BMI088_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef struct
{
  uint8_t accel_address;
  uint8_t gyro_address;
  uint8_t accel_id;
  uint8_t gyro_id;
  uint8_t accel_present;
  uint8_t gyro_present;
  int16_t accel_raw[3];
  int16_t gyro_raw[3];
  uint16_t accel_errors;
  uint16_t gyro_errors;
} Bmi088_Data_t;

void BMI088_Init(I2C_HandleTypeDef *i2c, Bmi088_Data_t *data);
void BMI088_Read(I2C_HandleTypeDef *i2c, Bmi088_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif
