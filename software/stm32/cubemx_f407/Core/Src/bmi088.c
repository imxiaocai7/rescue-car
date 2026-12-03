#include "bmi088.h"
#include <string.h>

#define BMI088_ACCEL_ID_REG       0x00U
#define BMI088_ACCEL_ID_VALUE     0x1EU
#define BMI088_ACCEL_DATA_REG     0x12U
#define BMI088_ACCEL_RANGE_REG    0x41U
#define BMI088_ACCEL_RANGE_6G     0x01U
#define BMI088_ACCEL_PWR_CTRL     0x7DU
#define BMI088_ACCEL_ENABLE       0x04U
#define BMI088_GYRO_ID_REG        0x00U
#define BMI088_GYRO_ID_VALUE      0x0FU
#define BMI088_GYRO_DATA_REG      0x02U
#define BMI088_GYRO_RANGE_REG     0x0FU
#define BMI088_GYRO_RANGE_2000DPS 0x00U
#define BMI088_I2C_TIMEOUT_MS     3U

static HAL_StatusTypeDef BMI088_FindDevice(I2C_HandleTypeDef *i2c,
                                            uint8_t address_a,
                                            uint8_t address_b,
                                            uint8_t id_register,
                                            uint8_t expected_id,
                                            uint8_t *found_address,
                                            uint8_t *found_id)
{
  const uint8_t addresses[2] = {address_a, address_b};
  uint8_t index;
  uint8_t id;

  for (index = 0U; index < 2U; ++index)
  {
    if (HAL_I2C_Mem_Read(i2c, (uint16_t)(addresses[index] << 1U),
                         id_register, I2C_MEMADD_SIZE_8BIT, &id, 1U,
                         BMI088_I2C_TIMEOUT_MS) == HAL_OK && id == expected_id)
    {
      *found_address = addresses[index];
      *found_id = id;
      return HAL_OK;
    }
  }
  return HAL_ERROR;
}

void BMI088_Init(I2C_HandleTypeDef *i2c, Bmi088_Data_t *data)
{
  uint8_t enable = BMI088_ACCEL_ENABLE;
  uint8_t accel_range = BMI088_ACCEL_RANGE_6G;
  uint8_t gyro_range = BMI088_GYRO_RANGE_2000DPS;

  memset(data, 0, sizeof(*data));
  (void)BMI088_FindDevice(i2c, 0x18U, 0x19U,
                          BMI088_ACCEL_ID_REG, BMI088_ACCEL_ID_VALUE,
                          &data->accel_address, &data->accel_id);
  (void)BMI088_FindDevice(i2c, 0x68U, 0x69U,
                          BMI088_GYRO_ID_REG, BMI088_GYRO_ID_VALUE,
                          &data->gyro_address, &data->gyro_id);

  data->accel_present = (data->accel_id == BMI088_ACCEL_ID_VALUE) ? 1U : 0U;
  data->gyro_present = (data->gyro_id == BMI088_GYRO_ID_VALUE) ? 1U : 0U;

  if (data->accel_present != 0U)
  {
    HAL_Delay(1U);
    if (HAL_I2C_Mem_Write(i2c, (uint16_t)(data->accel_address << 1U),
                          BMI088_ACCEL_PWR_CTRL, I2C_MEMADD_SIZE_8BIT,
                          &enable, 1U, BMI088_I2C_TIMEOUT_MS) != HAL_OK)
    {
      data->accel_present = 0U;
      ++data->accel_errors;
    }
    else
    {
      HAL_Delay(1U);
      if (HAL_I2C_Mem_Write(i2c, (uint16_t)(data->accel_address << 1U),
                            BMI088_ACCEL_RANGE_REG, I2C_MEMADD_SIZE_8BIT,
                            &accel_range, 1U, BMI088_I2C_TIMEOUT_MS) != HAL_OK)
      {
        data->accel_present = 0U;
        ++data->accel_errors;
      }
    }
  }

  if (data->gyro_present != 0U &&
      HAL_I2C_Mem_Write(i2c, (uint16_t)(data->gyro_address << 1U),
                        BMI088_GYRO_RANGE_REG, I2C_MEMADD_SIZE_8BIT,
                        &gyro_range, 1U, BMI088_I2C_TIMEOUT_MS) != HAL_OK)
  {
    data->gyro_present = 0U;
    ++data->gyro_errors;
  }
}

static int16_t BMI088_ToInt16(const uint8_t *bytes)
{
  return (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8U));
}

void BMI088_Read(I2C_HandleTypeDef *i2c, Bmi088_Data_t *data)
{
  uint8_t bytes[6];
  uint8_t axis;

  if (data->accel_present != 0U)
  {
    if (HAL_I2C_Mem_Read(i2c, (uint16_t)(data->accel_address << 1U),
                         BMI088_ACCEL_DATA_REG, I2C_MEMADD_SIZE_8BIT,
                         bytes, sizeof(bytes), BMI088_I2C_TIMEOUT_MS) == HAL_OK)
    {
      for (axis = 0U; axis < 3U; ++axis)
      {
        data->accel_raw[axis] = BMI088_ToInt16(&bytes[axis * 2U]);
      }
    }
    else if (data->accel_errors < 65535U)
    {
      ++data->accel_errors;
    }
  }

  if (data->gyro_present != 0U)
  {
    if (HAL_I2C_Mem_Read(i2c, (uint16_t)(data->gyro_address << 1U),
                         BMI088_GYRO_DATA_REG, I2C_MEMADD_SIZE_8BIT,
                         bytes, sizeof(bytes), BMI088_I2C_TIMEOUT_MS) == HAL_OK)
    {
      for (axis = 0U; axis < 3U; ++axis)
      {
        data->gyro_raw[axis] = BMI088_ToInt16(&bytes[axis * 2U]);
      }
    }
    else if (data->gyro_errors < 65535U)
    {
      ++data->gyro_errors;
    }
  }
}
