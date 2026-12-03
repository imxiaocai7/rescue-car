/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "tim.h"
#include "usb_device.h"
#include "usart.h"
#include "i2c.h"
#include "bmi088.h"
#include "quaternion_ekf.h"
#include "wheel_odometry.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Set to -1 if forward wheel rotation produces decreasing counts. */
#define ENCODER_LEFT_FORWARD_SIGN 1
#define ENCODER_RIGHT_FORWARD_SIGN 1
#define ODOMETRY_IMU_TIMEOUT_MS 100U
#define MOTION_RX_CAPACITY 128U
#define TOF_RX_CAPACITY 128U
#define TOF_LINE_CAPACITY 24U
#define TOF_HEX_CAPACITY (TOF_LINE_CAPACITY * 2U)
#define TOF_DATA_TIMEOUT_MS 500U

typedef struct
{
  int32_t report_delta_left;
  int32_t report_delta_right;
  int32_t total_left;
  int32_t total_right;
  int16_t command_left;
  int16_t command_right;
  uint8_t manual_active;
  uint32_t last_manual_command;
} Motion_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static uint8_t diagnostic_pending;
static uint32_t uart_valid_commands;
static uint32_t uart_rejected_lines;
static uint32_t uart_rx_faults;
static uint8_t motion_rx_buffer[MOTION_RX_CAPACITY];
static volatile uint16_t motion_rx_head;
static volatile uint16_t motion_rx_tail;
static volatile uint8_t motion_rx_fault;
static uint8_t tof_rx_buffer[TOF_RX_CAPACITY];
static volatile uint16_t tof_rx_head;
static volatile uint16_t tof_rx_tail;
static volatile uint8_t tof_rx_fault;
static volatile uint16_t tof_distance_mm;
static volatile uint8_t tof_confidence;
static volatile uint8_t tof_data_valid;
static volatile uint32_t tof_last_update_ms;
static volatile uint16_t tof_rx_byte_count;
static volatile uint16_t tof_line_count;
static volatile uint16_t tof_valid_frame_count;
static volatile uint16_t tof_invalid_frame_count;
static volatile uint16_t tof_uart_error_count;
static char tof_last_invalid_hex[TOF_HEX_CAPACITY] = "none";
static uint8_t tof2_rx_buffer[TOF_RX_CAPACITY];
static volatile uint16_t tof2_rx_head;
static volatile uint16_t tof2_rx_tail;
static volatile uint8_t tof2_rx_fault;
static volatile uint16_t tof2_distance_mm;
static volatile uint8_t tof2_confidence;
static volatile uint8_t tof2_data_valid;
static volatile uint32_t tof2_last_update_ms;
static volatile uint16_t tof2_rx_byte_count;
static volatile uint16_t tof2_line_count;
static volatile uint16_t tof2_valid_frame_count;
static volatile uint16_t tof2_invalid_frame_count;
static volatile uint16_t tof2_uart_error_count;
static char tof2_last_invalid_hex[TOF_HEX_CAPACITY] = "none";

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for InitTask */
osThreadId_t InitTaskHandle;
const osThreadAttr_t InitTask_attributes = {
  .name = "InitTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void Motor_ApplyCommand(Motion_t *motion, int16_t left, int16_t right);
static void Chassis_ApplyCommand(Motion_t *motion, int16_t throttle, int16_t steering);
/* Positive throttle means forward. Positive steering means left. */
static void Chassis_ApplyCommand(Motion_t *motion, int16_t throttle, int16_t steering)
{
  int16_t left = (int16_t)(-throttle + steering);
  int16_t right = (int16_t)(-throttle - steering);
  int16_t peak = (int16_t)(abs(left) > abs(right) ? abs(left) : abs(right));

  if (peak > 1000)
  {
    left = (int16_t)((int32_t)left * 1000 / peak);
    right = (int16_t)((int32_t)right * 1000 / peak);
  }
  Motor_ApplyCommand(motion, left, right);
}

static void ProcessControlLine(Motion_t *motion, char *line, uint8_t via_uart,
                               uint32_t *next_report);
static int32_t Encoder_RpmX100(int32_t counts, uint32_t elapsed_ms);
static int MotionUart_ReadByte(uint8_t *byte);
static int TofUart_ReadByte(uint8_t *byte);
static void Tof_ProcessLine(char *line);
static int Tof2Uart_ReadByte(uint8_t *byte);
static void Tof2_ProcessLine(char *line);
static void Tof_IncrementCounter(volatile uint16_t *counter);
static void Tof_StoreInvalidLine(const char *line);
static void Tof_StoreInvalidLineTo(char *destination, const char *line);
static void SendDiagnostic(const Motion_t *motion, uint32_t now);

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Init_Task(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of InitTask */
  InitTaskHandle = osThreadNew(Init_Task, NULL, &InitTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  char line[48];
  char uart_line[48];
  char tof_line[TOF_LINE_CAPACITY];
  char tof2_line[TOF_LINE_CAPACITY];
  uint8_t line_length = 0U;
  uint8_t uart_line_length = 0U;
  uint8_t uart_discard_line = 0U;
  uint8_t tof_line_length = 0U;
  uint8_t tof_discard_line = 0U;
  uint8_t tof2_line_length = 0U;
  uint8_t tof2_discard_line = 0U;
  int uart_result;
  int tof_result;
  int tof2_result;
  uint8_t rx_byte;
  uint8_t uart_rx_byte;
  uint8_t tof_rx_byte;
  uint8_t tof2_rx_byte;
  Motion_t motion = {0};
  /* Physical wheel assignment verified by turning each wheel individually. */
  TIM_HandleTypeDef *const left_encoder = &htim4;
  TIM_HandleTypeDef *const right_encoder = &htim1;
  uint16_t previous_left = (uint16_t)__HAL_TIM_GET_COUNTER(left_encoder);
  uint16_t previous_right = (uint16_t)__HAL_TIM_GET_COUNTER(right_encoder);
  uint32_t now = osKernelGetTickCount();
  uint32_t next_report = now + 100U;
  uint32_t last_report = now;
  uint32_t next_encoder_sample = now;
  uint32_t next_bmi_sample = now;
  Bmi088_Data_t bmi088_data = {0};
  static QuaternionEkf_t attitude_ekf;
  WheelOdometry_t odometry;
  uint32_t last_attitude_sample = now;
  uint8_t attitude_has_sample = 0U;
  static char report[512];
  static char remote_report[256];

  BMI088_Init(&hi2c1, &bmi088_data);
  QuaternionEKF_Init(&attitude_ekf);
  WheelOdometry_Init(&odometry);
  Motor_ApplyCommand(&motion, 0, 0);
  HAL_NVIC_SetPriority(USART2_IRQn, 6U, 0U);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_ERR);
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
  HAL_NVIC_SetPriority(USART3_IRQn, 6U, 0U);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  __HAL_UART_ENABLE_IT(&huart3, UART_IT_ERR);
  __HAL_UART_ENABLE_IT(&huart3, UART_IT_RXNE);
  HAL_NVIC_SetPriority(UART4_IRQn, 6U, 0U);
  HAL_NVIC_EnableIRQ(UART4_IRQn);
  __HAL_UART_ENABLE_IT(&huart4, UART_IT_ERR);
  __HAL_UART_ENABLE_IT(&huart4, UART_IT_RXNE);

  for(;;)
  {
    while (MotorUsb_ReadByte(&rx_byte) != 0U)
    {
      if (rx_byte == '\n' || rx_byte == '\r')
      {
        if (line_length > 0U)
        {
          line[line_length] = '\0';
          ProcessControlLine(&motion, line, 0U, &next_report);
          line_length = 0U;
        }
      }
      else if (line_length < sizeof(line) - 1U)
      {
        line[line_length++] = (char)rx_byte;
      }
      else
      {
        line_length = 0U;
        (void)CDC_Transmit_FS((uint8_t *)"E,LONG\r\n", 8U);
      }
    }

    while ((uart_result = MotionUart_ReadByte(&uart_rx_byte)) != 0)
    {
      if (uart_result < 0)
      {
        ++uart_rx_faults;
        uart_line_length = 0U;
        uart_discard_line = 1U;
        continue;
      }
      if (uart_rx_byte == '\n' || uart_rx_byte == '\r')
      {
        if (uart_discard_line == 0U && uart_line_length > 0U)
        {
          uart_line[uart_line_length] = '\0';
          ProcessControlLine(&motion, uart_line, 1U, &next_report);
        }
        uart_line_length = 0U;
        uart_discard_line = 0U;
      }
      else if (uart_discard_line != 0U)
      {
        continue;
      }
      else if (uart_line_length < sizeof(uart_line) - 1U)
      {
        uart_line[uart_line_length++] = (char)uart_rx_byte;
      }
      else
      {
        uart_line_length = 0U;
        uart_discard_line = 1U;
        ++uart_rejected_lines;
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)"E,LONG\r\n", 8U, 5U);
      }
    }

    while ((tof_result = TofUart_ReadByte(&tof_rx_byte)) != 0)
    {
      if (tof_result < 0)
      {
        tof_line_length = 0U;
        tof_discard_line = 1U;
        continue;
      }
      if (tof_rx_byte == '\n')
      {
        Tof_IncrementCounter(&tof_line_count);
        if (tof_discard_line == 0U && tof_line_length > 0U)
        {
          tof_line[tof_line_length] = '\0';
          Tof_ProcessLine(tof_line);
        }
        else if (tof_discard_line != 0U)
        {
          Tof_IncrementCounter(&tof_invalid_frame_count);
          Tof_StoreInvalidLine("LINE_DROPPED");
        }
        tof_line_length = 0U;
        tof_discard_line = 0U;
      }
      else if (tof_rx_byte == '\r')
      {
        continue;
      }
      else if (tof_discard_line == 0U && tof_line_length < sizeof(tof_line) - 1U)
      {
        tof_line[tof_line_length++] = (char)tof_rx_byte;
      }
      else
      {
        tof_line_length = 0U;
        tof_discard_line = 1U;
      }
    }

    while ((tof2_result = Tof2Uart_ReadByte(&tof2_rx_byte)) != 0)
    {
      if (tof2_result < 0)
      {
        tof2_line_length = 0U;
        tof2_discard_line = 1U;
        continue;
      }
      if (tof2_rx_byte == '\n')
      {
        Tof_IncrementCounter(&tof2_line_count);
        if (tof2_discard_line == 0U && tof2_line_length > 0U)
        {
          tof2_line[tof2_line_length] = '\0';
          Tof2_ProcessLine(tof2_line);
        }
        else if (tof2_discard_line != 0U)
        {
          Tof_IncrementCounter(&tof2_invalid_frame_count);
          Tof_StoreInvalidLineTo(tof2_last_invalid_hex, "LINE_DROPPED");
        }
        tof2_line_length = 0U;
        tof2_discard_line = 0U;
      }
      else if (tof2_rx_byte == '\r')
      {
        continue;
      }
      else if (tof2_discard_line == 0U && tof2_line_length < sizeof(tof2_line) - 1U)
      {
        tof2_line[tof2_line_length++] = (char)tof2_rx_byte;
      }
      else
      {
        tof2_line_length = 0U;
        tof2_discard_line = 1U;
      }
    }

    now = osKernelGetTickCount();
    if ((int32_t)(now - next_bmi_sample) >= 0)
    {
      uint16_t accel_errors_before = bmi088_data.accel_errors;
      uint16_t gyro_errors_before = bmi088_data.gyro_errors;
      BMI088_Read(&hi2c1, &bmi088_data);
      if (bmi088_data.accel_present != 0U && bmi088_data.gyro_present != 0U &&
          bmi088_data.accel_errors == accel_errors_before &&
          bmi088_data.gyro_errors == gyro_errors_before)
      {
        if (attitude_has_sample == 0U)
        {
          last_attitude_sample = now;
          attitude_has_sample = 1U;
        }
        else
        {
          float attitude_dt = (float)(uint32_t)(now - last_attitude_sample) * 0.001f;
          last_attitude_sample = now;
          QuaternionEKF_Update(&attitude_ekf,
              (float)bmi088_data.gyro_raw[0] * (0.01745329252f / 16.384f),
              (float)bmi088_data.gyro_raw[1] * (0.01745329252f / 16.384f),
              (float)bmi088_data.gyro_raw[2] * (0.01745329252f / 16.384f),
              (float)bmi088_data.accel_raw[0] * (9.80665f / 5460.0f),
              (float)bmi088_data.accel_raw[1] * (9.80665f / 5460.0f),
              (float)bmi088_data.accel_raw[2] * (9.80665f / 5460.0f),
              attitude_dt);
        }
      }
      next_bmi_sample = now + 10U;
    }

    if (motion.manual_active != 0U &&
        (uint32_t)(now - motion.last_manual_command) >= 1000U)
    {
      motion.manual_active = 0U;
      Motor_ApplyCommand(&motion, 0, 0);
    }

    if ((uint32_t)(now - next_encoder_sample) >= 10U)
    {
      uint16_t current_left = (uint16_t)__HAL_TIM_GET_COUNTER(left_encoder);
      uint16_t current_right = (uint16_t)__HAL_TIM_GET_COUNTER(right_encoder);
      int32_t delta_left = ENCODER_LEFT_FORWARD_SIGN * (int16_t)(uint16_t)(current_left - previous_left);
      int32_t delta_right = ENCODER_RIGHT_FORWARD_SIGN * (int16_t)(uint16_t)(current_right - previous_right);

      previous_left = current_left;
      previous_right = current_right;
      next_encoder_sample = now;
      motion.total_left += delta_left;
      motion.total_right += delta_right;
      motion.report_delta_left += delta_left;
      motion.report_delta_right += delta_right;
      WheelOdometry_Update(&odometry, delta_left, delta_right,
          attitude_ekf.yaw_deg, attitude_ekf.update_count > 0U &&
          (uint32_t)(now - last_attitude_sample) <= ODOMETRY_IMU_TIMEOUT_MS);
    }

    if (diagnostic_pending != 0U)
    {
      SendDiagnostic(&motion, now);
    }

    if ((int32_t)(now - next_report) >= 0)
    {
      uint32_t report_period = now - last_report;
      int32_t reported_tof_mm = -1;
      int32_t reported_tof_confidence = -1;
      int32_t reported_tof2_mm = -1;
      int32_t reported_tof2_confidence = -1;
      int length;
      int remote_length;

      if (report_period == 0U)
      {
        report_period = 1U;
      }
      if (tof_data_valid != 0U &&
          (uint32_t)(now - tof_last_update_ms) <= TOF_DATA_TIMEOUT_MS)
      {
        reported_tof_mm = (int32_t)tof_distance_mm;
        reported_tof_confidence = (int32_t)tof_confidence;
      }
      if (tof2_data_valid != 0U &&
          (uint32_t)(now - tof2_last_update_ms) <= TOF_DATA_TIMEOUT_MS)
      {
        reported_tof2_mm = (int32_t)tof2_distance_mm;
        reported_tof2_confidence = (int32_t)tof2_confidence;
      }
      length = snprintf(report, sizeof(report),
          "T,%lu,%ld,%ld,%ld,%ld,%d,%d,TOF=%ldmm,CONF=%ld,TOF2=%ldmm,CONF2=%ld,D1=%u/%u/%u/%u/%u,BAD1=%s,D2=%u/%u/%u/%u/%u,BAD2=%s,BMI=%u/%u,ACC=%d/%d/%d,GYR=%d/%d/%d,BE=%u/%u,ATT=%u/%ld/%ld/%ld,LOC=1/%ld/%ld/%ld\r\n",
          (unsigned long)now,
          (long)Encoder_RpmX100(motion.report_delta_left, report_period),
          (long)Encoder_RpmX100(motion.report_delta_right, report_period),
          (long)motion.total_left, (long)motion.total_right,
          (int)motion.command_left, (int)motion.command_right,
          (long)reported_tof_mm, (long)reported_tof_confidence,
          (long)reported_tof2_mm, (long)reported_tof2_confidence,
          (unsigned int)tof_rx_byte_count, (unsigned int)tof_line_count,
          (unsigned int)tof_valid_frame_count, (unsigned int)tof_invalid_frame_count,
          (unsigned int)tof_uart_error_count, tof_last_invalid_hex,
          (unsigned int)tof2_rx_byte_count, (unsigned int)tof2_line_count,
          (unsigned int)tof2_valid_frame_count, (unsigned int)tof2_invalid_frame_count,
          (unsigned int)tof2_uart_error_count, tof2_last_invalid_hex,
          (unsigned int)bmi088_data.accel_present,
          (unsigned int)bmi088_data.gyro_present,
          (int)bmi088_data.accel_raw[0], (int)bmi088_data.accel_raw[1],
          (int)bmi088_data.accel_raw[2], (int)bmi088_data.gyro_raw[0],
          (int)bmi088_data.gyro_raw[1], (int)bmi088_data.gyro_raw[2],
          (unsigned int)bmi088_data.accel_errors,
          (unsigned int)bmi088_data.gyro_errors,
          (unsigned int)(attitude_ekf.update_count > 0U),
          (long)(attitude_ekf.roll_deg * 100.0f),
          (long)(attitude_ekf.pitch_deg * 100.0f),
          (long)(attitude_ekf.yaw_deg * 100.0f),
          (long)odometry.x_mm, (long)odometry.y_mm,
          (long)(odometry.yaw_deg * 100.0f));
      remote_length = snprintf(remote_report, sizeof(remote_report),
          "T,%lu,%ld,%ld,%ld,%ld,%d,%d,TOF=%ldmm,CONF=%ld,TOF2=%ldmm,CONF2=%ld,BMI=%u/%u,ACC=%d/%d/%d,GYR=%d/%d/%d,BE=%u/%u,ATT=%u/%ld/%ld/%ld,LOC=1/%ld/%ld/%ld\r\n",
          (unsigned long)now,
          (long)Encoder_RpmX100(motion.report_delta_left, report_period),
          (long)Encoder_RpmX100(motion.report_delta_right, report_period),
          (long)motion.total_left, (long)motion.total_right,
          (int)motion.command_left, (int)motion.command_right,
          (long)reported_tof_mm, (long)reported_tof_confidence,
          (long)reported_tof2_mm, (long)reported_tof2_confidence,
          (unsigned int)bmi088_data.accel_present,
          (unsigned int)bmi088_data.gyro_present,
          (int)bmi088_data.accel_raw[0], (int)bmi088_data.accel_raw[1],
          (int)bmi088_data.accel_raw[2], (int)bmi088_data.gyro_raw[0],
          (int)bmi088_data.gyro_raw[1], (int)bmi088_data.gyro_raw[2],
          (unsigned int)bmi088_data.accel_errors,
          (unsigned int)bmi088_data.gyro_errors,
          (unsigned int)(attitude_ekf.update_count > 0U),
          (long)(attitude_ekf.roll_deg * 100.0f),
          (long)(attitude_ekf.pitch_deg * 100.0f),
          (long)(attitude_ekf.yaw_deg * 100.0f),
          (long)odometry.x_mm, (long)odometry.y_mm,
          (long)(odometry.yaw_deg * 100.0f));
      if (length > 0 && length < (int)sizeof(report))
      {
        (void)CDC_Transmit_FS((uint8_t *)report, (uint16_t)length);
      }
      if (remote_length > 0 && remote_length < (int)sizeof(remote_report))
      {
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)remote_report,
                                (uint16_t)remote_length, 30U);
      }
      motion.report_delta_left = 0;
      motion.report_delta_right = 0;
      last_report = now;
      next_report = now + 100U;
    }
    osDelay(1U);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Init_Task */
/**
* @brief Function implementing the InitTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Init_Task */
__weak void Init_Task(void *argument)
{
  /* USER CODE BEGIN Init_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Init_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void SendDiagnostic(const Motion_t *motion, uint32_t now)
{
  static char message[512];
  int length = snprintf(message, sizeof(message),
      "D,ver=4,ms=%lu,cmd=%d/%d,active=%u,uart_ok=%lu,uart_bad=%lu,uart_loss=%lu,"
      "arr=%lu,ccr1=%lu,ccr2=%lu,ccer=%lX,ccmr1=%lX,cr1=%lX,"
      "pc6_mode=%lu,pb5_mode=%lu,pc6_in=%lu,pb5_in=%lu,pb11_12=%lX,pd7_in=%lu,pd6_in=%lu,"
      "pb5_odr=%lu,pd7_odr=%lu,pd6_odr=%lu,"
      "tim1=%lu,tim4=%lu,enc_l=%ld,enc_r=%ld\r\n",
      (unsigned long)now, (int)motion->command_left, (int)motion->command_right,
      (unsigned int)motion->manual_active,
      (unsigned long)uart_valid_commands, (unsigned long)uart_rejected_lines,
      (unsigned long)uart_rx_faults, (unsigned long)TIM3->ARR,
      (unsigned long)TIM3->CCR1, (unsigned long)TIM3->CCR2,
      (unsigned long)TIM3->CCER, (unsigned long)TIM3->CCMR1, (unsigned long)TIM3->CR1,
      (unsigned long)((GPIOC->MODER >> 12U) & 3U),
      (unsigned long)((GPIOB->MODER >> 10U) & 3U),
      (unsigned long)((GPIOC->IDR >> 6U) & 1U),
      (unsigned long)((GPIOB->IDR >> 5U) & 1U),
      (unsigned long)((GPIOB->IDR >> 11U) & 3U),
      (unsigned long)((GPIOD->IDR >> 7U) & 1U),
      (unsigned long)((GPIOD->IDR >> 6U) & 1U),
      (unsigned long)((GPIOB->ODR >> 5U) & 1U),
      (unsigned long)((GPIOD->ODR >> 7U) & 1U),
      (unsigned long)((GPIOD->ODR >> 6U) & 1U),
      (unsigned long)TIM1->CNT, (unsigned long)TIM4->CNT,
      (long)motion->total_left, (long)motion->total_right);
  if (length <= 0 || length >= (int)sizeof(message) ||
      CDC_Transmit_FS((uint8_t *)message, (uint16_t)length) == USBD_OK)
  {
    diagnostic_pending = 0U;
  }
}

/* RX interrupts keep collecting bytes while the task sleeps or reports telemetry. */
void USART2_IRQHandler(void)
{
  uint32_t status = USART2->SR;
  uint32_t errors = status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE);
  if ((status & USART_SR_RXNE) != 0U || errors != 0U)
  {
    uint8_t byte = (uint8_t)USART2->DR; /* SR then DR clears receive errors. */
    uint16_t next = (uint16_t)((motion_rx_head + 1U) % MOTION_RX_CAPACITY);
    if (errors != 0U || next == motion_rx_tail)
    {
      motion_rx_fault = 1U;
    }
    else if (motion_rx_fault == 0U)
    {
      motion_rx_buffer[motion_rx_head] = byte;
      motion_rx_head = next;
    }
  }
}

/* TinyF sends one ASCII distance/confidence line per measurement. */
void USART3_IRQHandler(void)
{
  uint32_t status = USART3->SR;
  uint32_t errors = status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE);
  if ((status & USART_SR_RXNE) != 0U || errors != 0U)
  {
    uint8_t byte = (uint8_t)USART3->DR;
    uint16_t next = (uint16_t)((tof_rx_head + 1U) % TOF_RX_CAPACITY);
    if ((status & USART_SR_RXNE) != 0U)
    {
      Tof_IncrementCounter(&tof_rx_byte_count);
    }
    if (errors != 0U || next == tof_rx_tail)
    {
      tof_rx_fault = 1U;
      Tof_IncrementCounter(&tof_uart_error_count);
    }
    else if (tof_rx_fault == 0U)
    {
      tof_rx_buffer[tof_rx_head] = byte;
      tof_rx_head = next;
    }
  }
}

void UART4_IRQHandler(void)
{
  uint32_t status = UART4->SR;
  uint32_t errors = status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE);
  if ((status & USART_SR_RXNE) != 0U || errors != 0U)
  {
    uint8_t byte = (uint8_t)UART4->DR;
    uint16_t next = (uint16_t)((tof2_rx_head + 1U) % TOF_RX_CAPACITY);
    if ((status & USART_SR_RXNE) != 0U)
    {
      Tof_IncrementCounter(&tof2_rx_byte_count);
    }
    if (errors != 0U || next == tof2_rx_tail)
    {
      tof2_rx_fault = 1U;
      Tof_IncrementCounter(&tof2_uart_error_count);
    }
    else if (tof2_rx_fault == 0U)
    {
      tof2_rx_buffer[tof2_rx_head] = byte;
      tof2_rx_head = next;
    }
  }
}

/* Return -1 on data loss so the task can resynchronize at the next line ending. */
static int MotionUart_ReadByte(uint8_t *byte)
{
  int result = 0;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (motion_rx_fault != 0U)
  {
    motion_rx_tail = motion_rx_head;
    motion_rx_fault = 0U;
    result = -1;
  }
  else if (motion_rx_tail != motion_rx_head)
  {
    *byte = motion_rx_buffer[motion_rx_tail];
    motion_rx_tail = (uint16_t)((motion_rx_tail + 1U) % MOTION_RX_CAPACITY);
    result = 1;
  }
  __set_PRIMASK(primask);
  return result;
}

static int TofUart_ReadByte(uint8_t *byte)
{
  int result = 0;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (tof_rx_fault != 0U)
  {
    tof_rx_tail = tof_rx_head;
    tof_rx_fault = 0U;
    result = -1;
  }
  else if (tof_rx_tail != tof_rx_head)
  {
    *byte = tof_rx_buffer[tof_rx_tail];
    tof_rx_tail = (uint16_t)((tof_rx_tail + 1U) % TOF_RX_CAPACITY);
    result = 1;
  }
  __set_PRIMASK(primask);
  return result;
}

static int Tof2Uart_ReadByte(uint8_t *byte)
{
  int result = 0;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (tof2_rx_fault != 0U)
  {
    tof2_rx_tail = tof2_rx_head;
    tof2_rx_fault = 0U;
    result = -1;
  }
  else if (tof2_rx_tail != tof2_rx_head)
  {
    *byte = tof2_rx_buffer[tof2_rx_tail];
    tof2_rx_tail = (uint16_t)((tof2_rx_tail + 1U) % TOF_RX_CAPACITY);
    result = 1;
  }
  __set_PRIMASK(primask);
  return result;
}

static void Tof_ProcessLine(char *line)
{
  char *end;
  char *confidence_start;
  long distance = strtol(line, &end, 10);
  long confidence;

  if (end == line || *end != ',')
  {
    Tof_IncrementCounter(&tof_invalid_frame_count);
    Tof_StoreInvalidLine(line);
    return;
  }
  confidence_start = end + 1;
  confidence = strtol(confidence_start, &end, 10);
  if (end == confidence_start || *end != '\0' || distance < 20L || distance > 4500L ||
      confidence < 0L || confidence > 100L)
  {
    Tof_IncrementCounter(&tof_invalid_frame_count);
    Tof_StoreInvalidLine(line);
    return;
  }
  tof_distance_mm = (uint16_t)distance;
  tof_confidence = (uint8_t)confidence;
  tof_last_update_ms = osKernelGetTickCount();
  tof_data_valid = 1U;
  Tof_IncrementCounter(&tof_valid_frame_count);
}

static void Tof2_ProcessLine(char *line)
{
  char *end;
  char *confidence_start;
  long distance = strtol(line, &end, 10);
  long confidence;

  if (end == line || *end != ',')
  {
    Tof_IncrementCounter(&tof2_invalid_frame_count);
    Tof_StoreInvalidLineTo(tof2_last_invalid_hex, line);
    return;
  }
  confidence_start = end + 1;
  confidence = strtol(confidence_start, &end, 10);
  if (end == confidence_start || *end != '\0' || distance < 20L || distance > 4500L ||
      confidence < 0L || confidence > 100L)
  {
    Tof_IncrementCounter(&tof2_invalid_frame_count);
    Tof_StoreInvalidLineTo(tof2_last_invalid_hex, line);
    return;
  }
  tof2_distance_mm = (uint16_t)distance;
  tof2_confidence = (uint8_t)confidence;
  tof2_last_update_ms = osKernelGetTickCount();
  tof2_data_valid = 1U;
  Tof_IncrementCounter(&tof2_valid_frame_count);
}

static void Tof_IncrementCounter(volatile uint16_t *counter)
{
  if (*counter < 65535U)
  {
    ++(*counter);
  }
}

static void Tof_StoreInvalidLine(const char *line)
{
  Tof_StoreInvalidLineTo(tof_last_invalid_hex, line);
}

static void Tof_StoreInvalidLineTo(char *destination, const char *line)
{
  static const char hex_digits[] = "0123456789ABCDEF";
  uint16_t input_index = 0U;
  uint16_t output_index = 0U;

  while (input_index < (TOF_LINE_CAPACITY - 1U) && line[input_index] != '\0')
  {
    uint8_t value = (uint8_t)line[input_index++];
    destination[output_index++] = hex_digits[value >> 4U];
    destination[output_index++] = hex_digits[value & 0x0FU];
  }
  destination[output_index] = '\0';
}

static int32_t Encoder_RpmX100(int32_t counts, uint32_t elapsed_ms)
{
  int64_t numerator;
  int64_t denominator;

  if (elapsed_ms == 0U)
  {
    return 0;
  }
  numerator = (int64_t)counts * 6000000LL;
  denominator = (int64_t)ENCODER_COUNTS_PER_WHEEL_REV * (int64_t)elapsed_ms;
  return (int32_t)(numerator / denominator);
}

/* In stop mode, take the enable pin away from TIM3 and drive it low. */
static void Motor_SetEnable(GPIO_TypeDef *port, uint32_t pin_number, uint32_t channel, uint16_t duty)
{
  const uint32_t shift = 2U * pin_number;
  HAL_GPIO_WritePin(port, (uint16_t)(1U << pin_number), GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim3, channel,
      ((htim3.Init.Period + 1U) * duty) / 1000U);
  MODIFY_REG(port->MODER, 3U << shift,
             (duty == 0U ? 1U : 2U) << shift);
}

static void Motor_ApplyCommand(Motion_t *motion, int16_t left, int16_t right)
{
  uint16_t left_magnitude;
  uint16_t right_magnitude;

  if (left > 1000) left = 1000;
  if (left < -1000) left = -1000;
  if (right > 1000) right = 1000;
  if (right < -1000) right = -1000;

  motion->command_left = left;
  motion->command_right = right;

  HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin,
      left > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin,
      left < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_R_IN1_GPIO_Port, MOTOR_R_IN1_Pin,
      right > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_R_IN2_GPIO_Port, MOTOR_R_IN2_Pin,
      right < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);

  left_magnitude = (uint16_t)(left < 0 ? -left : left);
  right_magnitude = (uint16_t)(right < 0 ? -right : right);
  Motor_SetEnable(MOTOR_L_PWM_GPIO_Port, 5U, TIM_CHANNEL_2, left_magnitude);
  Motor_SetEnable(MOTOR_R_PWM_GPIO_Port, 6U, TIM_CHANNEL_1, right_magnitude);
}

static void ProcessControlLine(Motion_t *motion, char *line, uint8_t via_uart,
                               uint32_t *next_report)
{
  const char *reply = "E,CMD\r\n";
  uint16_t reply_length = 7U;
  if (via_uart == 0U && line[0] == 'D' && line[1] == '\0')
  {
    diagnostic_pending = 1U;
    return;
  }
  if (line[0] == 'C' && line[1] == ',')
  {
    char *end;
    long throttle = strtol(&line[2], &end, 10);
    if (end != &line[2] && *end == ',')
    {
      char *steering_start = end + 1;
      long steering = strtol(steering_start, &end, 10);
      if (end != steering_start && *end == '\0')
      {
        if (throttle >= -1000L && throttle <= 1000L &&
            steering >= -1000L && steering <= 1000L)
        {
          motion->manual_active = 1U;
          motion->last_manual_command = osKernelGetTickCount();
          Chassis_ApplyCommand(motion, (int16_t)throttle, (int16_t)steering);
          if (via_uart != 0U) ++uart_valid_commands;
          reply = "A,OK\r\n";
          reply_length = 6U;
        }
        else
        {
          reply = "E,RANGE\r\n";
          reply_length = 9U;
        }
      }
    }
  }
  else if (line[0] == 'M' && line[1] == ',')
  {
    char *end;
    long left = strtol(&line[2], &end, 10);
    if (end != &line[2] && *end == ',')
    {
      char *right_start = end + 1;
      long right = strtol(right_start, &end, 10);
      if (end != right_start && *end == '\0')
      {
        if (left >= -1000L && left <= 1000L && right >= -1000L && right <= 1000L)
        {
          motion->manual_active = 1U;
          motion->last_manual_command = osKernelGetTickCount();
          Motor_ApplyCommand(motion, (int16_t)left, (int16_t)right);
          if (via_uart != 0U)
          {
            ++uart_valid_commands;
          }
          reply = "A,OK\r\n";
          reply_length = 6U;
        }
        else
        {
          reply = "E,RANGE\r\n";
          reply_length = 9U;
        }
      }
    }
  }
  else if (line[0] == 'S' && line[1] == ',')
  {
    char *end;
    long channel = strtol(&line[2], &end, 10);
    if (end != &line[2] && *end == ',')
    {
      char *angle_start = end + 1;
      long angle = strtol(angle_start, &end, 10);
      if (end != angle_start && *end == '\0')
      {
        if (Servo_SetAngle(channel, angle) != 0U)
        {
          reply = "A,OK\r\n";
          reply_length = 6U;
        }
        else
        {
          reply = "E,RANGE\r\n";
          reply_length = 9U;
        }
      }
    }
  }
  else if (line[0] == 'Q' && line[1] == '\0')
  {
    *next_report = osKernelGetTickCount();
    reply = "A,OK\r\n";
    reply_length = 6U;
  }

  if (via_uart != 0U)
  {
    if (reply[0] == 'E')
    {
      ++uart_rejected_lines;
    }
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)reply, reply_length, 5U);
  }
  else
  {
    (void)CDC_Transmit_FS((uint8_t *)reply, reply_length);
  }
}

/* USER CODE END Application */

