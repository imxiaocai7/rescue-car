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
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define ENCODER_COUNTS_PER_WHEEL_REV 1560U
#define WHEEL_DIAMETER_MM            70U
#define WHEEL_TRACK_MM               150U
#define AUTO_TURN_90_COUNTS \
  ((ENCODER_COUNTS_PER_WHEEL_REV * WHEEL_TRACK_MM + (2U * WHEEL_DIAMETER_MM)) / \
   (4U * WHEEL_DIAMETER_MM))

#define AUTO_START_DELAY_MS           10000U
#define AUTO_STRAIGHT_DURATION_MS     1000U
#define AUTO_TURN_TIMEOUT_MS          5000U
#define AUTO_UPDATE_PERIOD_MS         10U
#define AUTO_SPEED_WINDOW_MS          100U
#define AUTO_MEDIUM_DUTY              900
#define AUTO_LOW_DUTY                 800
#define AUTO_FULL_DUTY                1000
#define AUTO_TURN_DUTY                800
#define AUTO_MIN_RUNNING_DUTY         700
#define STRAIGHT_CORRECTION_LIMIT     300L
#define STRAIGHT_KP_NUM               8L
#define STRAIGHT_KI_DIV               250L
#define STRAIGHT_I_LIMIT              25000L

typedef enum
{
  AUTO_STATE_WAIT = 0,
  AUTO_STATE_STRAIGHT_MEDIUM,
  AUTO_STATE_TURN_RIGHT,
  AUTO_STATE_STRAIGHT_LOW,
  AUTO_STATE_TURN_LEFT,
  AUTO_STATE_STRAIGHT_FULL,
  AUTO_STATE_DONE,
  AUTO_STATE_MANUAL
} AutoState_t;

typedef struct
{
  AutoState_t state;
  uint32_t state_started;
  uint32_t last_speed_sample;
  uint32_t turn_left_count;
  uint32_t turn_right_count;
  uint32_t speed_left_count;
  uint32_t speed_right_count;
  int32_t speed_integral;
  int32_t report_delta_left;
  int32_t report_delta_right;
  int32_t total_left;
  int32_t total_right;
  int16_t command_left;
  int16_t command_right;
  uint8_t manual_active;
  uint32_t last_manual_command;
} AutoMotion_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,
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
static void Motor_ApplyCommand(AutoMotion_t *motion, int16_t left, int16_t right);
static void ProcessControlLine(AutoMotion_t *motion, char *line, uint8_t via_uart,
                               uint32_t *next_report);
static void AutoMotion_Enter(AutoMotion_t *motion, AutoState_t state, uint32_t now);
static void AutoMotion_Update(AutoMotion_t *motion, uint32_t now,
                              int16_t delta_left, int16_t delta_right);
static uint16_t Encoder_AbsDelta(int16_t delta);
static int32_t Encoder_RpmX100(int32_t counts, uint32_t elapsed_ms);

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
  uint8_t line_length = 0U;
  uint8_t uart_line_length = 0U;
  uint8_t rx_byte;
  uint8_t uart_rx_byte;
  AutoMotion_t motion = {AUTO_STATE_WAIT};
  uint16_t previous_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  uint16_t previous_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  uint32_t now = osKernelGetTickCount();
  uint32_t next_report = now + 100U;
  uint32_t last_report = now;
  uint32_t next_motion_update = now;
  static char report[112];

  motion.state = AUTO_STATE_WAIT;
  motion.state_started = now;
  motion.last_speed_sample = now;
  Motor_ApplyCommand(&motion, 0, 0);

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

    while (HAL_UART_Receive(&huart2, &uart_rx_byte, 1U, 0U) == HAL_OK)
    {
      if (uart_rx_byte == '\n' || uart_rx_byte == '\r')
      {
        if (uart_line_length > 0U)
        {
          uart_line[uart_line_length] = '\0';
          ProcessControlLine(&motion, uart_line, 1U, &next_report);
          uart_line_length = 0U;
        }
      }
      else if (uart_line_length < sizeof(uart_line) - 1U)
      {
        uart_line[uart_line_length++] = (char)uart_rx_byte;
      }
      else
      {
        uart_line_length = 0U;
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)"E,LONG\r\n", 8U, 5U);
      }
    }

    now = osKernelGetTickCount();
    if (motion.manual_active != 0U &&
        (uint32_t)(now - motion.last_manual_command) >= 1000U)
    {
      motion.manual_active = 0U;
      Motor_ApplyCommand(&motion, 0, 0);
    }

    if ((uint32_t)(now - next_motion_update) >= AUTO_UPDATE_PERIOD_MS)
    {
      uint16_t current_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
      uint16_t current_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
      int16_t delta_left = (int16_t)(uint16_t)(current_left - previous_left);
      int16_t delta_right = (int16_t)(uint16_t)(current_right - previous_right);

      previous_left = current_left;
      previous_right = current_right;
      next_motion_update = now;
      AutoMotion_Update(&motion, now, delta_left, delta_right);
    }

    if ((int32_t)(now - next_report) >= 0)
    {
      uint32_t report_period = now - last_report;
      int length;

      if (report_period == 0U)
      {
        report_period = 1U;
      }
      length = snprintf(report, sizeof(report), "T,%lu,%ld,%ld,%ld,%ld,%d,%d\r\n",
          (unsigned long)now,
          (long)Encoder_RpmX100(motion.report_delta_left, report_period),
          (long)Encoder_RpmX100(motion.report_delta_right, report_period),
          (long)motion.total_left, (long)motion.total_right,
          (int)motion.command_left, (int)motion.command_right);
      if (length > 0 && length < (int)sizeof(report))
      {
        (void)CDC_Transmit_FS((uint8_t *)report, (uint16_t)length);
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)report, (uint16_t)length, 10U);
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
static uint16_t Encoder_AbsDelta(int16_t delta)
{
  return (delta < 0) ? (uint16_t)(-(int32_t)delta) : (uint16_t)delta;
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

static void Motor_ApplyCommand(AutoMotion_t *motion, int16_t left, int16_t right)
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
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)left_magnitude * 84U / 10U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, (uint32_t)right_magnitude * 84U / 10U);
}

static void ProcessControlLine(AutoMotion_t *motion, char *line, uint8_t via_uart,
                               uint32_t *next_report)
{
  const char *reply = "E,CMD\r\n";
  uint16_t reply_length = 7U;
  if (line[0] == 'M' && line[1] == ',')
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
          motion->state = AUTO_STATE_MANUAL;
          motion->manual_active = 1U;
          motion->last_manual_command = osKernelGetTickCount();
          motion->speed_integral = 0;
          Motor_ApplyCommand(motion, (int16_t)left, (int16_t)right);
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
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)reply, reply_length, 5U);
  }
  else
  {
    (void)CDC_Transmit_FS((uint8_t *)reply, reply_length);
  }
}

static void AutoMotion_Enter(AutoMotion_t *motion, AutoState_t state, uint32_t now)
{
  motion->state = state;
  motion->state_started = now;
  motion->last_speed_sample = now;
  motion->turn_left_count = 0U;
  motion->turn_right_count = 0U;
  motion->speed_left_count = 0U;
  motion->speed_right_count = 0U;
  motion->speed_integral = 0;

  switch (state)
  {
    case AUTO_STATE_STRAIGHT_MEDIUM:
      Motor_ApplyCommand(motion, AUTO_MEDIUM_DUTY, AUTO_MEDIUM_DUTY);
      break;
    case AUTO_STATE_TURN_RIGHT:
      Motor_ApplyCommand(motion, AUTO_TURN_DUTY, -AUTO_TURN_DUTY);
      break;
    case AUTO_STATE_STRAIGHT_LOW:
      Motor_ApplyCommand(motion, AUTO_LOW_DUTY, AUTO_LOW_DUTY);
      break;
    case AUTO_STATE_TURN_LEFT:
      Motor_ApplyCommand(motion, -AUTO_TURN_DUTY, AUTO_TURN_DUTY);
      break;
    case AUTO_STATE_STRAIGHT_FULL:
      Motor_ApplyCommand(motion, AUTO_FULL_DUTY, AUTO_FULL_DUTY);
      break;
    case AUTO_STATE_WAIT:
    case AUTO_STATE_DONE:
    case AUTO_STATE_MANUAL:
    default:
      Motor_ApplyCommand(motion, 0, 0);
      break;
  }
}

static void AutoMotion_Update(AutoMotion_t *motion, uint32_t now,
                              int16_t delta_left, int16_t delta_right)
{
  uint32_t elapsed;

  motion->total_left += delta_left;
  motion->total_right += delta_right;
  motion->report_delta_left += delta_left;
  motion->report_delta_right += delta_right;

  elapsed = now - motion->state_started;
  if (motion->state == AUTO_STATE_WAIT)
  {
    if (elapsed >= AUTO_START_DELAY_MS)
    {
      AutoMotion_Enter(motion, AUTO_STATE_STRAIGHT_MEDIUM, now);
    }
    return;
  }

  if (motion->state == AUTO_STATE_STRAIGHT_MEDIUM ||
      motion->state == AUTO_STATE_STRAIGHT_LOW ||
      motion->state == AUTO_STATE_STRAIGHT_FULL)
  {
    int32_t left_rpm_x100;
    int32_t right_rpm_x100;
    int32_t speed_error;
    int32_t correction;
    int32_t correction_limit;
    int32_t base_duty;
    int32_t left_duty;
    int32_t right_duty;
    uint32_t speed_elapsed;

    motion->speed_left_count += Encoder_AbsDelta(delta_left);
    motion->speed_right_count += Encoder_AbsDelta(delta_right);

    if (elapsed >= AUTO_STRAIGHT_DURATION_MS)
    {
      if (motion->state == AUTO_STATE_STRAIGHT_MEDIUM)
      {
        AutoMotion_Enter(motion, AUTO_STATE_TURN_RIGHT, now);
      }
      else if (motion->state == AUTO_STATE_STRAIGHT_LOW)
      {
        AutoMotion_Enter(motion, AUTO_STATE_TURN_LEFT, now);
      }
      else
      {
        AutoMotion_Enter(motion, AUTO_STATE_DONE, now);
      }
      return;
    }

    speed_elapsed = now - motion->last_speed_sample;
    if (speed_elapsed >= AUTO_SPEED_WINDOW_MS)
    {
      left_rpm_x100 = Encoder_RpmX100((int32_t)motion->speed_left_count, speed_elapsed);
      right_rpm_x100 = Encoder_RpmX100((int32_t)motion->speed_right_count, speed_elapsed);
      speed_error = left_rpm_x100 - right_rpm_x100;

      motion->speed_integral += speed_error;
      if (motion->speed_integral > STRAIGHT_I_LIMIT)
      {
        motion->speed_integral = STRAIGHT_I_LIMIT;
      }
      else if (motion->speed_integral < -STRAIGHT_I_LIMIT)
      {
        motion->speed_integral = -STRAIGHT_I_LIMIT;
      }

      correction = (int32_t)(((int64_t)speed_error * STRAIGHT_KP_NUM) / 100LL) +
                   (motion->speed_integral / STRAIGHT_KI_DIV);
      if (correction > STRAIGHT_CORRECTION_LIMIT)
      {
        correction = STRAIGHT_CORRECTION_LIMIT;
      }
      else if (correction < -STRAIGHT_CORRECTION_LIMIT)
      {
        correction = -STRAIGHT_CORRECTION_LIMIT;
      }

      if (motion->state == AUTO_STATE_STRAIGHT_MEDIUM)
      {
        base_duty = AUTO_MEDIUM_DUTY;
      }
      else if (motion->state == AUTO_STATE_STRAIGHT_LOW)
      {
        base_duty = AUTO_LOW_DUTY;
      }
      else
      {
        base_duty = AUTO_FULL_DUTY;
      }

      /* Keep the faster side above the measured motor start threshold. */
      correction_limit = base_duty - AUTO_MIN_RUNNING_DUTY;

      left_duty = base_duty;
      right_duty = base_duty;
      if (correction > 0)
      {
        left_duty -= (correction > correction_limit) ? correction_limit : correction;
      }
      else if (correction < 0)
      {
        right_duty += (correction < -correction_limit) ? -correction_limit : correction;
      }
      Motor_ApplyCommand(motion, (int16_t)left_duty, (int16_t)right_duty);

      motion->speed_left_count = 0U;
      motion->speed_right_count = 0U;
      motion->last_speed_sample = now;
    }
    return;
  }

  if (motion->state == AUTO_STATE_TURN_RIGHT ||
      motion->state == AUTO_STATE_TURN_LEFT)
  {
    int16_t turn_left_duty;
    int16_t turn_right_duty;

    if (elapsed >= AUTO_TURN_TIMEOUT_MS)
    {
      static uint8_t timeout_message[] = "E,AUTO_TURN_TIMEOUT\r\n";
      (void)CDC_Transmit_FS(timeout_message, (uint16_t)(sizeof(timeout_message) - 1U));
      AutoMotion_Enter(motion, AUTO_STATE_DONE, now);
      return;
    }

    motion->turn_left_count += Encoder_AbsDelta(delta_left);
    motion->turn_right_count += Encoder_AbsDelta(delta_right);
    if (motion->turn_left_count >= AUTO_TURN_90_COUNTS &&
        motion->turn_right_count >= AUTO_TURN_90_COUNTS)
    {
      if (motion->state == AUTO_STATE_TURN_RIGHT)
      {
        AutoMotion_Enter(motion, AUTO_STATE_STRAIGHT_LOW, now);
      }
      else
      {
        AutoMotion_Enter(motion, AUTO_STATE_STRAIGHT_FULL, now);
      }
      return;
    }

    if (motion->state == AUTO_STATE_TURN_RIGHT)
    {
      turn_left_duty = motion->turn_left_count < AUTO_TURN_90_COUNTS ? AUTO_TURN_DUTY : 0;
      turn_right_duty = motion->turn_right_count < AUTO_TURN_90_COUNTS ? -AUTO_TURN_DUTY : 0;
    }
    else
    {
      turn_left_duty = motion->turn_left_count < AUTO_TURN_90_COUNTS ? -AUTO_TURN_DUTY : 0;
      turn_right_duty = motion->turn_right_count < AUTO_TURN_90_COUNTS ? AUTO_TURN_DUTY : 0;
    }
    Motor_ApplyCommand(motion, turn_left_duty, turn_right_duty);
  }
}

/* USER CODE END Application */

