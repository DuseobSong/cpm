/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f3xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "dynamixel_ym.h"
#include "ads1015.h"
#include "I2C_util.h"
#include "cpm_structures.h"

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
extern UART_HandleTypeDef huart3;
extern I2C_HandleTypeDef hi2c3;


/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
extern uint8_t G_Torque_OnOff;
extern volatile uint16_t rxidle_length;
extern volatile uint8_t rxidle_ready;
//differential ����
extern volatile float voltage_ch01;
extern volatile float voltage_ch23;
extern volatile int16_t raw_ch01;
extern volatile int16_t raw_ch23;

// 4ä�� single-ended ���� 
extern volatile float voltage_ch0;
extern volatile float voltage_ch1;
extern volatile float voltage_ch2;
extern volatile float voltage_ch3;
extern volatile int16_t raw_ch0;
extern volatile int16_t raw_ch1;
extern volatile int16_t raw_ch2;
extern volatile int16_t raw_ch3;

extern volatile float g_voltage_offset_ch0;
extern volatile float g_voltage_offset_ch1;
extern volatile float g_voltage_offset_ch2;
extern volatile float g_voltage_offset_ch3;



extern volatile float g_voltage_offset_ch01;    // CH0-1 ���� ������
extern volatile float g_voltage_offset_ch23;    // CH2-3 ���� ������
extern volatile bool g_auto_zero_mode;          // �ڵ� ���� ���
extern volatile uint32_t g_sample_count;        // ���ø� ī��Ʈ

extern volatile float g_deadzone_threshold;      // ������ �Ӱ谪
extern volatile bool g_deadzone_enable;          // ������ ��� Ȱ��ȭ �÷���

// HUART1 DMA 통신용 변수
#define PC_PACKET_SIZE 15
#define PC_DMA_BUFFER_SIZE 64  // 순환 버퍼 크기
#define PC_RX_TIMEOUT_MS 200  // 200ms 타임아웃
#define PC_TEMP_BUFFER_SIZE 60  // 충분한 크기

extern uint8_t pc_temp_buffer[PC_TEMP_BUFFER_SIZE];
extern volatile uint16_t pc_temp_head;
extern volatile uint16_t pc_temp_tail;

extern uint8_t pc_dma_rx_buffer[PC_DMA_BUFFER_SIZE];
extern uint8_t pc_packet_buffer[PC_PACKET_SIZE];
extern volatile uint16_t pc_rx_head;
extern volatile uint16_t pc_rx_tail;
extern volatile uint8_t pc_packet_ready;
extern volatile uint32_t pc_last_rx_time;  // 마지막 수신 시간


/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define Limit_SW1_Pin GPIO_PIN_0
#define Limit_SW1_GPIO_Port GPIOC
#define Limit_SW2_Pin GPIO_PIN_1
#define Limit_SW2_GPIO_Port GPIOC
#define Emergency_SW_Pin GPIO_PIN_3
#define Emergency_SW_GPIO_Port GPIOC
#define LED_DIN_Pin GPIO_PIN_1
#define LED_DIN_GPIO_Port GPIOA
#define LED_DOUT_Pin GPIO_PIN_4
#define LED_DOUT_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define LD2_Toggl HAL_GPIO_TogglePin(LD2_GPIO_Port,LD2_Pin)
#define LD2_On HAL_GPIO_WritePin(LD2_GPIO_Port,LD2_Pin, ON)
#define LD2_Off HAL_GPIO_WritePin(LD2_GPIO_Port,LD2_Pin, OFF)
#define Limit_SW1_Input HAL_GPIO_ReadPin(Limit_SW1_GPIO_Port,Limit_SW1_Pin)
#define Limit_SW2_Input HAL_GPIO_ReadPin(Limit_SW2_GPIO_Port,Limit_SW2_Pin)

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
