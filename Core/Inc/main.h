/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED1_Pin GPIO_PIN_13
#define LED1_GPIO_Port GPIOC
#define ENCODER1_Pin GPIO_PIN_1
#define ENCODER1_GPIO_Port GPIOA
#define ENCODER2_Pin GPIO_PIN_2
#define ENCODER2_GPIO_Port GPIOA
#define INT_Pin GPIO_PIN_3
#define INT_GPIO_Port GPIOA
#define INT_EXTI_IRQn EXTI3_IRQn
#define P_LED2_Pin GPIO_PIN_6
#define P_LED2_GPIO_Port GPIOA
#define P_LED1_Pin GPIO_PIN_7
#define P_LED1_GPIO_Port GPIOA
#define EN2_Pin GPIO_PIN_0
#define EN2_GPIO_Port GPIOB
#define EN1_Pin GPIO_PIN_1
#define EN1_GPIO_Port GPIOB
#define A1_Pin GPIO_PIN_12
#define A1_GPIO_Port GPIOB
#define A2_Pin GPIO_PIN_13
#define A2_GPIO_Port GPIOB
#define B1_Pin GPIO_PIN_14
#define B1_GPIO_Port GPIOB
#define B2_Pin GPIO_PIN_15
#define B2_GPIO_Port GPIOB
#define SENSOR1_Pin GPIO_PIN_12
#define SENSOR1_GPIO_Port GPIOA
#define SENSOR4_Pin GPIO_PIN_15
#define SENSOR4_GPIO_Port GPIOA
#define SENSOR3_Pin GPIO_PIN_3
#define SENSOR3_GPIO_Port GPIOB
#define SENSOR2_Pin GPIO_PIN_4
#define SENSOR2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
