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
#include "stm32f4xx_hal.h"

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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define SENSE3_Pin GPIO_PIN_5
#define SENSE3_GPIO_Port GPIOC
#define SENSE2_Pin GPIO_PIN_0
#define SENSE2_GPIO_Port GPIOB
#define SENSE1_Pin GPIO_PIN_1
#define SENSE1_GPIO_Port GPIOB
#define AS5045_CS_Pin GPIO_PIN_15
#define AS5045_CS_GPIO_Port GPIOB
#define EN_W_Pin GPIO_PIN_6
#define EN_W_GPIO_Port GPIOC
#define DRV_FAULT_Pin GPIO_PIN_7
#define DRV_FAULT_GPIO_Port GPIOC
#define DRV_RESET_Pin GPIO_PIN_8
#define DRV_RESET_GPIO_Port GPIOC
#define DRV_SLEEP_Pin GPIO_PIN_9
#define DRV_SLEEP_GPIO_Port GPIOC
#define EN_U_Pin GPIO_PIN_11
#define EN_U_GPIO_Port GPIOA
#define EN_V_Pin GPIO_PIN_12
#define EN_V_GPIO_Port GPIOA
#define LED1_Pin GPIO_PIN_10
#define LED1_GPIO_Port GPIOC
#define LED2_Pin GPIO_PIN_11
#define LED2_GPIO_Port GPIOC
#define LED3_Pin GPIO_PIN_12
#define LED3_GPIO_Port GPIOC
#define spi1_cs_Pin GPIO_PIN_2
#define spi1_cs_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
