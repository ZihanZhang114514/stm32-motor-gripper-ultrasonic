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
#define Grip_PWM 0
#define Echo_left_Pin GPIO_PIN_2
#define Echo_left_GPIO_Port GPIOA
#define Trig_front_Pin GPIO_PIN_3
#define Trig_front_GPIO_Port GPIOA
#define Echo_front_left_Pin GPIO_PIN_4
#define Echo_front_left_GPIO_Port GPIOA
#define Echo_front_right_Pin GPIO_PIN_5
#define Echo_front_right_GPIO_Port GPIOA
#define Echo_right_Pin GPIO_PIN_6
#define Echo_right_GPIO_Port GPIOA
#define Trig_side_Pin GPIO_PIN_7
#define Trig_side_GPIO_Port GPIOA
#define STBY_Pin GPIO_PIN_11
#define STBY_GPIO_Port GPIOB
#define back_A01_Pin GPIO_PIN_12
#define back_A01_GPIO_Port GPIOB
#define back_A02_Pin GPIO_PIN_13
#define back_A02_GPIO_Port GPIOB
#define back_B01_Pin GPIO_PIN_14
#define back_B01_GPIO_Port GPIOB
#define back_B02_Pin GPIO_PIN_15
#define back_B02_GPIO_Port GPIOB
#define front_B01_Pin GPIO_PIN_3
#define front_B01_GPIO_Port GPIOB
#define front_B02_Pin GPIO_PIN_4
#define front_B02_GPIO_Port GPIOB
#define front_A01_Pin GPIO_PIN_5
#define front_A01_GPIO_Port GPIOB
#define front_A02_Pin GPIO_PIN_6
#define front_A02_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
