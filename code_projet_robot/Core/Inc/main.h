/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "stm32l4xx_hal.h"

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
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define B1_EXTI_IRQn EXTI15_10_IRQn
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define Alert_batt_Pin GPIO_PIN_5
#define Alert_batt_GPIO_Port GPIOA
#define Cmde_DirG_Pin GPIO_PIN_2
#define Cmde_DirG_GPIO_Port GPIOB
#define TRIG_SONAR_Pin GPIO_PIN_10
#define TRIG_SONAR_GPIO_Port GPIOB
#define PWM_D_Pin GPIO_PIN_11
#define PWM_D_GPIO_Port GPIOB
#define Cmde_DirD_Pin GPIO_PIN_8
#define Cmde_DirD_GPIO_Port GPIOC
#define ECHO_SONAR_Pin GPIO_PIN_8
#define ECHO_SONAR_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define PWM_G_Pin GPIO_PIN_15
#define PWM_G_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB
#define ENC_DA_Pin GPIO_PIN_4
#define ENC_DA_GPIO_Port GPIOB
#define ENC_DB_Pin GPIO_PIN_5
#define ENC_DB_GPIO_Port GPIOB
#define ENC_GB_Pin GPIO_PIN_6
#define ENC_GB_GPIO_Port GPIOB
#define ENC_GA_Pin GPIO_PIN_7
#define ENC_GA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
