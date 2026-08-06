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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define ENC2_B_Pin GPIO_PIN_13
#define ENC2_B_GPIO_Port GPIOC
#define ENC2_B_EXTI_IRQn EXTI15_10_IRQn
#define ENC2_A_Pin GPIO_PIN_14
#define ENC2_A_GPIO_Port GPIOC
#define ENC2_A_EXTI_IRQn EXTI15_10_IRQn
#define ENC1_B_Pin GPIO_PIN_15
#define ENC1_B_GPIO_Port GPIOC
#define ENC1_B_EXTI_IRQn EXTI15_10_IRQn
#define ENC1_A_Pin GPIO_PIN_0
#define ENC1_A_GPIO_Port GPIOD
#define ENC1_A_EXTI_IRQn EXTI0_IRQn
#define ENC1_SW_Pin GPIO_PIN_1
#define ENC1_SW_GPIO_Port GPIOD
#define ENC1_SW_EXTI_IRQn EXTI1_IRQn
#define VOLTAGE_READBACK_FILTERED_Pin GPIO_PIN_0
#define VOLTAGE_READBACK_FILTERED_GPIO_Port GPIOA
#define CURRENT_READBACK_FILTERED_Pin GPIO_PIN_1
#define CURRENT_READBACK_FILTERED_GPIO_Port GPIOA
#define TM1640_DIN_Pin GPIO_PIN_2
#define TM1640_DIN_GPIO_Port GPIOB
#define TM1640_CLK_Pin GPIO_PIN_10
#define TM1640_CLK_GPIO_Port GPIOB
#define CC_CV_STATUS_Pin GPIO_PIN_11
#define CC_CV_STATUS_GPIO_Port GPIOB
#define VOLTAGE_ZERO_CLAMP_Pin GPIO_PIN_14
#define VOLTAGE_ZERO_CLAMP_GPIO_Port GPIOB
#define CURRENT_ZERO_CLAMP_Pin GPIO_PIN_15
#define CURRENT_ZERO_CLAMP_GPIO_Port GPIOB
#define USB_TX_Pin GPIO_PIN_9
#define USB_TX_GPIO_Port GPIOA
#define USB_RX_Pin GPIO_PIN_10
#define USB_RX_GPIO_Port GPIOA
#define ENC3_A_Pin GPIO_PIN_4
#define ENC3_A_GPIO_Port GPIOB
#define ENC3_A_EXTI_IRQn EXTI4_IRQn
#define ENC3_B_Pin GPIO_PIN_5
#define ENC3_B_GPIO_Port GPIOB
#define ENC3_B_EXTI_IRQn EXTI9_5_IRQn
#define I2C_SCL_Pin GPIO_PIN_6
#define I2C_SCL_GPIO_Port GPIOB
#define I2C_SDA_Pin GPIO_PIN_7
#define I2C_SDA_GPIO_Port GPIOB
#define ENC3_SW_Pin GPIO_PIN_8
#define ENC3_SW_GPIO_Port GPIOB
#define ENC3_SW_EXTI_IRQn EXTI9_5_IRQn
#define ENC2_SW_Pin GPIO_PIN_9
#define ENC2_SW_GPIO_Port GPIOB
#define ENC2_SW_EXTI_IRQn EXTI9_5_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
