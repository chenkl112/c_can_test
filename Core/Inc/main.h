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

extern volatile uint8_t g_motorFeedbackId;
extern volatile uint32_t g_motorFeedbackCount;
extern volatile uint32_t g_canLastError;
extern volatile uint32_t g_canBitrateKbps;
extern volatile uint8_t g_canPinMap;
extern volatile uint32_t g_canPrescaler;
extern volatile uint32_t g_canTxOkCount;
extern volatile uint32_t g_canTxFailCount;
extern volatile uint32_t g_canTxDoneCount;
extern volatile uint32_t g_canTxAbortCount;
extern volatile uint8_t g_canTec;
extern volatile uint8_t g_canRec;
extern volatile uint8_t g_canLec;
extern volatile uint32_t g_canEsrRaw;
extern volatile uint8_t g_targetMotorId;
extern volatile uint32_t g_motorLastFeedbackTick;
extern volatile uint32_t g_canRescanCount;

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
