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
#include "stm32f0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
#define AVG_BUFF_SIZE		(uint8_t)32


typedef enum{
	NormalMode = 0,
	EcoMode,
	ComfortMode,
	EvMode,
	SportMode,
	HybridMode,
	TrackMode,
	InvalidMode
}driveModes;

typedef struct {
	uint16_t AdcBreakPedal[AVG_BUFF_SIZE];
	uint16_t AdcVelocity[AVG_BUFF_SIZE];
	uint16_t AdcUnconfirmedDriveMode[AVG_BUFF_SIZE];
}rawADCData;

typedef struct {
	uint16_t breakPedalValue;
	uint16_t rawVelocity;
	driveModes unConfirmedDriveMode_en;
	driveModes confirmedDriveMode_en;
}rawRegenData;

typedef struct {
	uint16_t accelFactor; //m/s
	uint16_t deAccelFactor; //m/s
	int16_t initialVelocity;
	int16_t finalVelocity;
}calculatedRegenData;

typedef struct {
	uint32_t energyGenerated;
	uint32_t energyConsumed;
	uint32_t energyAccumlated;
	float currBatteryVoltage;
}battaryData;

typedef struct {
	uint16_t calcPeriod;
	uint16_t vehicleMass;
	uint8_t regenEfficiency;
}configParameters;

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
#define USER_SWITCH_Pin GPIO_PIN_13
#define USER_SWITCH_GPIO_Port GPIOC
#define USER_SWITCH_EXTI_IRQn EXTI4_15_IRQn
#define driveModeSelector_ch_Pin GPIO_PIN_0
#define driveModeSelector_ch_GPIO_Port GPIOA
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
