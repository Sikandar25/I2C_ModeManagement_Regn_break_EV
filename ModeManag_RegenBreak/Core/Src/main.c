/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lcd.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TRUE				(uint8_t)1
#define FALSE				(uint8_t)0

#define DEACCEL_CORRELATION	(uint16_t)400  // Converting brake pedal value to decelration
#define ACCEL_FRICTION		(uint8_t)2  // m/s2
#define ACCEL_FACTOR		(uint8_t)5 // m/s2
#define RAW_VELO_FACTOR		(uint8_t)100 //m/s
#define ENERGY_TO_VOL		(uint8_t)100 //Wh to Voltage ratio

#define CALC_PERIOD			(uint8_t)1 //1sec
#define CALC_PERIOD_MS		(uint16_t)1000*CALC_PERIOD //1000msec
#define MAIN_FREQ			(uint16_t)200 //200msec (cannot be less than 200)
#define VEHICLE_MASS		(uint16_t)900 //kg
#define REGEN_EFFICIENCY	(uint8_t)40 //85%
#define MAX_BATT_LVL		(uint8_t)15 //Volt
#define LOW_BATT_THRESHOLD	(uint8_t)5  //volt
#define PERCENT_CHANGE		(uint8_t)5
#define DEF_DRIVE_MODE		(driveModes)NormalMode
#define ECO_SPEED			(uint8_t)7 // 25 km/h=>25*1000/3600 = 7 m/s

#define SQUARE(x)			(uint32_t)(x*x)
#define JOULE_TO_WH			(uint16_t)3600

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t regenerationActive;
uint8_t lastBreaksApplied;
uint8_t lowBattDetected;
uint8_t lowBattDriveMode;
uint8_t adcBuffAvailable;
char strToPrint[17];

volatile rawADCData rawADCData_t;
rawRegenData rawRegenData_t;
calculatedRegenData calculatedRegenData_t;
configParameters configParameters_t;
battaryData batteryData_t;
driveModes prevUnconfirmedMode = InvalidMode;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

void adcAverageComputation();
void checkForDriveMode(driveModes* prevUnconfirmedMode);
void energyCalculationAlgo();
void batteryVoltageMonitor();
void printIndication();

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void initInitialParameter()
{
	  configParameters_t.calcPeriod = CALC_PERIOD;
	  configParameters_t.vehicleMass = VEHICLE_MASS;
	  configParameters_t.regenEfficiency = REGEN_EFFICIENCY;
	  calculatedRegenData_t.accelFactor = ACCEL_FACTOR;
	  batteryData_t.currBatteryVoltage = MAX_BATT_LVL;

	  rawRegenData_t.confirmedDriveMode_en = InvalidMode;
	  rawRegenData_t.unConfirmedDriveMode_en = InvalidMode;
}

driveModes getUnconfirmedDriveMode(uint32_t rawDriveValue)
{
	driveModes driveModeLocal = DEF_DRIVE_MODE;
	static uint32_t prev_rawDriveValue = 0;
	uint32_t localrawDriveValue_h = prev_rawDriveValue +20;
	uint32_t localrawDriveValue_l = (prev_rawDriveValue > 20) ? prev_rawDriveValue-20 : 0;

	if(
		(rawDriveValue > localrawDriveValue_l)	&&
		(rawDriveValue < localrawDriveValue_h)
		)
	{
		// There isn't significant change in the potentiometer position; we will stick with last confirmed mode.
		driveModeLocal = rawRegenData_t.confirmedDriveMode_en;
	}
	else
	{
		if(rawDriveValue <= 550)
		{
			driveModeLocal = DEF_DRIVE_MODE;
		}else if(rawDriveValue >= 570 && rawDriveValue <= 1140)
		{
			driveModeLocal = EcoMode;
		}else if(rawDriveValue >= 1150 && rawDriveValue <= 1700)
		{
			driveModeLocal = ComfortMode;
		}else if(rawDriveValue >= 1710 && rawDriveValue <= 2280)
		{
			driveModeLocal = EvMode;
		}else if(rawDriveValue >= 2290 && rawDriveValue <= 2850)
		{
			driveModeLocal = SportMode;
		}else if(rawDriveValue >= 2860 && rawDriveValue <= 3420)
		{
			driveModeLocal = HybridMode;
		}else if(rawDriveValue >= 3450)
		{
			driveModeLocal = TrackMode;
		}
		else
		{
			driveModeLocal = driveModeLocal; //No change
		}
	}
	return driveModeLocal;
}

void printDriveModeString(driveModes printThisMode)
{
	printf("\n\r################################################################\n\r");
	switch(printThisMode)
	{
	case NormalMode:
	{
		printf("Normal Mode");
		break;
	}
	case EcoMode:
	{
		printf("Eco Mode");
		break;
	}
	case ComfortMode:
	{
		printf("Comfort Mode");
		break;
	}
	case EvMode:
	{
		printf("EV Mode");
		break;
	}
	case SportMode:
	{
		printf("Sport Mode");
		break;
	}
	case HybridMode:
	{
		printf("Hybrid Mode");
		break;
	}
	case TrackMode:
	{
		printf("Track Mode");
		break;
	}
	case InvalidMode:
	{
		printf("No Mode selected");
		break;
	}
	}
	printf("\n\r################################################################\n\r");
}

uint32_t calculateverage(volatile uint16_t* adcValue)
{
	uint32_t tempAverage = 0;

	for(uint8_t i=0; i<AVG_BUFF_SIZE;i++)
	{
		tempAverage += adcValue[i];
	}
	tempAverage /= AVG_BUFF_SIZE;
	return tempAverage;
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	uint32_t tickUntill = 0;

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  HAL_ADC_Start_IT(&hadc);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

  initInitialParameter();
  lcd_init();
  lcd_backlight(1); // Turn on backlight

  while (1)
  {
	  tickUntill = HAL_GetTick();

	  adcAverageComputation();

	  checkForDriveMode(&prevUnconfirmedMode);

	  energyCalculationAlgo();

	  batteryVoltageMonitor();

	  printIndication();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  tickUntill = HAL_GetTick() - tickUntill;
	  tickUntill = MAIN_FREQ - tickUntill;
	  HAL_Delay(tickUntill);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI14
                              |RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI48;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC_Init(void)
{

  /* USER CODE BEGIN ADC_Init 0 */

  /* USER CODE END ADC_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC_Init 1 */

  /* USER CODE END ADC_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc.Instance = ADC1;
  hadc.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc.Init.Resolution = ADC_RESOLUTION_12B;
  hadc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc.Init.ScanConvMode = ADC_SCAN_DIRECTION_FORWARD;
  hadc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc.Init.LowPowerAutoWait = DISABLE;
  hadc.Init.LowPowerAutoPowerOff = DISABLE;
  hadc.Init.ContinuousConvMode = DISABLE;
  hadc.Init.DiscontinuousConvMode = ENABLE;
  hadc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc.Init.DMAContinuousRequests = DISABLE;
  hadc.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  if (HAL_ADC_Init(&hadc) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel to be converted.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
  sConfig.SamplingTime = ADC_SAMPLETIME_41CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel to be converted.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  if (HAL_ADC_ConfigChannel(&hadc, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel to be converted.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  if (HAL_ADC_ConfigChannel(&hadc, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC_Init 2 */

  /* USER CODE END ADC_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x2000090E;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 48-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 10000-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 10000-1;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 4800;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 5000;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin : USER_SWITCH_Pin */
  GPIO_InitStruct.Pin = USER_SWITCH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_SWITCH_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void adcAverageComputation()
{
	rawRegenData_t.breakPedalValue = calculateverage(&rawADCData_t.AdcBreakPedal[0]);
	rawRegenData_t.unConfirmedDriveMode_en = getUnconfirmedDriveMode(calculateverage(&rawADCData_t.AdcUnconfirmedDriveMode[0]));
	if(lowBattDetected)
	{
		rawRegenData_t.unConfirmedDriveMode_en = lowBattDriveMode;
	}

	rawRegenData_t.rawVelocity = calculateverage(&rawADCData_t.AdcVelocity[0]);
	rawRegenData_t.rawVelocity /= RAW_VELO_FACTOR;
	if(lastBreaksApplied == FALSE)
	{
		calculatedRegenData_t.finalVelocity = rawRegenData_t.rawVelocity;
	}
}

void checkForDriveMode(driveModes* prevUnconfirmedMode)
{
	static driveModes prevConfirmedMode = InvalidMode;

	if((*prevUnconfirmedMode) != rawRegenData_t.unConfirmedDriveMode_en)
	{
		*prevUnconfirmedMode = rawRegenData_t.unConfirmedDriveMode_en;
		HAL_TIM_Base_Stop_IT(&htim3);
		HAL_TIM_Base_Start_IT(&htim3);
	}

	if(prevConfirmedMode != rawRegenData_t.confirmedDriveMode_en)
	{
		prevConfirmedMode = rawRegenData_t.confirmedDriveMode_en;
		printDriveModeString(prevConfirmedMode);
	}
}

void energyCalculationAlgo()
{
	static uint16_t prevBreakPos = 190;
	static uint16_t finalVelocityTemp;
	static uint8_t mainFreqToCalcPeriodCount;

	if(mainFreqToCalcPeriodCount++ < (CALC_PERIOD_MS/MAIN_FREQ)) //To maintain 1sec freq
	{
		return;
	}
	// We will be here at 1 Sec interval
	mainFreqToCalcPeriodCount = 0;

	if((rawRegenData_t.confirmedDriveMode_en == EvMode) ||
			(rawRegenData_t.confirmedDriveMode_en == HybridMode))
	{
		if(rawRegenData_t.breakPedalValue > DEACCEL_CORRELATION)
		{
			//Breaks applied
			lastBreaksApplied = TRUE;
			regenerationActive = TRUE;
			if(calculatedRegenData_t.finalVelocity > TRUE)
			{
				if(rawRegenData_t.breakPedalValue >= (prevBreakPos+(prevBreakPos*PERCENT_CHANGE)/100) ||
						rawRegenData_t.breakPedalValue <= (prevBreakPos+(prevBreakPos*PERCENT_CHANGE)/100))
				{
					//Break position changes, calculate new final velocity
					calculatedRegenData_t.initialVelocity = calculatedRegenData_t.finalVelocity;
					prevBreakPos = rawRegenData_t.breakPedalValue;

					calculatedRegenData_t.deAccelFactor = (rawRegenData_t.breakPedalValue/DEACCEL_CORRELATION);
					//calculatedRegenData_t.deAccelFactor = 5; // testing
					calculatedRegenData_t.finalVelocity = calculatedRegenData_t.initialVelocity -
								(calculatedRegenData_t.deAccelFactor * configParameters_t.calcPeriod);
					if(calculatedRegenData_t.finalVelocity < FALSE){
						calculatedRegenData_t.finalVelocity = 0;
					}

					printf("Final velocity:%d \t",calculatedRegenData_t.finalVelocity);
				}
				//calculate the energy generated
				batteryData_t.energyGenerated = (configParameters_t.vehicleMass*
						(SQUARE(calculatedRegenData_t.initialVelocity) - SQUARE(calculatedRegenData_t.finalVelocity)) / 2);

				batteryData_t.energyGenerated /= JOULE_TO_WH;
				batteryData_t.energyGenerated = (batteryData_t.energyGenerated*configParameters_t.regenEfficiency)/100;
				batteryData_t.energyAccumlated+= batteryData_t.energyGenerated;

				printf(" Energy Gen: %lu \t",batteryData_t.energyGenerated);
			}else
			{
				//breaks applied but car already stopped.
				regenerationActive = FALSE;
				printf("Curr velocity:%d \t",calculatedRegenData_t.finalVelocity);
			}
		}else
		{
			//Breaks released
			regenerationActive = FALSE;
			//calculate the energy consumed
			if((finalVelocityTemp < rawRegenData_t.rawVelocity) &&
					lastBreaksApplied)
			{
				//Accelerate now at accel"Factor"
				finalVelocityTemp = calculatedRegenData_t.finalVelocity +
							(calculatedRegenData_t.accelFactor * configParameters_t.calcPeriod);

				batteryData_t.energyConsumed = (configParameters_t.vehicleMass*
						(SQUARE(finalVelocityTemp) - SQUARE(calculatedRegenData_t.finalVelocity))*100/(configParameters_t.regenEfficiency * 2));

				printf("Final velocity:%d\t",calculatedRegenData_t.finalVelocity);

				calculatedRegenData_t.finalVelocity = finalVelocityTemp;
			}else
			{
				finalVelocityTemp = 0;
				//reached velocity, energy consumption will be as raw velocity.
				lastBreaksApplied = FALSE;
				batteryData_t.energyConsumed = (configParameters_t.vehicleMass * ACCEL_FRICTION *
							rawRegenData_t.rawVelocity * configParameters_t.calcPeriod*100/configParameters_t.regenEfficiency);

				printf("Curr velocity:%d\t",calculatedRegenData_t.finalVelocity);
			}
			batteryData_t.energyConsumed /= JOULE_TO_WH;

			if(batteryData_t.energyAccumlated > batteryData_t.energyConsumed)
			{
				batteryData_t.energyAccumlated -= batteryData_t.energyConsumed;
			}else{
				batteryData_t.energyAccumlated = 0;
			}

			printf(" Energy Cons: %lu\t",batteryData_t.energyConsumed);
		}
	}else
	{
		//battery is not in picture.
		lastBreaksApplied = FALSE;
		regenerationActive = FALSE;
		printf("Velocity: %d Km/hr \n\r",rawRegenData_t.rawVelocity);
	}
}

void batteryVoltageMonitor()
{
	static uint8_t mainFreqToCalcPeriodCount;

	if(mainFreqToCalcPeriodCount++ < (CALC_PERIOD_MS/MAIN_FREQ)) //To maintain 1sec freq
	{
		return;
	}
	mainFreqToCalcPeriodCount = 0;

	if((rawRegenData_t.confirmedDriveMode_en == EvMode) ||
			(rawRegenData_t.confirmedDriveMode_en == HybridMode))
	{
		if(regenerationActive == TRUE)
		{
			//Battery voltage increases
			batteryData_t.currBatteryVoltage += ((float)batteryData_t.energyGenerated/ENERGY_TO_VOL);
			if(batteryData_t.currBatteryVoltage > MAX_BATT_LVL)
			{
				batteryData_t.currBatteryVoltage = MAX_BATT_LVL;
			}
		}else if((calculatedRegenData_t.finalVelocity > TRUE))
		{
			//Battery voltage decreases
			if(batteryData_t.currBatteryVoltage > LOW_BATT_THRESHOLD)
			{
				batteryData_t.currBatteryVoltage -= ((float)batteryData_t.energyConsumed/ENERGY_TO_VOL);

			}
			if(batteryData_t.currBatteryVoltage < LOW_BATT_THRESHOLD)
			{
				batteryData_t.currBatteryVoltage = LOW_BATT_THRESHOLD;
			}
		}

		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, SQUARE((uint8_t)(batteryData_t.currBatteryVoltage-LOW_BATT_THRESHOLD))*100);
		printf("Batt Voltage: %.2f \n\r",batteryData_t.currBatteryVoltage);

		if(batteryData_t.currBatteryVoltage <= LOW_BATT_THRESHOLD)
		{
			printf("Low Battery Voltage Detected, Please Re-charge by resetting the board. \n\r");
			lowBattDetected = TRUE;
			lowBattDriveMode = NormalMode;
			if(rawRegenData_t.rawVelocity > ECO_SPEED)
			{
				lowBattDriveMode = EcoMode;
			}
		}else
		{
			lowBattDetected = FALSE;
		}
	}
}

void printIndication()
{
	static uint8_t slideWindow;
	static uint8_t mainFreqToCalcPeriodCount;

	if(mainFreqToCalcPeriodCount++ < (CALC_PERIOD_MS/MAIN_FREQ)) //To maintain 1sec freq
	{
		return;
	}
	mainFreqToCalcPeriodCount = 0;

	lcd_clear();
	if((rawRegenData_t.confirmedDriveMode_en == EvMode) ||
			(rawRegenData_t.confirmedDriveMode_en == HybridMode))
	{
		if(regenerationActive == TRUE &&
				(batteryData_t.currBatteryVoltage >= LOW_BATT_THRESHOLD))
		{
			lcd_set_cursor(0, 0);
			sprintf(strToPrint,"Cycle Gen:%lu WH",batteryData_t.energyGenerated);
			lcd_write_string (strToPrint);
		}else
		{
			lcd_set_cursor(0, 0);
			sprintf(strToPrint, "Curr Mode: %d", rawRegenData_t.confirmedDriveMode_en);
			lcd_write_string (strToPrint);
		}
		lcd_set_cursor(1, 0);
		sprintf(strToPrint,"Net ReGen:%lu WH",batteryData_t.energyAccumlated);
		lcd_write_string (strToPrint); //batteryData_t.

	}else
	{
		lcd_set_cursor(0, 0);
		sprintf(strToPrint, "Curr Mode: %d", rawRegenData_t.confirmedDriveMode_en);
		lcd_write_string (strToPrint);

		lcd_set_cursor(1, 0);
		switch(slideWindow++)
		{
			case 0:{
				sprintf(strToPrint,"0.Normal 1.Eco");
				break;
			}
			case 1:{
				sprintf(strToPrint,"2.Comfort 3.EV");
				break;
			}
			case 2:{
				sprintf(strToPrint, "4.Sport 5.Hybrid");
				break;
			}
			case 3:{
				slideWindow = 0;
				sprintf(strToPrint, "6.Track");
				break;
			}
		}
		lcd_write_string (strToPrint);
	}
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
	static uint8_t channelNo = ADC_CHANNEL_0;
	static uint8_t avgIdx;

	if(channelNo == ADC_CHANNEL_0)
	{
		rawADCData_t.AdcBreakPedal[avgIdx] = HAL_ADC_GetValue(hadc);
		channelNo = ADC_CHANNEL_1;
		HAL_ADC_Start_IT(hadc);

	}else if(channelNo == ADC_CHANNEL_1)
	{
		rawADCData_t.AdcUnconfirmedDriveMode[avgIdx] = HAL_ADC_GetValue(hadc);
		channelNo = ADC_CHANNEL_4;
		HAL_ADC_Start_IT(hadc);

	}else if(channelNo == ADC_CHANNEL_4)
	{
		rawADCData_t.AdcVelocity[avgIdx++]  = HAL_ADC_GetValue(hadc);
		if(avgIdx >= AVG_BUFF_SIZE)
		{
			avgIdx = 0;
			adcBuffAvailable = (adcBuffAvailable == 0)? 1 : adcBuffAvailable;
		}

		channelNo = ADC_CHANNEL_0;
		HAL_ADC_Start_IT(hadc);
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance == htim3.Instance)
	{
		HAL_TIM_Base_Stop_IT(&htim3);
		if(prevUnconfirmedMode == rawRegenData_t.unConfirmedDriveMode_en)
		{
			rawRegenData_t.confirmedDriveMode_en = rawRegenData_t.unConfirmedDriveMode_en;
		}else{
			/*
			 *UnConfirmed mode changed in the last sampling period.
			 *Timer will be restarted in next main cycle execution.
			 */
		}
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == USER_SWITCH_Pin)
  {
	  rawRegenData_t.confirmedDriveMode_en = DEF_DRIVE_MODE;
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
