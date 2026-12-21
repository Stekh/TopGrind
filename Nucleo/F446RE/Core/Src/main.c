/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdbool.h>
#include <stdlib.h>
#include "stdio.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct {
  uint8_t Ha;
  uint8_t Hb;
  uint8_t Hc;
} HallSample;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define DEBOUNCE_TIME_MS 30U

#define BUFFER_SIZE 128
#define UART_BUFFER_SIZE 64

#define PWM_ARR        4499U
#define DUTY_LIMIT     1350U   /* 30 % max while testing - raise carefully */
#define DUTY_MIN       100U    /* below this the motor is considered stopped */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim1;

USART_HandleTypeDef husart2;

/* USER CODE BEGIN PV */

uint32_t pot = 0;
uint32_t pot_scaled = 10;
uint32_t prev_pot = 0;
static float pot_filtered = 0.0f;

bool motor_run = false;

static GPIO_PinState last_raw_state = GPIO_PIN_SET;
static GPIO_PinState stable_button_state = GPIO_PIN_SET;
static uint32_t last_debounce_time = 0;

uint32_t Ha = 0;
uint32_t Hb = 0;
uint32_t Hc = 0;

HallSample hall_buffer[BUFFER_SIZE];
uint16_t buffer_index = 0;

uint8_t prev_Ha = 0xFF;
uint8_t prev_Hb = 0xFF;
uint8_t prev_Hc = 0xFF;

typedef enum { PH_FLOAT = 0, PH_PWM, PH_LOW } PhaseState_t;

static const uint32_t phaseCh[3] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3 };
static PhaseState_t   phaseCur[3] = { PH_FLOAT, PH_FLOAT, PH_FLOAT };

//Index = hall state (HALL_C<<2 | HALL_B<<1 | HALL_A). Columns = phase A, B, C.
static const PhaseState_t commTable[8][3] = {
  /* 0 */ { PH_FLOAT, PH_FLOAT, PH_FLOAT },  /* invalid */
  /* 1 */ { PH_PWM,   PH_FLOAT, PH_LOW   },  /* A+ C- */
  /* 2 */ { PH_LOW,   PH_PWM,   PH_FLOAT },  /* B+ A- */
  /* 3 */ { PH_FLOAT, PH_PWM,   PH_LOW   },  /* B+ C- */
  /* 4 */ { PH_FLOAT, PH_LOW,   PH_PWM   },  /* C+ B- */
  /* 5 */ { PH_PWM,   PH_LOW,   PH_FLOAT },  /* A+ B- */
  /* 6 */ { PH_LOW,   PH_FLOAT, PH_PWM   },  /* C+ A- */
  /* 7 */ { PH_FLOAT, PH_FLOAT, PH_FLOAT }   /* invalid */
};

static volatile uint8_t  motorOn  = 0;
static volatile uint32_t dutyCmd  = 0;
static volatile uint8_t  btnFlag  = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

int _write(int file, const char *ptr, int len)
{
  HAL_StatusTypeDef status = HAL_OK;
  /* arbitrary timeout 1000 */
  status = HAL_USART_Transmit(&husart2, (uint8_t *)ptr, len, 1000);
  /* return # of bytes written - as best we can tell */
  return len;
}

void toggle_motor_state(void) {
  GPIO_PinState current_state = HAL_GPIO_ReadPin(BTN_GPIO_Port, BTN_Pin);

  // Detect a raw state change
  if (current_state != last_raw_state) {
    last_debounce_time = HAL_GetTick();
    last_raw_state = current_state;
  }

  // Check whether the new state has remained stable for 30 ms
  if ((HAL_GetTick() - last_debounce_time) >= DEBOUNCE_TIME_MS) {
    if (current_state != stable_button_state) {
      stable_button_state = current_state;

      // Toggle only on a confirmed press (active-low)
      if (stable_button_state == GPIO_PIN_RESET) {
        motor_run = !motor_run;
      }
    }
  }
}

void log_hall_values(void) {
  if (Ha != prev_Ha || Hb != prev_Hb || Hc != prev_Hc) {
    hall_buffer[buffer_index++] = (HallSample){Ha, Hb, Hc};

    prev_Ha = Ha;
    prev_Hb = Hb;
    prev_Hc = Hc;

    if (buffer_index >= BUFFER_SIZE) {
      for (uint16_t i = 0; i < BUFFER_SIZE; i++) {
        printf("%u,%u,%u\r\n", hall_buffer[i].Ha, hall_buffer[i].Hb, hall_buffer[i].Hc);
      }

      buffer_index = 0;
    }
  }
}

static uint8_t Hall_Read(void)
{
  uint8_t s = 0;
  if (HAL_GPIO_ReadPin(Ha_GPIO_Port, Ha_Pin) == GPIO_PIN_SET) s |= 0x01;
  if (HAL_GPIO_ReadPin(Hb_GPIO_Port, Hb_Pin) == GPIO_PIN_SET) s |= 0x02;
  if (HAL_GPIO_ReadPin(Hc_GPIO_Port, Hc_Pin) == GPIO_PIN_SET) s |= 0x04;
  return s;
}

static void Phase_Set(uint8_t idx, PhaseState_t st, uint32_t duty)
{
  uint32_t ch = phaseCh[idx];

  if (st == PH_FLOAT)
  {
    if (phaseCur[idx] != PH_FLOAT)
    {
      HAL_TIM_PWM_Stop(&htim1, ch);
      HAL_TIMEx_PWMN_Stop(&htim1, ch);
    }
  }
  else
  {
    __HAL_TIM_SET_COMPARE(&htim1, ch, (st == PH_PWM) ? duty : 0U);
    if (phaseCur[idx] == PH_FLOAT)
    {
      HAL_TIM_PWM_Start(&htim1, ch);
      HAL_TIMEx_PWMN_Start(&htim1, ch);
    }
  }
  phaseCur[idx] = st;
}

static void Motor_Commutate(void)
{
  uint8_t h = Hall_Read();
  for (uint8_t i = 0; i < 3; i++)
  {
    PhaseState_t st = motorOn ? commTable[h][i] : PH_FLOAT;
    Phase_Set(i, st, dutyCmd);
  }
}

/* Turn all low sides on briefly so the bootstrap caps charge */
static void Motor_BootstrapCharge(void)
{
  for (uint8_t i = 0; i < 3; i++) Phase_Set(i, PH_LOW, 0);
  HAL_Delay(10);
  for (uint8_t i = 0; i < 3; i++) Phase_Set(i, PH_FLOAT, 0);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  static uint32_t lastBtn = 0;

  if (GPIO_Pin == Ha_Pin || GPIO_Pin == Hb_Pin || GPIO_Pin == Hc_Pin)
  {
    if (motorOn) Motor_Commutate();
  }
  else if (GPIO_Pin == BTN_Pin)
  {
    uint32_t now = HAL_GetTick();
    if (now - lastBtn > 250U) { lastBtn = now; btnFlag = 1; }
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_USART2_Init();
  /* USER CODE BEGIN 2 */

  HAL_ADC_Start(&hadc1);

  uint32_t lastAdc = 0;
  Motor_BootstrapCharge();
  Phase_Set(0, PH_PWM, 600);   /* phase A high side, ~13 % duty */
  Phase_Set(1, PH_LOW, 0);     /* phase B low side on */
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    static uint32_t last_toggle_time = 0;
    uint32_t current_time = HAL_GetTick();
    if (current_time - last_toggle_time >= 500) // Toggle every 500 ms
    {
      BSP_LED_Toggle(LED2);
      last_toggle_time = current_time;
    }

    // if (btnFlag)
    // {
    //   btnFlag = 0;
    //   if (!motorOn)
    //   {
    //     Motor_BootstrapCharge();
    //     motorOn = 1;
    //   }
    //   else
    //   {
    //     motorOn = 0;
    //   }
    //   __disable_irq(); Motor_Commutate(); __enable_irq();
    // }
    //
    // if (HAL_GetTick() - lastAdc >= 10U)
    // {
    //   lastAdc = HAL_GetTick();
    //
    //   HAL_ADC_Start(&hadc1);
    //   if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK)
    //   {
    //     uint32_t raw  = HAL_ADC_GetValue(&hadc1);
    //     uint32_t duty = (raw * DUTY_LIMIT) / 4095U;
    //     if (duty < DUTY_MIN) duty = 0;
    //
    //     dutyCmd = duty;
    //     if (motorOn)
    //     {
    //       __disable_irq(); Motor_Commutate(); __enable_irq();
    //     }
    //   }
    //   HAL_ADC_Stop(&hadc1);
    // }

    // static uint32_t last_toggle_time = 0;
    // uint32_t current_time = HAL_GetTick();
    //
    // Ha = HAL_GPIO_ReadPin(Ha_GPIO_Port, Ha_Pin);
    // Hb = HAL_GPIO_ReadPin(Hb_GPIO_Port, Hb_Pin);
    // Hc = HAL_GPIO_ReadPin(Hc_GPIO_Port, Hc_Pin);
    //
    // if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    // {
    //   pot = HAL_ADC_GetValue(&hadc1);
    //
    //   // moving average
    //   pot_filtered += 0.05f * ((float)pot - pot_filtered);
    //   pot = (uint32_t)pot_filtered;
    //   const uint32_t new_pot_scaled = (pot * 1000U) / 4095U;
    //
    //   // deadband
    //   if (abs((int32_t)prev_pot - (int32_t)new_pot_scaled) > 4) {
    //     prev_pot = new_pot_scaled;
    //     pot_scaled = new_pot_scaled;
    //   }
    // }
    //
    // toggle_motor_state();
    //
    // if (current_time - last_toggle_time >= 500) // Toggle every 500 ms
    // {
    //   BSP_LED_Toggle(LED2);
    //   last_toggle_time = current_time;
    //
    //   // printf("Ha: %lu, Hb: %lu, Hc: %lu\r\npot: %lu, btn: %lu, run: %lu\r\n", Ha, Hb, Hc, pot_scaled, stable_button_state, motor_run);
    // }
    //
    // log_hall_values();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 4499;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  husart2.Instance = USART2;
  husart2.Init.BaudRate = 115200;
  husart2.Init.WordLength = USART_WORDLENGTH_8B;
  husart2.Init.StopBits = USART_STOPBITS_1;
  husart2.Init.Parity = USART_PARITY_NONE;
  husart2.Init.Mode = USART_MODE_TX_RX;
  husart2.Init.CLKPolarity = USART_POLARITY_LOW;
  husart2.Init.CLKPhase = USART_PHASE_1EDGE;
  husart2.Init.CLKLastBit = USART_LASTBIT_DISABLE;
  if (HAL_USART_Init(&husart2) != HAL_OK)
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : Hc_Pin BTN_Pin Hb_Pin Ha_Pin */
  GPIO_InitStruct.Pin = Hc_Pin|BTN_Pin|Hb_Pin|Ha_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
#ifdef USE_FULL_ASSERT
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
