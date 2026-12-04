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
#include <stdio.h>           /* sprintf: Convert distance into readable text before sending */
#include "func_var_define.h" /* RDC() / Grip_*() Prototypes and global variables extern statement */
#include "UltraSound.h"      /* Ultrasound library(non-blocking): call in loop UltraSound_get_dis(trigpin, trigGroup, echopin, echoGroup) take mm distance */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* AIN1 / AIN2 has been defined in func_var_define.h , the definition will not be repeated here to avoid macro redefinition warnings. */

/* ===================== Function switch =====================
 * Whether to send the latest ultrasonic distance measured through the serial port
 *
 *   1 = turn on(default)：When the distance is less than the threshold, in addition to starting the motor, the distance will also be printed to USART1
 *   0 = Off: only range measurement + Control the motor without sending any test data to the serial port
 *
 * When opening the serial port assistant, please set the baud rate to 115200，The output format is as follows:dis=52mm
 * If you want to temporarily turn off this debugging output in the future, just change the following number.
 * ====================================================*/
#define US_DIST_SERIAL_ENABLE 1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* global variable“definition”Just put it here, other files go through func_var_define.h of extern claim access */
// DC motor speed control
uint16_t PWM_High = 60; // at high speedPWM CRRRegister value
uint16_t PWM_Low = 10;  // at low speedPWM CRRRegister value

uint8_t rx_buffer; // Serial port receive buffer
// handle pointer
UART_HandleTypeDef *huart_pin;         // point to huart1，for use by other files
TIM_HandleTypeDef *motor_tim_pin;      // point to htim2，for use by other files
TIM_HandleTypeDef *grip_tim_pin;       // point totim4
TIM_HandleTypeDef *arm_tim_pin;        // point totim1
TIM_HandleTypeDef *dump_track_tim_pin; // point totim4
// Gripper control variable (270du）
uint16_t grip_CCR = 25;    // The angle of gripping clamp(30)CorrespondingCCRvalue
uint16_t release_CCR = 75; // The angle at which the gripper is released(135)CorrespondingCCRvalue
// Robot control variables
uint16_t arm_flip_CCR = 100; // The angle at which the robotic arm turns over(270)
uint16_t arm_reset_CCR = 25; // Robotic arm reset angle(0)
// Tipper control variables(To be determined)
uint16_t dump_track_flip_CCR = 31;  // The angle at which the tipping bucket turns over(15)
uint16_t dump_track_reset_CCR = 81; // Tip bucket reset angle(150)

// Each motor control pin
uint16_t front_A01 = front_A01_Pin; // front wheel control panelA01pin
uint16_t front_A02 = front_A02_Pin; // front wheel control panelA02pin
uint16_t front_B01 = front_B01_Pin; // front wheel control panelB01pin
uint16_t front_B02 = front_B02_Pin; // front wheel control panelB02pin
uint16_t back_A01 = back_A01_Pin;   // rear wheel control panelA01pin
uint16_t back_A02 = back_A02_Pin;   // rear wheel control panelA02pin
uint16_t back_B01 = back_B01_Pin;   // rear wheel control panelB01pin
uint16_t back_B02 = back_B02_Pin;   // rear wheel control panelB02pin
uint16_t stby = STBY_Pin;           // Motor control boardSTBYpin

volatile uint8_t cmd_ready = 0; // Serial port command arrival flag: set in interrupt1，Processed in the main loop

// uint16_t grip_CCR = 75;         // Set the time of grabbingCCRRegister value
// uint16_t release_CCR = 125;     // Set when releasedCCRRegister value

// main.cprivate variable
uint16_t shortest_d = 100; // Minimum distance allowed for obstacle avoidance
// Smoothing function configuration
uint16_t grip_delay = 10;
uint16_t grip_crr_step = 1;
uint16_t arm_flip_delay = 40;
uint16_t arm_flip_crr_step = 1;
uint16_t arm_reset_delay = 30;
uint16_t arm_reset_crr_step = 1;
// Manually switch variables
uint8_t if_auto = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#if US_DIST_SERIAL_ENABLE /* The following two sending functions are only compiled when serial port printing distance is required. */

/**
 * @brief  Send a byte(Write the register directly and do not occupy it HAL of huart->Lock)
 * @note   Why not use it directly HAL_UART_Transmit()：
 *         It is a blocking send and is held throughout the process from entry to return. huart->Lock。Once within this period
 *         Data has arrived at the serial port, and the receiving interrupt callback HAL_UART_Receive_IT() will be because
 *         __HAL_LOCK Can't grab the lock but directly return HAL_BUSY，lead to RXNE The interrupt is never turned on again.
 *         Performance is“I can still send it, but no response comes from any commands I send.”。
 *         bypass HAL After locking, the sender and receiver will no longer get stuck with each other.
 */
static void uart_put_byte(uint8_t b)
{
  uint32_t guard = 0x00100000U; /* prevent UART Wait for death when abnormality occurs */

  while (((huart1.Instance->SR & USART_SR_TXE) == 0U) && (--guard != 0U))
  {
  }
  huart1.Instance->DR = (uint16_t)b;
}

/**
 * @brief  Send a piece of data(Wait until delivery TC，Ensure that the last byte is actually sent)
 */
static void uart_write(const char *s, uint16_t len)
{
  uint32_t guard = 0x00100000U;

  for (uint16_t i = 0U; i < len; i++)
  {
    uart_put_byte((uint8_t)s[i]);
  }
  while (((huart1.Instance->SR & USART_SR_TC) == 0U) && (--guard != 0U))
  {
  }
}

#endif /* US_DIST_SERIAL_ENABLE */

/**
 * @brief  For debugging and printing of obstacle avoidance module: Send a text to USART1(No operation when debugging is turned off)
 * @note   Put it here for reuse uart_write() of"bypass HAL Lock"logic.
 *         stated in func_var_define.h, Depend on Ultrasound_obstacle_avoidance.c call.
 */
void UOA_debug_print(const char *s, uint16_t len)
{
#if US_DIST_SERIAL_ENABLE
  uart_write(s, len);
#else
  (void)s;
  (void)len;
#endif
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
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  // global variable assignment statement
  huart_pin = &huart1; // set global variables huart_pin point to huart1 address for use in other functions

  motor_tim_pin = &htim2;      // set global variables motor_tim_pin point to htim2 address for use in other functions
  grip_tim_pin = &htim4;       // Handle that controls the gripper servo timer
  arm_tim_pin = &htim1;        // Control the robotic arm
  dump_track_tim_pin = &htim4; // Control tipping bucket

  HAL_TIM_PWM_Start(motor_tim_pin, TIM_CHANNEL_1);      // turn onTIM2first channelPWMOutput (front left wheel PA0）
  HAL_TIM_PWM_Start(motor_tim_pin, TIM_CHANNEL_2);      // turn onTIM2Second channelPWMOutput (right front wheel PA1）
  HAL_TIM_PWM_Start(grip_tim_pin, TIM_CHANNEL_2);       // turn onTIM4Second channelPWMoutput(grabber PB7）
  HAL_TIM_PWM_Start(arm_tim_pin, TIM_CHANNEL_4);        // turn onTIM1No.4aislePWMOutput (robot arm)
  HAL_TIM_PWM_Start(dump_track_tim_pin, TIM_CHANNEL_3); // turn onTIM4No.3aislePWMOutput (tipping bucket)
  // ARR100

  HAL_UART_Receive_IT(huart_pin, &rx_buffer, 1); // Enable serial port reception interrupt (note that you need to pass the address)

  // Servo reset
  __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, release_CCR);                // Let the gripper loosen first
	arm_reset();               // Let the robotic arm reset first
  __HAL_TIM_SET_COMPARE(dump_track_tim_pin, TIM_CHANNEL_3, dump_track_reset_CCR); // Let the tipping bucket reset first
  HAL_Delay(500);                                                                 // Wait for the steering gear action to complete

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (if_auto == 1)
    {

      UOA(); // Ultrasonic obstacle avoidance function
    }

    // Ranging and obstacle avoidance test(Parameter order: TRIGpin, TRIGlocationGPIOGroup, ECHOpin, ECHOlocationGPIOGroup)
    //    uint32_t d = UltraSound_get_dis(GPIO_PIN_3, GPIOA, GPIO_PIN_2, GPIOA);
    //    if (d < shortest_d && d != 0)
    //    {
    //      HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
    //      HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_SET);
    //      HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
    //      __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_High); // set upPWMhigh time
    // #if US_DIST_SERIAL_ENABLE                                            /* When closed, the entire section will not be compiled and the serial port will not send any test data. */
    //      /* by ASCII The text is sent from a distance before the serial port assistant can see the readable number.
    //         It turns out that what is sent is the raw binary bytes (uint8_t)d，For example 50mm Will make 0x32，
    //         In text mode, it displays as a bunch of control characters/Garbled characters. */
    //      char msg[24];
    //      int len = sprintf(msg, "dis=%dmm\r\n", (int)d);
    //      uart_write(msg, (uint16_t)len); /* Not occupy HAL Lock transmission to avoid blocking serial port reception */
    // #endif                                /* US_DIST_SERIAL_ENABLE */
    //    }

    /* The serial port interrupt is only responsible for receiving data and setting flags. The real action (especially including HAL_Delay steering gear action)
       Put it in the main loop for execution, otherwise SysTick Priority lower than USART1，Interrupt HAL_Delay Will die and wait */
    if (cmd_ready)
    {
      cmd_ready = 0;
      RDC(rx_buffer); // callRDCFunction to process the received data
    }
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

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 1439;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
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
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);
}

/**
 * @brief TIM4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 1439;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);
}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, Trig_front_Pin | Echo_front_left_Pin | Echo_front_right_Pin | Echo_right_Pin | Trig_side_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, STBY_Pin | back_A01_Pin | back_A02_Pin | back_B01_Pin | back_B02_Pin | front_B01_Pin | front_B02_Pin | front_A01_Pin | front_A02_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : Echo_left_Pin */
  GPIO_InitStruct.Pin = Echo_left_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Echo_left_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Trig_front_Pin Echo_front_left_Pin Echo_front_right_Pin Echo_right_Pin
                           Trig_side_Pin */
  GPIO_InitStruct.Pin = Trig_front_Pin | Echo_front_left_Pin | Echo_front_right_Pin | Echo_right_Pin | Trig_side_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : STBY_Pin back_A01_Pin back_A02_Pin back_B01_Pin
                           back_B02_Pin front_B01_Pin front_B02_Pin front_A01_Pin
                           front_A02_Pin */
  GPIO_InitStruct.Pin = STBY_Pin | back_A01_Pin | back_A02_Pin | back_B01_Pin | back_B02_Pin | front_B01_Pin | front_B02_Pin | front_A01_Pin | front_A02_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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
