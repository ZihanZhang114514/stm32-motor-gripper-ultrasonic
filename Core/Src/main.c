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
#include <stdio.h>           /* sprintf: 把距离转成可读文本再发送 */
#include "func_var_define.h" /* RDC() / Grip_*() 原型及全局变量 extern 声明 */
#include "UltraSound.h"      /* 超声波库(非阻塞): 循环里调用 UltraSound_get_dis(trig引脚, trig组, echo引脚, echo组) 拿 mm 距离 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* AIN1 / AIN2 已定义在 func_var_define.h 中，此处不再重复定义，避免宏重定义警告 */

/* ===================== 功能开关 =====================
 * 是否通过串口发送超声波最近一次测得的距离
 *
 *   1 = 开启(默认)：距离小于阈值时，除了启动电机，还会把距离打印到 USART1
 *   0 = 关闭      ：只测距 + 控制电机，不向串口发送任何测试数据
 *
 * 开启时串口助手波特率请设为 115200，输出格式如：dis=52mm
 * 以后想临时关掉这个调试输出，只改下面这一个数字即可。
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
/* 全局变量的“定义”只放在这里，其他文件通过 func_var_define.h 的 extern 声明访问 */
// 直流电机速度控制
uint16_t PWM_High = 60; // 高速时PWM CRR寄存器值
uint16_t PWM_Low = 10;  // 低速时PWM CRR寄存器值

uint8_t rx_buffer; // 串口接收缓冲区
// 句柄指针
UART_HandleTypeDef *huart_pin;         // 指向 huart1，供其他文件使用
TIM_HandleTypeDef *motor_tim_pin;      // 指向 htim2，供其他文件使用
TIM_HandleTypeDef *grip_tim_pin;       // 指向tim4
TIM_HandleTypeDef *arm_tim_pin;        // 指向tim1
TIM_HandleTypeDef *dump_track_tim_pin; // 指向tim4
// 抓夹控制变量（270du）
uint16_t grip_CCR = 25;    // 抓夹抓紧的角度(30)对应的CCR值
uint16_t release_CCR = 75; // 抓夹松开的角度(135)对应的CCR值
// 机械臂控制变量
uint16_t arm_flip_CCR = 100; // 机械臂翻过去的角度(270)
uint16_t arm_reset_CCR = 25; // 机械臂复位的角度(0)
// 翻斗控制变量(待定)
uint16_t dump_track_flip_CCR = 31;  // 翻斗翻过去的角度(15)
uint16_t dump_track_reset_CCR = 81; // 翻斗复位的角度(150)

// 各电机控制引脚
uint16_t front_A01 = front_A01_Pin; // 前轮控制板A01引脚
uint16_t front_A02 = front_A02_Pin; // 前轮控制板A02引脚
uint16_t front_B01 = front_B01_Pin; // 前轮控制板B01引脚
uint16_t front_B02 = front_B02_Pin; // 前轮控制板B02引脚
uint16_t back_A01 = back_A01_Pin;   // 后轮控制板A01引脚
uint16_t back_A02 = back_A02_Pin;   // 后轮控制板A02引脚
uint16_t back_B01 = back_B01_Pin;   // 后轮控制板B01引脚
uint16_t back_B02 = back_B02_Pin;   // 后轮控制板B02引脚
uint16_t stby = STBY_Pin;           // 电机控制板STBY引脚

volatile uint8_t cmd_ready = 0; // 串口命令到达标志：中断里置1，主循环里处理

// uint16_t grip_CCR = 75;         // 设置抓紧时的CCR寄存器值
// uint16_t release_CCR = 125;     // 设置松开时的CCR寄存器值

// main.c私有变量
uint16_t shortest_d = 100; // 避障所允许的最小距离
// 平滑函数配置
uint16_t grip_delay = 10;
uint16_t grip_crr_step = 1;
uint16_t arm_flip_delay = 40;
uint16_t arm_flip_crr_step = 1;
uint16_t arm_reset_delay = 30;
uint16_t arm_reset_crr_step = 1;
// 手动自动切换变量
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

#if US_DIST_SERIAL_ENABLE /* 以下两个发送函数只在需要串口打印距离时编译 */

/**
 * @brief  发送一个字节(直接写寄存器，不占用 HAL 的 huart->Lock)
 * @note   为什么不直接用 HAL_UART_Transmit()：
 *         它是阻塞发送，从进入到返回全程持有 huart->Lock。一旦在这段时间内
 *         串口有数据到达，接收中断回调里的 HAL_UART_Receive_IT() 会因为
 *         __HAL_LOCK 抢不到锁而直接 return HAL_BUSY，导致 RXNE 中断再也不被打开。
 *         表现就是“还能发，但发什么命令都没反应”。
 *         绕开 HAL 的锁之后，收发就不会再互相卡死。
 */
static void uart_put_byte(uint8_t b)
{
  uint32_t guard = 0x00100000U; /* 防止 UART 异常时死等 */

  while (((huart1.Instance->SR & USART_SR_TXE) == 0U) && (--guard != 0U))
  {
  }
  huart1.Instance->DR = (uint16_t)b;
}

/**
 * @brief  发送一段数据(发完等 TC，保证最后一字节真正发出)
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
 * @brief  供避障模块调试打印: 把一段文本发到 USART1(调试关闭时为空操作)
 * @note   放在这里是为了复用上面 uart_write() 的"绕开 HAL 锁"逻辑。
 *         声明在 func_var_define.h, 由 Ultrasound_obstacle_avoidance.c 调用。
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
  // 全局变量赋值语句
  huart_pin = &huart1; // 将全局变量 huart_pin 指向 huart1 的地址，以便在其他函数中使用

  motor_tim_pin = &htim2;      // 将全局变量 motor_tim_pin 指向 htim2 的地址，以便在其他函数中使用
  grip_tim_pin = &htim4;       // 控制抓夹舵机定时器的句柄
  arm_tim_pin = &htim1;        // 控制机械臂
  dump_track_tim_pin = &htim4; // 控制翻斗

  HAL_TIM_PWM_Start(motor_tim_pin, TIM_CHANNEL_1);      // 开启TIM2第一通道PWM输出（左前轮 PA0）
  HAL_TIM_PWM_Start(motor_tim_pin, TIM_CHANNEL_2);      // 开启TIM2第二通道PWM输出（右前轮 PA1）
  HAL_TIM_PWM_Start(grip_tim_pin, TIM_CHANNEL_2);       // 开启TIM4第二通道PWM输出（抓夹 PB7）
  HAL_TIM_PWM_Start(arm_tim_pin, TIM_CHANNEL_4);        // 开启TIM1第4通道PWM输出（机械臂）
  HAL_TIM_PWM_Start(dump_track_tim_pin, TIM_CHANNEL_3); // 开启TIM4第3通道PWM输出（翻斗）
  // ARR100

  HAL_UART_Receive_IT(huart_pin, &rx_buffer, 1); // 开启串口接收中断（注意要传地址）

  // 舵机复位
  __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, release_CCR);                // 先让抓夹松开
	arm_reset();               // 先让机械臂复位
  __HAL_TIM_SET_COMPARE(dump_track_tim_pin, TIM_CHANNEL_3, dump_track_reset_CCR); // 先让翻斗复位
  HAL_Delay(500);                                                                 // 等待舵机动作完成

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (if_auto == 1)
    {

      UOA(); // 超声波避障函数
    }

    // 测距避障测试(参数顺序: TRIG引脚, TRIG所在GPIO组, ECHO引脚, ECHO所在GPIO组)
    //    uint32_t d = UltraSound_get_dis(GPIO_PIN_3, GPIOA, GPIO_PIN_2, GPIOA);
    //    if (d < shortest_d && d != 0)
    //    {
    //      HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
    //      HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_SET);
    //      HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
    //      __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_High); // 设置PWM高电平时间
    // #if US_DIST_SERIAL_ENABLE                                            /* 关闭时这里整段不编译，串口不发送任何测试数据 */
    //      /* 以 ASCII 文本发送距离，串口助手才能看到可读数字。
    //         原来发送的是原始二进制字节 (uint8_t)d，例如 50mm 会发 0x32，
    //         在文本模式下就显示成一堆控制字符/乱码。 */
    //      char msg[24];
    //      int len = sprintf(msg, "dis=%dmm\r\n", (int)d);
    //      uart_write(msg, (uint16_t)len); /* 不占 HAL 锁的发送，避免阻塞串口接收 */
    // #endif                                /* US_DIST_SERIAL_ENABLE */
    //    }

    /* 串口中断只负责收数据并置标志，真正的动作（尤其含 HAL_Delay 的舵机动作）
       放到主循环里执行，否则 SysTick 优先级低于 USART1，中断里 HAL_Delay 会死等 */
    if (cmd_ready)
    {
      cmd_ready = 0;
      RDC(rx_buffer); // 调用RDC函数处理接收到的数据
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
