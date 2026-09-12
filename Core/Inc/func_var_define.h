/**
 ******************************************************************************
 * @file    funcs.h
 * @brief   自定义功能模块函数声明
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __FUNCS_H
#define __FUNCS_H

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ------------------------------------------------------------------*/
/* stm32f1xx_hal.h 内部已包含 <stdint.h>，为 uint8_t / uint16_t / uint32_t 等
   标准整型提供定义，因此每个使用这些类型的模块都必须包含它（或直接包含 stdint.h） */
#include "stm32f1xx_hal.h"

    /* USER CODE BEGIN Includes */

    /* USER CODE END Includes */

    /* Private define ------------------------------------------------------------*/
    /* USER CODE BEGIN PD */
#define AIN1 GPIO_PIN_5
#define AIN2 GPIO_PIN_6
#define STBY GPIO_PIN_11

    /* USER CODE END PD */

    /* USER CODE BEGIN PV */
    /* 这里只做“声明”（extern），真正的“定义”放在 main.c 中。
       否则 main.c / RDC.c / serial_receive.c 都包含本头文件时，
       链接阶段会报 PWM_High / rx_buffer ... multiply defined */
    extern uint16_t PWM_High; // 高速时PWM CRR寄存器值
    extern uint16_t PWM_Low;  // 低速时PWM CRR寄存器值
    extern uint8_t rx_buffer; // 串口接收缓冲区
    extern UART_HandleTypeDef *huart_pin;
    extern TIM_HandleTypeDef *tim_pin;
    extern TIM_HandleTypeDef *grip_tim_pin; // 控制抓夹舵机定时器的句柄
    // 抓夹舵机角度
    extern uint16_t grip_CCR;          // 抓夹抓紧的角度（90du）对应的CCR值
    extern uint16_t release_CCR;       // 抓夹松开的角度（180du）对应的CCR值
    extern volatile uint8_t cmd_ready; // 串口命令到达标志：中断置1，主循环清零执行
	// 抓取舵机的延时和crr步长
	extern uint16_t grip_delay;
	extern uint16_t grip_crr_step;
	
    //
    /* USER CODE END PV */

    /* Exported functions prototypes ---------------------------------------------*/
    void RDC(uint8_t direct_var);
    void Grip_grip_grip();
    void Grip_release();
    /* USER CODE BEGIN EFP */

    /* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __FUNCS_H */
