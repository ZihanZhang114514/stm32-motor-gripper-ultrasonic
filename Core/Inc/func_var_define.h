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
    extern TIM_HandleTypeDef *motor_tim_pin;
    extern TIM_HandleTypeDef *grip_tim_pin;       // 控制抓夹舵机定时器的句柄
    extern TIM_HandleTypeDef *arm_tim_pin;        // 控制机械臂的定时器的句柄
    extern TIM_HandleTypeDef *dump_track_tim_pin; // 控制翻斗舵机的定时器的句柄
    // 抓夹舵机角度
    extern uint16_t grip_CCR;             // 抓夹抓紧的角度（90du）对应的CCR值
    extern uint16_t release_CCR;          // 抓夹松开的角度（180du）对应的CCR值
    extern uint16_t arm_flip_CCR;         // 机械臂翻过去对应的角度对应的CCR值
    extern uint16_t arm_reset_CCR;        // 机械臂回正时对应的CCR值
    extern uint16_t dump_track_flip_CCR;  // 翻斗翻过去的角度对应的CCR值
    extern uint16_t dump_track_reset_CCR; // 翻斗复位的角度对应的CCR值
    extern volatile uint8_t cmd_ready;    // 串口命令到达标志：中断置1，主循环清零执行
    // 抓取舵机的延时和crr步长
    extern uint16_t grip_delay;
    extern uint16_t grip_crr_step;
    // 机械臂抬起时舵机的延时和crr步长
    extern uint16_t arm_flip_delay;
    extern uint16_t arm_flip_crr_step;
    // 机械臂复位时舵机的延时和crr步长
    extern uint16_t arm_reset_delay;
    extern uint16_t arm_reset_crr_step;

    // 各电机控制引脚（定义在 main.c 中）
    extern uint16_t front_A01; // 前轮控制板A01引脚
    extern uint16_t front_A02; // 前轮控制板A02引脚
    extern uint16_t front_B01; // 前轮控制板B01引脚
    extern uint16_t front_B02; // 前轮控制板B02引脚
    extern uint16_t back_A01;  // 后轮控制板A01引脚
    extern uint16_t back_A02;  // 后轮控制板A02引脚
    extern uint16_t back_B01;  // 后轮控制板B01引脚
    extern uint16_t back_B02;  // 后轮控制板B02引脚
    extern uint16_t stby;      // 电机控制板STBY引脚
    // 自动手动切换标志
    extern uint8_t if_auto;
    // 电机PWM高电平时间指针声明
    //  指针指向 Direction_Control.c 里的 front_left_PWM / front_right_PWM，
    //  蓝牙命令 0xFA / 0xFB 就是通过这两个指针改占空比的
    extern uint32_t *p_front_left_PWM;  // 左前轮占空比(TIM2_CH1 / PA0)
    extern uint32_t *p_front_right_PWM; // 右前轮占空比(TIM2_CH2 / PA1)

    void RDC(uint8_t direct_var);
    void Grip_grip_grip();
    void Grip_release();
    void Direction_control(int direct_var, uint8_t if_high);
    void Direction_PWM_Apply(void); // 把当前占空比立即写入 TIM2 的 CCR
    void arm_flip();
    void arm_reset();
    void UOA();
    void UOA_debug_print(const char *s, uint16_t len);
    /* USER CODE BEGIN EFP */

    /* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __FUNCS_H */
