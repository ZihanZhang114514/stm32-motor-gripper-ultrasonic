#include "func_var_define.h"

/*电机转到方向控制*/
/*舵机控制*/
void RDC(uint8_t direct_var)
{
    switch (direct_var)
    {
    case 0x01:                                        // 正转高速
        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(tim_pin, TIM_CHANNEL_1, PWM_High); // 设置PWM高电平时间
        break;

    case 0x02:                                        // 正转低速
        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(tim_pin, TIM_CHANNEL_1, PWM_Low); // 设置PWM高电平时间
        break;

    case 0x03:                                        // 反转高速
        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(tim_pin, TIM_CHANNEL_1, PWM_High); // 设置PWM高电平时间
        break;

    case 0x04:                                        // 反转低速
        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(tim_pin, TIM_CHANNEL_1, PWM_Low); // 设置PWM高电平时间
        break;

    case 0x05:                                                  // 停止
        __HAL_TIM_SET_COMPARE(tim_pin, TIM_CHANNEL_1, PWM_Low); // 设置PWM高电平时间
        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_RESET);         // 置STBY引脚为低电平，失能驱动板
        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
        break;

    case 0x06: //抓夹抓紧
        Grip_grip_grip();
        break;

    case 0x07: //抓夹松开
        Grip_release();
        break;

    default:
        break;
    }
}