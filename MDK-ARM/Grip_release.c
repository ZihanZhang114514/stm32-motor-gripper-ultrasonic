#include "func_var_define.h"
/*抓夹从抓紧到松开的函数*/
void Grip_release()
{
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,GPIO_PIN_RESET);

    // 读取ccr寄存器值，判断是否需要松开，如果需要松开，则将舵机从抓紧位置转到松开位置
    if (TIM4->CCR2 == release_CCR)
    {
        return;
    }

    /* 以“当前 CCR 值”作为起点：以前写死从 grip_CCR 开始，
       所以连续按同一个键时舵机会先冲到另一边再走回来 */
    uint16_t now_CCR = (uint16_t)__HAL_TIM_GET_COMPARE(grip_tim_pin, TIM_CHANNEL_2);

    if (now_CCR < release_CCR) // 脉宽需要变大，正向走
    {
        for (uint16_t i = now_CCR; i < release_CCR; i+=grip_crr_step)
        {
            __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, i);
            HAL_Delay(grip_delay);
        }
    }
    else // 脉宽需要变小，反向走
    {
        for (uint16_t i = now_CCR; i > release_CCR; i-=grip_crr_step)
        {
            __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, i);
            HAL_Delay(grip_delay);
        }
    }

    __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, release_CCR); // 补偿最后一格，精确落到目标角度
}
