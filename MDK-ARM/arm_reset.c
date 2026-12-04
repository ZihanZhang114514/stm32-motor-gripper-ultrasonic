#include "func_var_define.h"
/*抓夹从松开到抓紧的函数*/
uint32_t reset_tim_channel = TIM_CHANNEL_4;
uint16_t d90_ccr_reset = 58;           // 90度对应的CCR值
uint16_t d180_ccr_reset = 92;          // 180度对应的CCR值
uint16_t d90d180_delay_ms_reset = 100; // 舵机转到90度和180度的延时

void arm_reset()
{
    //	//读取ccr寄存器值，判断是否需要抓紧，如果需要抓紧，则将舵机从松开位置转到抓紧位置
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    if (TIM1->CCR1 == arm_reset_CCR) // 如果舵机已经在松开位置，则不需要抓紧，直接返回
    {
        return;
    }

    /* 以“当前 CCR 值”作为起点：防止连续按同一个键时舵机会先冲到另一边再走回来 */
    uint16_t now_CCR = (uint16_t)__HAL_TIM_GET_COMPARE(arm_tim_pin, reset_tim_channel);

    if (now_CCR < arm_reset_CCR) // 脉宽需要变大，正向走
    {
        //		__HAL_TIM_SET_COMPARE(arm_tim_pin,reset_tim_channel,now_CCR+=10); //起始高速
        for (uint16_t i = now_CCR; i < arm_reset_CCR; i += arm_reset_crr_step)
        {
            if (i == d90_ccr_reset || i == d180_ccr_reset)
            {
                HAL_Delay(d90d180_delay_ms_reset);
                continue;
            }
            __HAL_TIM_SET_COMPARE(arm_tim_pin, reset_tim_channel, i);
            HAL_Delay(arm_reset_delay);
        }
    }
    else // 脉宽需要变小，反向走
    {
        //		__HAL_TIM_SET_COMPARE(arm_tim_pin,reset_tim_channel,now_CCR-=10); //起始高速
        for (uint16_t i = now_CCR; i > arm_reset_CCR; i -= arm_reset_crr_step)
        {
            if (i == d90_ccr_reset || i == d180_ccr_reset)
            {
                HAL_Delay(d90d180_delay_ms_reset);
                continue;
            }
            __HAL_TIM_SET_COMPARE(arm_tim_pin, reset_tim_channel, i);
            HAL_Delay(arm_reset_delay);
        }
    }

    __HAL_TIM_SET_COMPARE(arm_tim_pin, reset_tim_channel, arm_reset_CCR); // 补偿最后一格，精确落到目标角度
}
