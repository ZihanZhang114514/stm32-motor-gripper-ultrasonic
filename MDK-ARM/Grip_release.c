#include "func_var_define.h"
/*The function of the gripper from grasping to releasing*/
void Grip_release()
{
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,GPIO_PIN_RESET);

    // readccrRegister value to determine whether it needs to be released. If it needs to be released, turn the servo from the grasping position to the releasing position.
    if (TIM4->CCR2 == release_CCR)
    {
        return;
    }

    /* by“current CCR value”As a starting point: I used to write to death from grip_CCR start,
       Therefore, when the same key is pressed continuously, the servo will rush to the other side and then come back. */
    uint16_t now_CCR = (uint16_t)__HAL_TIM_GET_COMPARE(grip_tim_pin, TIM_CHANNEL_2);

    if (now_CCR < release_CCR) // The pulse width needs to be larger and move forward
    {
        for (uint16_t i = now_CCR; i < release_CCR; i+=grip_crr_step)
        {
            __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, i);
            HAL_Delay(grip_delay);
        }
    }
    else // The pulse width needs to be smaller and run in the opposite direction.
    {
        for (uint16_t i = now_CCR; i > release_CCR; i-=grip_crr_step)
        {
            __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, i);
            HAL_Delay(grip_delay);
        }
    }

    __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, release_CCR); // Compensate the last frame and accurately fall to the target angle
}
