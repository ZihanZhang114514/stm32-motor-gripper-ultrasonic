#include "func_var_define.h"
/*The function of the gripper from releasing to grasping*/
uint32_t flip_tim_channel = TIM_CHANNEL_4;
uint16_t d90_ccr_flip = 58;			   // 90degree corresponding toCCRvalue
uint16_t d180_ccr_filp = 92;		   // 180degree corresponding toCCRvalue
uint16_t d90d180_delay_ms_filp = 100; // Servo turns to90degree and180degree of delay

void arm_flip()
{
	//	//readccrRegister value to determine whether it needs to be grasped. If it needs to be grasped, turn the servo from the release position to the grasp position.
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
	if (TIM1->CCR1 == arm_flip_CCR)
	{
		return;
	}

	/* by“current CCR value”As a starting point: prevent the servo from rushing to the other side and then coming back when the same key is pressed continuously. */
	uint16_t now_CCR = (uint16_t)__HAL_TIM_GET_COMPARE(arm_tim_pin, flip_tim_channel);

	if (now_CCR < arm_flip_CCR) // The pulse width needs to be larger and move forward
	{
		//		__HAL_TIM_SET_COMPARE(arm_tim_pin,flip_	tim_channel,now_CCR+=10); //Starting high speed
		for (uint16_t i = now_CCR; i < arm_flip_CCR; i += arm_flip_crr_step)
		{
			if (i == d90_ccr_flip || i == d180_ccr_filp)
			{
				HAL_Delay(d90d180_delay_ms_filp);
				continue;
			}
			__HAL_TIM_SET_COMPARE(arm_tim_pin, flip_tim_channel, i);
			HAL_Delay(arm_flip_delay);
		}
	}
	else // The pulse width needs to be smaller and run in the opposite direction.
	{
		//		__HAL_TIM_SET_COMPARE(arm_tim_pin,flip_tim_channel,now_CCR-=10); //Starting high speed
		for (uint16_t i = now_CCR; i > arm_flip_CCR; i -= arm_flip_crr_step)
		{
			if (i == d90_ccr_flip || i == d180_ccr_filp)
			{
				HAL_Delay(d90d180_delay_ms_filp);
				continue;
			}
			__HAL_TIM_SET_COMPARE(arm_tim_pin, flip_tim_channel, i);
			HAL_Delay(arm_flip_delay);
		}
	}

	__HAL_TIM_SET_COMPARE(arm_tim_pin, flip_tim_channel, arm_flip_CCR); // Compensate the last frame and accurately fall to the target angle
}
