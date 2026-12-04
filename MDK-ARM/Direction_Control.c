#include "func_var_define.h"
uint32_t front_left_tim_channel = TIM_CHANNEL_1;  // TIM2_CH1 -> PA0 left front wheel
uint32_t front_right_tim_channel = TIM_CHANNEL_2; // TIM2_CH2 -> PA1 right front wheel
//high gear
uint32_t left_PWM = 60;					  // RevolverPWMhigh time
uint32_t right_PWM = 60;					  // right wheelPWMhigh time
uint32_t round_PWM = 30;					  // spin in circlesPWMhigh time
//low gear
uint32_t left_PWM_low = 25;					  // RevolverPWMhigh time
uint32_t right_PWM_low = 25;					  // right wheelPWMhigh time
uint32_t round_PWM_low = 25;					  // spin in circlesPWMhigh time
// Create two pointers so that the Bluetooth serial port response function can change it
uint32_t *p_front_left_PWM = &left_PWM;
uint32_t *p_front_right_PWM = &right_PWM;

/**
 * @brief  Bundle left_PWM / right_PWM Write immediately TIM2 of CCR1 / CCR2
 * @note   Why you need it:
 *         When Bluetooth adjusts the duty cycle online, only the left_PWM This variable is not enough,
 *         The variable value will be passed to the next time Direction_control() will be written in CCR。
 *         Without this function, it will appear“A command was issued but the motor speed did not change.”，
 *         You must send another random direction command to take effect.
 *         Put here“Change value”and“write hardware”Take it apart and the changes will take effect immediately.
 */
void Direction_PWM_Apply(void)
{
	__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, left_PWM);
	__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, right_PWM);
}

void Direction_control(int direct_var,uint8_t if_high)
{
	switch (direct_var)
	{
	case 1: // straight
		// test
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
		// Left front wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_SET);
		// Right front wheel rotates forward
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_SET);
		// Left rear wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_SET);
		// Right rear wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_SET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, left_PWM);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, right_PWM); // Set up right front wheelPWMhigh time
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, left_PWM_low);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, right_PWM_low); // Set up right front wheelPWMhigh time
		}

		break;

	case 2:											  // Turn left
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
		// Left front wheel reverse
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_RESET);
		// Right front wheel rotates forward
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_SET);
		// left rear wheel reverse
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_RESET);
		// Right rear wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_SET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // Set up right front wheelPWMhigh time
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // Set up right front wheelPWMhigh time
		}
		break;

	case 3:											  // Turn right
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
		// Left front wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_SET);
		// Right front wheel reverse
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_RESET);
		// Left rear wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_SET);
		// Right rear wheel reverse
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_RESET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // Set up right front wheelPWMhigh time
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // Set up right front wheelPWMhigh time
		}
		break;

	case 4:											  // Shift left
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
		// Left front wheel reverse
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_RESET);
		// Right front wheel rotates forward
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_SET);
		// Left rear wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_SET);
		// Right rear wheel reverse
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_RESET);
if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // Set up right front wheelPWMhigh time
		}
		else
		{
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);  // Set up left front wheelPWMhigh time
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // Set up right front wheelPWMhigh time
			
		}
		break;

	case 5:											  // Move right
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
		// Left front wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_SET);
		// Right front wheel reverse
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_RESET);
		// left rear wheel reverse
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_RESET);
		// Right rear wheel forward rotation
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_SET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // Set up right front wheelPWMhigh time
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // Set up right front wheelPWMhigh time
		}
		break;

	case 6:											  // Back
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
		// Left front wheel reverse
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_RESET);
		// Right front wheel reverse
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_RESET);
		// left rear wheel reverse
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_RESET);
		// Right rear wheel reverse
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_RESET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // Set up right front wheelPWMhigh time
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// Set up left front wheelPWMhigh time
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // Set up right front wheelPWMhigh time
		}
		break;

	case 7:												// stop
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_RESET); // setSTBYThe pin is low, turning off the driver board
	
		//set all low
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_RESET);

		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_RESET);

		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_RESET);

		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_RESET);

		if(if_high==1U)
		{
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, 0);  // Set up left front wheelPWMhigh time
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, 0); // Set up right front wheelPWMhigh time
		}
		else
		{
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, 0);  // Set up left front wheelPWMhigh time
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, 0); // Set up right front wheelPWMhigh time
		}
		//__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, PWM_Low); // set upPWMlow level time
		break;
	}
}
