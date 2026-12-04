#include "func_var_define.h"
uint32_t front_left_tim_channel = TIM_CHANNEL_1;  // TIM2_CH1 -> PA0 左前轮
uint32_t front_right_tim_channel = TIM_CHANNEL_2; // TIM2_CH2 -> PA1 右前轮
//高速档
uint32_t left_PWM = 60;					  // 左轮PWM高电平时间
uint32_t right_PWM = 60;					  // 右轮PWM高电平时间
uint32_t round_PWM = 30;					  // 转圈PWM高电平时间
//低速档
uint32_t left_PWM_low = 25;					  // 左轮PWM高电平时间
uint32_t right_PWM_low = 25;					  // 右轮PWM高电平时间
uint32_t round_PWM_low = 25;					  // 转圈PWM高电平时间
// 创建两个指针，让蓝牙串口响应函数可以改它
uint32_t *p_front_left_PWM = &left_PWM;
uint32_t *p_front_right_PWM = &right_PWM;

/**
 * @brief  把 left_PWM / right_PWM 立刻写进 TIM2 的 CCR1 / CCR2
 * @note   为什么需要它：
 *         蓝牙在线调占空比时，只改 left_PWM 这个变量是不够的，
 *         变量值要到下一次 Direction_control() 才会被写进 CCR。
 *         没这个函数就会出现“发了命令但电机转速没变”，
 *         必须再随便发一条方向命令才生效。
 *         这里把“改值”和“写硬件”拆开，改完立即生效。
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
	case 1: // 直行
		// test
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
		// 左前轮正转
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_SET);
		// 右前轮正转
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_SET);
		// 左后轮正转
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_SET);
		// 右后轮正转
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_SET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, left_PWM);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, right_PWM); // 设置右前轮PWM高电平时间
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, left_PWM_low);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, right_PWM_low); // 设置右前轮PWM高电平时间
		}

		break;

	case 2:											  // 左转
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
		// 左前轮反转
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_RESET);
		// 右前轮正转
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_SET);
		// 左后轮反转
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_RESET);
		// 右后轮正转
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_SET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // 设置右前轮PWM高电平时间
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // 设置右前轮PWM高电平时间
		}
		break;

	case 3:											  // 右转
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
		// 左前轮正转
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_SET);
		// 右前轮反转
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_RESET);
		// 左后轮正转
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_SET);
		// 右后轮反转
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_RESET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // 设置右前轮PWM高电平时间
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // 设置右前轮PWM高电平时间
		}
		break;

	case 4:											  // 左移
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
		// 左前轮反转
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_RESET);
		// 右前轮正转
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_SET);
		// 左后轮正转
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_SET);
		// 右后轮反转
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_RESET);
if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // 设置右前轮PWM高电平时间
		}
		else
		{
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);  // 设置左前轮PWM高电平时间
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // 设置右前轮PWM高电平时间
			
		}
		break;

	case 5:											  // 右移
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
		// 左前轮正转
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_SET);
		// 右前轮反转
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_RESET);
		// 左后轮反转
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_RESET);
		// 右后轮正转
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_SET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // 设置右前轮PWM高电平时间
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // 设置右前轮PWM高电平时间
		}
		break;

	case 6:											  // 后退
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
		// 左前轮反转
		HAL_GPIO_WritePin(GPIOB, front_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_A02, GPIO_PIN_RESET);
		// 右前轮反转
		HAL_GPIO_WritePin(GPIOB, front_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, front_B02, GPIO_PIN_RESET);
		// 左后轮反转
		HAL_GPIO_WritePin(GPIOB, back_A01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_A02, GPIO_PIN_RESET);
		// 右后轮反转
		HAL_GPIO_WritePin(GPIOB, back_B01, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, back_B02, GPIO_PIN_RESET);

		if(if_high==1U)
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM); // 设置右前轮PWM高电平时间
		}
		else
		{
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, round_PWM_low);	// 设置左前轮PWM高电平时间
		__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, round_PWM_low); // 设置右前轮PWM高电平时间
		}
		break;

	case 7:												// 停止
		HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_RESET); // 置STBY引脚为低电平，关闭驱动板
	
		//全部置低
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
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, 0);  // 设置左前轮PWM高电平时间
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, 0); // 设置右前轮PWM高电平时间
		}
		else
		{
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, 0);  // 设置左前轮PWM高电平时间
			__HAL_TIM_SET_COMPARE(motor_tim_pin, front_right_tim_channel, 0); // 设置右前轮PWM高电平时间
		}
		//__HAL_TIM_SET_COMPARE(motor_tim_pin, front_left_tim_channel, PWM_Low); // 设置PWM低电平时间
		break;
	}
}