#include "func_var_define.h"

/*Motor turns to direction control*/
/*Servo control*/

/* ============ Bluetooth two-byte command:0xFA / 0xFB + a parameter byte ============
 * The serial port is“receive 1 Interrupt once every byte”mode (HAL_UART_Receive_IT(..., 1)），
 * The main loop is called once after receiving a byte. RDC()。
 * so 0xFA The data byte behind it is called in two times, and a small state machine must be used.
 * Match these two bytes into a pair:
 *
 *   No. 1 bytes 0xFA  -> Just write it down (pwm_cmd_pending = 0xFA），do nothing
 *   No. 2 bytes of data  -> Get the data and change the corresponding PWM，Then clear it pending
 *
 * Negative teaching material (original writing): directly in case 0xFA written in *p = rx_buffer。
 * now rx_buffer It contains exactly 0xFA Own(250），turn out PWM is set to 250，
 * And the data byte you really want to send falls into default To be thrown away, the order is forever“wrong”。
 *
 * NOTE: This protocol has no length field, so 0xFA / 0xFB It must be followed by parameter bytes.
 * If you send one separately 0xFA Just stop, then the next single-byte command will be eaten as a parameter.
 * ================================================================== */
static uint8_t pwm_cmd_pending = 0U; /* 0 = Not currently waiting for parameter bytes */
uint8_t if_high = 1U;                // 1UIndicates low speed,0Utable high speed
uint8_t if_grip_griped = 0U;         // 1UHold on tight,0Uwatch loosen
uint8_t if_arm_fliped = 0U;          // 1UTurn over the watch,0UReturn to form
uint8_t if_dump_track_fliped = 0U;   // 1UTurn over the watch,0UReturn to form

/**
 * @brief  Bundle 0..255 The parameters of PWM The range in which the timer can really be used
 * @note   TIM2 of ARR = 99，CCR Exceed ARR will only get 100% duty cycle.
 *         Clamping it makes the behavior predictable and also protects the motor driver board.
 */
static uint16_t PWM_Duty_Clamp(uint8_t value)
{
    uint16_t arr = (uint16_t)(motor_tim_pin->Instance->ARR);

    return (value > arr) ? arr : (uint16_t)value;
}

/* ============ Grapple servo fine adjustment:0xC1 clockwise / 0xC2 Counterclockwise, each turn 10 Spend ============
 * TIM4 of CCR2 Control the gripper servo (PB7）。The larger the pulse width, the larger the angle:
 *   release_CCR = 75 Corresponding approx. 135 Spend,grip_CCR = 25 Corresponding approx. 30 Spend,
 *   Right now 50 indivual CCR unit ≈ 105 degree, so 10 Spend ≈ 4.8 indivual CCR unit, rounded to 5。
 * Use "stepping" below + HAL_Delay」smooth rotation, and Grip_grip_grip() The approach is consistent.
 * If the actual corner sum 10 There is a deviation in the degree, just change it GRIP_ROTATE_STEP_CCR This value.
 * ============================================================================ */
#define GRIP_ROTATE_STEP_CCR (5U) /* Each command rotates CCR number of steps, approximately equal to 10 Spend */

/**
 * @brief  Let the gripper servo rotate based on the current angle. step indivual CCR unit
 * @param  delta Signed step count: positive number = Increasing angle (counterclockwise), negative = Angle decreases (clockwise)
 * @note   by“current CCR”To move relative to the starting point, pressing the same key continuously will continue to rotate.
 */
static void Grip_Rotate_Step(int16_t delta)
{
    if (delta == 0)
    {
        return;
    }

    int32_t now = (int32_t)__HAL_TIM_GET_COMPARE(grip_tim_pin, TIM_CHANNEL_2);
    int32_t arr = (int32_t)(grip_tim_pin->Instance->ARR); /* TIM4 of ARR = 999 */
    int32_t target = now + delta;

    if (target < 0)
        target = 0;
    if (target > arr)
        target = arr;
    if (target == now)
        return; /* We've reached the border and can't turn around. */

    if (target > now) /* Angle increases */
    {
        for (int32_t i = now + 1; i <= target; i++)
        {
            __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, (uint32_t)i);
            HAL_Delay(grip_delay);
        }
    }
    else /* Angle decreases */
    {
        for (int32_t i = now - 1; i >= target; i--)
        {
            __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, (uint32_t)i);
            HAL_Delay(grip_delay);
        }
    }
}

void RDC(uint8_t direct_var)
{
    /* ---------- First priority: the previous byte is 0xFA / 0xFB，This byte is a parameter ---------- */
    if (pwm_cmd_pending != 0U)
    {
        uint8_t cmd = pwm_cmd_pending;
        pwm_cmd_pending = 0U;

        if (cmd == 0xFA)
        {
            *p_front_left_PWM = PWM_Duty_Clamp(direct_var); /* Change left front wheel duty cycle */
        }
        else
        {
            *p_front_right_PWM = PWM_Duty_Clamp(direct_var); /* Change the duty cycle of the right front wheel */
        }

        Direction_PWM_Apply(); /* Write immediately CCR，You can see changes immediately even when the motor is rotating. */
        return;
    }

    switch (direct_var)
    {

    case 0xA1:
        Direction_control(4, if_high); // Shift left
        break;
    case 0xA2:
        Direction_control(5, if_high); // Move right
        break;
    case 0xAA:
        if (if_auto == 0)
        {
            if_auto = 1; // Switch to automatic mode
        }
        else
        {
            if_auto = 0; // Switch to manual mode
        }

        break;

    case 0xBB: // Switch high and low speed
        if (if_high == 0U)
            if_high = 1U;
        else
            if_high = 0U;
        break;

    case 0xAF:
        Direction_control(7, if_high); // stop
        break;

    case 0x01:                         // Forward high speed
                                       //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
                                       //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
                                       //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
                                       //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_High); // set upPWMhigh time
        Direction_control(1, if_high); // straight
        break;

    case 0x02: // Forward low speed
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_SET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_Low); // set upPWMhigh time
        Direction_control(2, if_high); // Turn left
        break;

    case 0x03: // reverse high speed
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_High); // set upPWMhigh time
        Direction_control(3, if_high); // Turn right
        break;

    case 0x04: // Reverse low speed
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // setSTBYThe pin is high level to enable the driver board
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_Low); // set upPWMhigh time
        Direction_control(4, if_high); // Shift left
        break;

    case 0x05: // stop
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_Low); // set upPWMhigh time
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_RESET);               // setSTBYThe pin is low level and the driver board is disabled.
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
        Direction_control(6, if_high); // Back
        break;

    case 0x06: // Grip grip/release
        if (if_grip_griped == 0U)
        {
            Grip_grip_grip();
            if_grip_griped = 1U;
        }
        else
        {
            Grip_release();
            if_grip_griped = 0U;
        }
        break;

    case 0x07: // Gripper released
        Grip_release();
        break;

        //	//test
        //	case 0x08:
        //		Direction_control(1);
        //
        //	case 0x09:
        //		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,GPIO_PIN_RESET);

    case 0x08: // The robotic arm turns over/Get back on track
        if (if_arm_fliped == 0U)
        {
            arm_flip();
            if_arm_fliped = 1U;
        }
        else
        {
            arm_reset();
            if_arm_fliped = 0U;
        }
        break;
    case 0x09: // Robotic arm reset
        arm_reset();
        //__HAL_TIM_SET_COMPARE(arm_tim_pin, TIM_CHANNEL_4, arm_reset_CCR);
        break;
    case 0x0A: // Tip over/reset
        if (if_dump_track_fliped == 0U)
        {
            __HAL_TIM_SET_COMPARE(dump_track_tim_pin, TIM_CHANNEL_3, dump_track_flip_CCR);
            if_dump_track_fliped = 1U;
        }
        else
        {
            __HAL_TIM_SET_COMPARE(dump_track_tim_pin, TIM_CHANNEL_3, dump_track_reset_CCR);
            if_dump_track_fliped = 0U;
        }
        break;
    case 0x0B: // Tip bucket reset
        __HAL_TIM_SET_COMPARE(dump_track_tim_pin, TIM_CHANNEL_3, dump_track_reset_CCR);
        break;

    case 0xC1: // The gripper servo rotates clockwise 10 Spend(CCR decrease)
        Grip_Rotate_Step(-(int16_t)GRIP_ROTATE_STEP_CCR);
        break;

    case 0xC2: // Clamp servo rotates counterclockwise 10 Spend(CCR increase)
        Grip_Rotate_Step((int16_t)GRIP_ROTATE_STEP_CCR);
        break;

    case 0xFA:                  // Change left front wheelPWM：This byte is just a command and must be followed by 1 Byte parameters
        pwm_cmd_pending = 0xFA; // Only record, the actual assignment will be done after the next byte arrives.
        break;

    case 0xFB: // Change right front wheelPWM：More to follow 1 Byte parameters
        pwm_cmd_pending = 0xFB;
        break;

    default:
        break;
    }
}
