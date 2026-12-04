#include "func_var_define.h"

/*电机转到方向控制*/
/*舵机控制*/

/* ============ 蓝牙两字节命令：0xFA / 0xFB + 一个参数字节 ============
 * 串口是“收 1 个字节就进一次中断”的模式（HAL_UART_Receive_IT(..., 1)），
 * 主循环收到一个字节就调用一次 RDC()。
 * 所以 0xFA 和它后面那个数据字节是分两次调用进来的，必须用小状态机
 * 把这两个字节配成一对：
 *
 *   第 1 个字节 0xFA  -> 只记下来（pwm_cmd_pending = 0xFA），什么都不做
 *   第 2 个字节 数据  -> 拿数据改对应 PWM，然后清掉 pending
 *
 * 反面教材（原来的写法）：直接在 case 0xFA 里写 *p = rx_buffer。
 * 此刻 rx_buffer 里装的正是 0xFA 自己（250），结果是 PWM 被设成 250，
 * 而真正想发的那个数据字节落进 default 被丢掉，命令永远“不对”。
 *
 * 注意：这个协议没有长度字段，所以 0xFA / 0xFB 后面必须紧跟参数字节。
 * 如果单独发一个 0xFA 就停手，那么下一条单字节命令会被当成参数吃掉。
 * ================================================================== */
static uint8_t pwm_cmd_pending = 0U; /* 0 = 当前不在等待参数字节 */
uint8_t if_high = 1U;                // 1U表低速，0U表高速
uint8_t if_grip_griped = 0U;         // 1U表抓紧，0U表松开
uint8_t if_arm_fliped = 0U;          // 1U表翻过去，0U表回正
uint8_t if_dump_track_fliped = 0U;   // 1U表翻过去，0U表回正

/**
 * @brief  把 0..255 的参数钳到 PWM 定时器真正能用的范围
 * @note   TIM2 的 ARR = 99，CCR 超过 ARR 只会得到 100% 占空比。
 *         钳一下让行为可预期，也保护电机驱动板。
 */
static uint16_t PWM_Duty_Clamp(uint8_t value)
{
    uint16_t arr = (uint16_t)(motor_tim_pin->Instance->ARR);

    return (value > arr) ? arr : (uint16_t)value;
}

/* ============ 抓夹舵机微调：0xC1 顺时针 / 0xC2 逆时针，各转约 10 度 ============
 * TIM4 的 CCR2 控制抓夹舵机（PB7）。脉宽越大角度越大：
 *   release_CCR = 75 对应约 135 度，grip_CCR = 25 对应约 30 度，
 *   即 50 个 CCR 单位 ≈ 105 度，故 10 度 ≈ 4.8 个 CCR 单位，取整为 5。
 * 下面用「步进 + HAL_Delay」平滑转动，和 Grip_grip_grip() 的做法一致。
 * 如果实际转角和 10 度有偏差，只需改 GRIP_ROTATE_STEP_CCR 这一个值。
 * ============================================================================ */
#define GRIP_ROTATE_STEP_CCR (5U) /* 每次命令转动的 CCR 步数，约等于 10 度 */

/**
 * @brief  让抓夹舵机在当前角度基础上再转 step 个 CCR 单位
 * @param  delta 带符号步数：正数 = 角度增大（逆时针），负数 = 角度减小（顺时针）
 * @note   以“当前 CCR”为起点做相对移动，连续按同一个键会一直转下去。
 */
static void Grip_Rotate_Step(int16_t delta)
{
    if (delta == 0)
    {
        return;
    }

    int32_t now = (int32_t)__HAL_TIM_GET_COMPARE(grip_tim_pin, TIM_CHANNEL_2);
    int32_t arr = (int32_t)(grip_tim_pin->Instance->ARR); /* TIM4 的 ARR = 999 */
    int32_t target = now + delta;

    if (target < 0)
        target = 0;
    if (target > arr)
        target = arr;
    if (target == now)
        return; /* 已到边界，没得转 */

    if (target > now) /* 角度增大 */
    {
        for (int32_t i = now + 1; i <= target; i++)
        {
            __HAL_TIM_SET_COMPARE(grip_tim_pin, TIM_CHANNEL_2, (uint32_t)i);
            HAL_Delay(grip_delay);
        }
    }
    else /* 角度减小 */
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
    /* ---------- 第一优先级：上一字节是 0xFA / 0xFB，本字节是参数 ---------- */
    if (pwm_cmd_pending != 0U)
    {
        uint8_t cmd = pwm_cmd_pending;
        pwm_cmd_pending = 0U;

        if (cmd == 0xFA)
        {
            *p_front_left_PWM = PWM_Duty_Clamp(direct_var); /* 改左前轮占空比 */
        }
        else
        {
            *p_front_right_PWM = PWM_Duty_Clamp(direct_var); /* 改右前轮占空比 */
        }

        Direction_PWM_Apply(); /* 立刻写进 CCR，电机正在转也能马上看到变化 */
        return;
    }

    switch (direct_var)
    {

    case 0xA1:
        Direction_control(4, if_high); // 左移
        break;
    case 0xA2:
        Direction_control(5, if_high); // 右移
        break;
    case 0xAA:
        if (if_auto == 0)
        {
            if_auto = 1; // 切换到自动模式
        }
        else
        {
            if_auto = 0; // 切换到手动模式
        }

        break;

    case 0xBB: // 切换高低速
        if (if_high == 0U)
            if_high = 1U;
        else
            if_high = 0U;
        break;

    case 0xAF:
        Direction_control(7, if_high); // 停止
        break;

    case 0x01:                         // 正转高速
                                       //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
                                       //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
                                       //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
                                       //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_High); // 设置PWM高电平时间
        Direction_control(1, if_high); // 直行
        break;

    case 0x02: // 正转低速
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_SET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_Low); // 设置PWM高电平时间
        Direction_control(2, if_high); // 左转
        break;

    case 0x03: // 反转高速
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_High); // 设置PWM高电平时间
        Direction_control(3, if_high); // 右转
        break;

    case 0x04: // 反转低速
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_SET); // 置STBY引脚为高电平，使能驱动板
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_SET);
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_Low); // 设置PWM高电平时间
        Direction_control(4, if_high); // 左移
        break;

    case 0x05: // 停止
        //        __HAL_TIM_SET_COMPARE(motor_tim_pin, TIM_CHANNEL_1, PWM_Low); // 设置PWM高电平时间
        //        HAL_GPIO_WritePin(GPIOB, STBY, GPIO_PIN_RESET);               // 置STBY引脚为低电平，失能驱动板
        //        HAL_GPIO_WritePin(GPIOB, AIN1, GPIO_PIN_RESET);
        //        HAL_GPIO_WritePin(GPIOB, AIN2, GPIO_PIN_RESET);
        Direction_control(6, if_high); // 后退
        break;

    case 0x06: // 抓夹抓紧/松开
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

    case 0x07: // 抓夹松开
        Grip_release();
        break;

        //	//test
        //	case 0x08:
        //		Direction_control(1);
        //
        //	case 0x09:
        //		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,GPIO_PIN_RESET);

    case 0x08: // 机械臂翻过去/回正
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
    case 0x09: // 机械臂复位
        arm_reset();
        //__HAL_TIM_SET_COMPARE(arm_tim_pin, TIM_CHANNEL_4, arm_reset_CCR);
        break;
    case 0x0A: // 翻斗翻过去/复位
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
    case 0x0B: // 翻斗复位
        __HAL_TIM_SET_COMPARE(dump_track_tim_pin, TIM_CHANNEL_3, dump_track_reset_CCR);
        break;

    case 0xC1: // 抓夹舵机顺时针转约 10 度（CCR 减小）
        Grip_Rotate_Step(-(int16_t)GRIP_ROTATE_STEP_CCR);
        break;

    case 0xC2: // 抓夹舵机逆时针转约 10 度（CCR 增大）
        Grip_Rotate_Step((int16_t)GRIP_ROTATE_STEP_CCR);
        break;

    case 0xFA:                  // 改左前轮PWM：本字节只是命令，后面还要跟 1 字节参数
        pwm_cmd_pending = 0xFA; // 只记录，真正的赋值等下一个字节到了再做
        break;

    case 0xFB: // 改右前轮PWM：后面还要跟 1 字节参数
        pwm_cmd_pending = 0xFB;
        break;

    default:
        break;
    }
}