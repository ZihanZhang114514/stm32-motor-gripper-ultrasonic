#include <func_var_define.h>
#include <main.h>
#include <UltraSound.h>
#include <stdio.h>
uint32_t shortest_dis = 300;             // 避障触发距离(mm), 按车宽/车速调整
uint32_t right_keep_dis = 50;           // 前方畅通时右方保持距离阈值(mm), 小于该值则左移拉开
uint32_t uoa_strafe_right_max_ms = 1500; // 连续右移超过该时长仍未清障 -> 判定为墙壁并右转(ms)
uint32_t left_dis = 0;                   // 左边距离
uint32_t front_left_dis = 0;             // 左前距离
uint32_t front_right_dis = 0;            // 右前距离
uint32_t right_dis = 0;                  // 右边距离

/* 判断某方向距离是否为"有效且过近"的障碍 */
static uint8_t is_blocked(uint32_t dis)
{
    return (dis != ULTRASOUND_INVALID_DISTANCE) && (dis < shortest_dis);
}

/* 轮询顺序: 左 -> 左前 -> 右前 -> 右 -> 决策, 每步都立即返回(非阻塞) */
typedef enum
{
    UOA_SENS_LEFT = 0,
    UOA_SENS_FRONT_LEFT,
    UOA_SENS_FRONT_RIGHT,
    UOA_SENS_RIGHT,
    UOA_DECIDE
} UOA_State_t;

/* 前方变畅通后, 继续平移多久再切回直行(ms), 给后轮留出离开障碍物的时间 */
#define UOA_CLEAR_DELAY_MS 600U

static uint8_t uoa_strafe_dir = 0;           /* 最近一次平移方向: 4=左移 5=右移 0=无 */
static uint32_t uoa_clear_until = 0U;        /* 前方畅通后继续保持平移的截止时刻(ms) */
static uint32_t uoa_strafe_right_since = 0U; /* 连续右移的起始时刻(ms), 0=未在计时 */
static uint8_t uoa_escape_dir = 0U;          /* 本回合避障锁定的平移方向: 4=左移 5=右移 0=未定 */

static void UOA_decide(void)
{
    uint8_t fl = is_blocked(front_left_dis);
    uint8_t fr = is_blocked(front_right_dis);
    uint8_t l = is_blocked(left_dis);  /* 正左方是否有障碍 */
    uint8_t r = is_blocked(right_dis); /* 正右方是否有障碍 */
    uint32_t now = HAL_GetTick();
    uint8_t dir = 1;

    if (fl || fr) /* 只要前方有障碍 */
    {
        if (r && l)
        {
            dir = 6;             /* 右、左都堵 -> 后退 */
            uoa_escape_dir = 0U; /* 重新选择避让方向 */
        }
        else if (r)
        {
            dir = 4;             /* 右边有障碍 -> 左移 */
            uoa_escape_dir = 4U; /* 锁定本回合向左避让, 不再摆回右移 */
        }
        else if (l)
        {
            dir = 5;             /* 左边有障碍 -> 右移 */
            uoa_escape_dir = 5U; /* 锁定本回合向右避让 */
        }
        else
        {
            /* 两侧都畅通、仅前方有障碍: 保持本回合已锁定的方向, 防止左右摆动 */
            if (uoa_escape_dir != 0U)
            {
                dir = uoa_escape_dir;
            }
            else
            {
                dir = 5; /* 默认优先右移 */
                uoa_escape_dir = 5U;
            }
        }

        /* 连续右移超过 uoa_strafe_right_max_ms 且前方两侧仍都堵 -> 判定为墙壁, 改右转 */
        if (dir == 5U)
        {
            if (fl && fr)
            {
                if (uoa_strafe_right_since == 0U)
                {
                    uoa_strafe_right_since = now;
                }
                else if ((int32_t)(now - uoa_strafe_right_since) >= (int32_t)uoa_strafe_right_max_ms)
                {
                    dir = 3; /* 右转 */
                }
            }
            else
            {
                uoa_strafe_right_since = 0U; /* 只堵一边, 普通障碍, 继续右移即可 */
            }
        }
        else
        {
            uoa_strafe_right_since = 0U; /* 没在右移 -> 清零计时 */
        }

        Direction_control(dir, 0U);
        uoa_strafe_dir = (dir == 4U || dir == 5U) ? dir : 0U;
        uoa_clear_until = 0U;
    }
    else /* 前方畅通 */
    {
        uoa_escape_dir = 0U;         /* 本次避障完成, 清除锁定的平移方向 */
        uoa_strafe_right_since = 0U; /* 前方已清障 -> 清零右移计时 */

        /* 新增: 右方距离保持 —— 前方无障时持续监测右边, 太近就左移拉开距离 */
        uint8_t right_too_close = (right_dis != ULTRASOUND_INVALID_DISTANCE) &&
                                  (right_dis < right_keep_dis);

        if (right_too_close)
        {
            Direction_control(4, 0U); /* 右边太近 -> 左移, 直到 right_dis >= right_keep_dis */
        }
        else
        {
            /* 正在平移的方向又遇到侧边障碍时, 提前结束延时, 直接直行 */
            uint8_t dir_blocked = (uoa_strafe_dir == 5U && r) || (uoa_strafe_dir == 4U && l);

            if (uoa_strafe_dir == 0U || dir_blocked)
            {
                Direction_control(1, 0U); /* 直行 */
                uoa_strafe_dir = 0U;
            }
            else if (uoa_clear_until == 0U)
            {
                uoa_clear_until = now + UOA_CLEAR_DELAY_MS; /* 刚变畅通, 开始计时 */
                Direction_control(uoa_strafe_dir, 0U);      /* 先保持平移 */
            }
            else if ((int32_t)(now - uoa_clear_until) < 0)
            {
                Direction_control(uoa_strafe_dir, 0U); /* 延时窗口内, 继续平移 */
            }
            else
            {
                Direction_control(1, 0U); /* 延时到, 后轮已离开 -> 直行 */
                uoa_strafe_dir = 0U;
            }
        }
    }

    /* 调试打印: 串口助手 115200, 每个决策周期打印一行 4 路距离 */
    {
        char msg[80];
        int len = sprintf(msg, "L=%d FL=%d FR=%d R=%d\r\n",
                          (int)left_dis, (int)front_left_dis,
                          (int)front_right_dis, (int)right_dis);
        UOA_debug_print(msg, (uint16_t)len);
    }
}

void UOA()
{
    static UOA_State_t state = UOA_SENS_LEFT;
    uint32_t d;

    switch (state)
    {
    case UOA_SENS_LEFT:
        UltraSound_get_dis(Trig_side_Pin, Trig_side_GPIO_Port, Echo_left_Pin, Echo_left_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            left_dis = d;
            state = UOA_SENS_FRONT_LEFT;
        }
        break;

    case UOA_SENS_FRONT_LEFT:
        UltraSound_get_dis(Trig_front_Pin, Trig_front_GPIO_Port, Echo_front_left_Pin, Echo_front_left_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            front_left_dis = d;
            state = UOA_SENS_FRONT_RIGHT;
        }
        break;

    case UOA_SENS_FRONT_RIGHT:
        UltraSound_get_dis(Trig_front_Pin, Trig_front_GPIO_Port, Echo_front_right_Pin, Echo_front_right_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            front_right_dis = d;
            state = UOA_SENS_RIGHT;
        }
        break;

    case UOA_SENS_RIGHT:
        UltraSound_get_dis(Trig_side_Pin, Trig_side_GPIO_Port, Echo_right_Pin, Echo_right_GPIO_Port);
        if (UltraSound_result_ready(&d))
        {
            right_dis = d;
            state = UOA_DECIDE;
        }
        break;

    case UOA_DECIDE:
    default:
        UOA_decide();
        state = UOA_SENS_LEFT;
        break;
    }
}