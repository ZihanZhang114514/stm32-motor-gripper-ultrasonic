/**
 ******************************************************************************
 * @file    UltraSound.c
 * @brief   HY-SRF05 超声波测距库(STM32F1 + HAL) —— 非阻塞版
 * @note    对外只需要 UltraSound_get_dis(trig_pin, trig_port,
 *          echo_pin, echo_port): 非阻塞, 循环里调用即可。
 *          原理: TRIG 发 >=10us 高脉冲 -> 模块发波 -> ECHO 高电平宽度就是
 *                超声波往返时间(us) -> 距离 = 往返时间 x 0.17mm
 ******************************************************************************
 */
#include "UltraSound.h"

/* Private typedef -----------------------------------------------------------*/
/** 测距状态机: 每被 get_dis() 调用一次就推进一点, 绝不阻塞 */
typedef enum
{
    US_ST_IDLE = 0,  /* 空闲: 等间隔时间到, 准备发下一次 TRIG */
    US_ST_WAIT_HIGH, /* 已发 TRIG, 等 ECHO 上升沿 */
    US_ST_MEASURING  /* ECHO 已变高, 正在量脉宽 */
} US_State_t;

/* Private variables ---------------------------------------------------------*/
static TIM_HandleTypeDef hus_tim; /* 1us 时基定时器句柄 */
static uint8_t us_inited = 0U;    /* 0 = 还没初始化(首次调用时自动初始化) */
static US_State_t us_state = US_ST_IDLE;
static uint32_t us_last_trig_tick = 0U; /* 上一次发 TRIG 的 ms 时刻(限流间隔用) */
static uint32_t us_trig_tick = 0U;      /* 本轮发 TRIG 的 ms 时刻(超时基准) */
static uint16_t us_width_start = 0U;    /* 本轮 ECHO 上升沿的 us 计数值 */
static uint32_t us_result = 0U;         /* 最近一次已完成的距离(mm), 0 = 无效 */
static uint8_t us_result_new = 0U;      /* 1 = 有新的完成结果待读取(配合 UltraSound_result_ready) */

/* 本轮测距实际使用的引脚(发 TRIG 时由参数保存, 测量过程中固定不变) */
static GPIO_TypeDef *us_trig_port = NULL;
static uint16_t us_trig_pin = 0U;
static GPIO_TypeDef *us_echo_port = NULL;
static uint16_t us_echo_pin = 0U;

/* Private function prototypes -----------------------------------------------*/
static uint32_t us_tim_clock(void);
static uint16_t us_counter(void);
static void us_delay(uint32_t us);
static uint32_t us_calc_mm(uint16_t width_us);
static void us_gpio_clk_enable(GPIO_TypeDef *port);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief  取得时基定时器的输入时钟频率
 * @note   APB1 预分频系数不为 1 时, 定时器时钟 = PCLK1 x 2
 *         (本工程 PCLK1 = 36MHz, 所以 TIM3 时钟 = 72MHz)
 * @retval 定时器输入时钟, 单位 Hz
 */
static uint32_t us_tim_clock(void)
{
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();

    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
    {
        pclk *= 2U; /* APB1 预分频 >= 2 时, 定时器时钟翻倍 */
    }

    return pclk;
}

/**
 * @brief  读时基计数器当前值
 * @retval 计数值, 1 个计数 = 1us(16 位, 约 65.5ms 回绕一次)
 */
static uint16_t us_counter(void)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(&hus_tim);
}

/**
 * @brief  微秒级忙等延时
 * @param  us 需要延时的微秒数(本库最长只用到 12us)
 * @note   计数由硬件累加, 即使被其它中断打断也不会影响延时长度
 */
static void us_delay(uint32_t us)
{
    uint16_t start = us_counter();
    uint16_t ticks = (uint16_t)us;
    uint16_t now;

    do
    {
        now = us_counter();
    } while ((uint16_t)(now - start) < ticks); /* 16 位减法天然处理回绕 */
}

/**
 * @brief  使能某个 GPIO 端口的时钟(按端口指针查表)
 * @param  port GPIO 端口基址指针, 如 GPIOA / GPIOB ...
 */
static void us_gpio_clk_enable(GPIO_TypeDef *port)
{
    if (port == GPIOA)
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    }
    else if (port == GPIOB)
    {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    }
    else if (port == GPIOC)
    {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    }
    else if (port == GPIOD)
    {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    }
#ifdef GPIOE
    else if (port == GPIOE)
    {
        __HAL_RCC_GPIOE_CLK_ENABLE();
    }
#endif
#ifdef GPIOF
    else if (port == GPIOF)
    {
        __HAL_RCC_GPIOF_CLK_ENABLE();
    }
#endif
#ifdef GPIOG
    else if (port == GPIOG)
    {
        __HAL_RCC_GPIOG_CLK_ENABLE();
    }
#endif
}

/**
 * @brief  把 ECHO 脉宽(us)换算成距离(mm), 超范围返回 0(无效)
 * @param  width_us ECHO 高电平宽度(us) = 超声波往返时间
 * @retval 距离(mm), 无效时返回 ULTRASOUND_INVALID_DISTANCE(0)
 */
static uint32_t us_calc_mm(uint16_t width_us)
{
    uint32_t mm;

    if ((width_us < US_MIN_ECHO_US) || (width_us > US_MAX_ECHO_US))
    {
        return ULTRASOUND_INVALID_DISTANCE;
    }

    /* 声速 340m/s = 0.34mm/us, 单程 = 往返 x 0.17, 即 mm = us x 17 / 100 */
    mm = ((uint32_t)width_us * 17U) / 100U;

    if ((mm < US_MIN_VALID_MM) || (mm > US_MAX_VALID_MM))
    {
        return ULTRASOUND_INVALID_DISTANCE;
    }

    return mm;
}

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  初始化超声波库(配置 1us 时基定时器)
 * @retval 1 = 成功, 0 = 定时器初始化失败
 */
uint8_t UltraSound_init(void)
{
    TIM_ClockConfigTypeDef clk = {0};
    uint32_t tim_clock;

    /* 时基定时器: 1MHz 自由运行计数器(不产生中断, 不占中断向量) */
    US_TIM_CLK_ENABLE();
    tim_clock = us_tim_clock();

    hus_tim.Instance = US_TIM;
    hus_tim.Init.Prescaler = (tim_clock / 1000000UL) - 1UL; /* 72MHz -> 1MHz, 1 计数 = 1us */
    hus_tim.Init.CounterMode = TIM_COUNTERMODE_UP;
    hus_tim.Init.Period = 0xFFFFU; /* 自由运行到满量程 */
    hus_tim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    hus_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&hus_tim) != HAL_OK)
    {
        return 0U;
    }

    clk.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&hus_tim, &clk) != HAL_OK)
    {
        return 0U;
    }

    if (HAL_TIM_Base_Start(&hus_tim) != HAL_OK) /* 启动计数, 不需要中断 */
    {
        return 0U;
    }

    /* 让第一次调用 get_dis() 就能立即触发(无需再等 US_MIN_INTERVAL_MS) */
    us_last_trig_tick = HAL_GetTick() - US_MIN_INTERVAL_MS;
    us_state = US_ST_IDLE;
    us_result = ULTRASOUND_INVALID_DISTANCE;
    us_result_new = 0U;
    us_inited = 1U;

    return 1U;
}

/**
 * @brief  非阻塞测距: 驱动状态机并返回最近一次已完成的距离
 * @param  trig_pin  TRIG 引脚号, 如 GPIO_PIN_3
 * @param  trig_port TRIG 所在的 GPIO 端口, 如 GPIOA
 * @param  echo_pin  ECHO 引脚号, 如 GPIO_PIN_2
 * @param  echo_port ECHO 所在的 GPIO 端口, 如 GPIOA
 * @retval 距离(mm), 无效/尚未测到 时返回 ULTRASOUND_INVALID_DISTANCE(0)
 */
uint32_t UltraSound_get_dis(uint16_t trig_pin, GPIO_TypeDef *trig_port,
                            uint16_t echo_pin, GPIO_TypeDef *echo_port)
{
    uint32_t now_tick;
    uint16_t width_us;
    GPIO_InitTypeDef gpio = {0};

    /* 0) 首次调用自动初始化, 使用者不用管 */
    if (us_inited == 0U)
    {
        if (UltraSound_init() == 0U)
        {
            return ULTRASOUND_INVALID_DISTANCE;
        }
    }

    now_tick = HAL_GetTick();

    /* 状态机: 每次调用只推进一步, 立即返回 */
    switch (us_state)
    {
    case US_ST_IDLE:
        /* 与上一次测距至少间隔 US_MIN_INTERVAL_MS, 防止回波串扰 */
        if ((now_tick - us_last_trig_tick) >= US_MIN_INTERVAL_MS)
        {
            /* 保存本轮使用的引脚, 测量过程中固定用这一组 */
            us_trig_port = trig_port;
            us_trig_pin = trig_pin;
            us_echo_port = echo_port;
            us_echo_pin = echo_pin;

            /* 配置引脚: TRIG 推挽输出, ECHO 浮空输入 */
            us_gpio_clk_enable(us_trig_port);
            us_gpio_clk_enable(us_echo_port);

            HAL_GPIO_WritePin(us_trig_port, us_trig_pin, GPIO_PIN_RESET);

            gpio.Pin = us_trig_pin;
            gpio.Mode = GPIO_MODE_OUTPUT_PP;
            gpio.Pull = GPIO_NOPULL;
            gpio.Speed = GPIO_SPEED_FREQ_HIGH; /* 12us 窄脉冲, 用高速档让边沿更陡 */
            HAL_GPIO_Init(us_trig_port, &gpio);

            gpio.Pin = us_echo_pin;
            gpio.Mode = GPIO_MODE_INPUT;
            gpio.Pull = GPIO_NOPULL;
            HAL_GPIO_Init(us_echo_port, &gpio);

            /* 发 TRIG 高脉冲(只有这 12us 是忙等) */
            HAL_GPIO_WritePin(us_trig_port, us_trig_pin, GPIO_PIN_SET);
            us_delay(US_TRIG_PULSE_US);
            HAL_GPIO_WritePin(us_trig_port, us_trig_pin, GPIO_PIN_RESET);

            us_trig_tick = now_tick;
            us_last_trig_tick = now_tick;
            us_state = US_ST_WAIT_HIGH;
        }
        break;

    case US_ST_WAIT_HIGH:
        if ((now_tick - us_trig_tick) >= US_ECHO_TIMEOUT_MS)
        {
            us_result = ULTRASOUND_INVALID_DISTANCE; /* 超时: 没有回波 */
            us_state = US_ST_IDLE;
            us_result_new = 1U;
        }
        else if (HAL_GPIO_ReadPin(us_echo_port, us_echo_pin) == GPIO_PIN_SET)
        {
            us_width_start = us_counter(); /* 上升沿: 记下起始时刻 */
            us_state = US_ST_MEASURING;
        }
        break;

    case US_ST_MEASURING:
        if (HAL_GPIO_ReadPin(us_echo_port, us_echo_pin) == GPIO_PIN_RESET)
        {
            width_us = (uint16_t)(us_counter() - us_width_start); /* 下降沿: 宽度到手 */
            us_result = us_calc_mm(width_us);
            us_state = US_ST_IDLE;
            us_result_new = 1U;
        }
        else if ((uint16_t)(us_counter() - us_width_start) >= US_MAX_ECHO_US)
        {
            us_result = ULTRASOUND_INVALID_DISTANCE; /* 超出量程 */
            us_state = US_ST_IDLE;
            us_result_new = 1U;
        }
        else if ((now_tick - us_trig_tick) >= US_ECHO_TIMEOUT_MS)
        {
            us_result = ULTRASOUND_INVALID_DISTANCE; /* 超时保护, 防止卡死 */
            us_state = US_ST_IDLE;
            us_result_new = 1U;
        }
        break;

    default:
        us_state = US_ST_IDLE;
        break;
    }

    return us_result;
}

/**
 * @brief  查询是否有"新的完成结果"待读取(配合多传感器轮询)
 * @param  out_mm 输出距离(mm); 没有新结果时不会写入
 * @retval 1 = 有新的完成结果(out_mm 已更新); 0 = 本次测量还没结束
 * @note   每调用一次 UltraSound_get_dis() 驱动状态机后, 再调用本函数,
 *         即可知道"当前这个传感器"是否已测完。结果读出即被清除,
 *         每个完成结果只报告一次, 供多传感器轮询时正确归属。
 */
uint8_t UltraSound_result_ready(uint32_t *out_mm)
{
    if (us_result_new == 0U)
    {
        return 0U;
    }

    us_result_new = 0U;
    if (out_mm != NULL)
    {
        *out_mm = us_result;
    }
    return 1U;
}
