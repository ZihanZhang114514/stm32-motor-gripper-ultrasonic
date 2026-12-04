/**
 ******************************************************************************
 * @file    UltraSound.c
 * @brief   HY-SRF05 Ultrasonic ranging library(STM32F1 + HAL) —— non-blocking version
 * @note    Externally only UltraSound_get_dis(trig_pin, trig_port,
 *          echo_pin, echo_port): non-blocking, Just call it in the loop.
 *          principle: TRIG hair >=10us high pulse -> Module sends wave -> ECHO The high level width is
 *                Ultrasound round trip time(us) -> distance = Round trip time x 0.17mm
 ******************************************************************************
 */
#include "UltraSound.h"

/* Private typedef -----------------------------------------------------------*/
/** Ranging state machine: every quilt get_dis() Call once to advance a little, Never block */
typedef enum
{
    US_ST_IDLE = 0,  /* idle: Wait for the interval to expire, Prepare to post next time TRIG */
    US_ST_WAIT_HIGH, /* Sent TRIG, wait ECHO rising edge */
    US_ST_MEASURING  /* ECHO has become high, Measuring pulse width */
} US_State_t;

/* Private variables ---------------------------------------------------------*/
static TIM_HandleTypeDef hus_tim; /* 1us Time base timer handle */
static uint8_t us_inited = 0U;    /* 0 = Not initialized yet(Automatically initialized when first called) */
static US_State_t us_state = US_ST_IDLE;
static uint32_t us_last_trig_tick = 0U; /* Last post TRIG of ms time(For current limiting interval) */
static uint32_t us_trig_tick = 0U;      /* Issued this round TRIG of ms time(Timeout baseline) */
static uint16_t us_width_start = 0U;    /* This round ECHO rising edge us count value */
static uint32_t us_result = 0U;         /* Last distance traveled(mm), 0 = invalid */
static uint8_t us_result_new = 0U;      /* 1 = There are new completion results to be read(Cooperate UltraSound_result_ready) */

/* The pins actually used in this round of ranging(hair TRIG is saved by the parameter, Fixed during measurement) */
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
 * @brief  Get the input clock frequency of the time base timer
 * @note   APB1 The prescaler coefficient is not 1 hour, timer clock = PCLK1 x 2
 *         (This project PCLK1 = 36MHz, so TIM3 clock = 72MHz)
 * @retval Timer input clock, unit Hz
 */
static uint32_t us_tim_clock(void)
{
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();

    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
    {
        pclk *= 2U; /* APB1 prescaler >= 2 hour, timer clock doubled */
    }

    return pclk;
}

/**
 * @brief  Read the current value of the time base counter
 * @retval count value, 1 count = 1us(16 Bit, about 65.5ms Wrap around once)
 */
static uint16_t us_counter(void)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(&hus_tim);
}

/**
 * @brief  Microsecond level busy waiting delay
 * @param  us The number of microseconds required to delay(This library is only used for the longest time 12us)
 * @note   The count is accumulated by hardware, Even if it is interrupted by other interrupts, it will not affect the delay length.
 */
static void us_delay(uint32_t us)
{
    uint16_t start = us_counter();
    uint16_t ticks = (uint16_t)us;
    uint16_t now;

    do
    {
        now = us_counter();
    } while ((uint16_t)(now - start) < ticks); /* 16 Bit subtraction handles wraparound naturally */
}

/**
 * @brief  enable a GPIO port clock(Look up table by port pointer)
 * @param  port GPIO Port base address pointer, like GPIOA / GPIOB ...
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
 * @brief  Bundle ECHO pulse width(us)Convert to distance(mm), Return out of range 0(invalid)
 * @param  width_us ECHO High level width(us) = Ultrasound round trip time
 * @retval distance(mm), Return if invalid ULTRASOUND_INVALID_DISTANCE(0)
 */
static uint32_t us_calc_mm(uint16_t width_us)
{
    uint32_t mm;

    if ((width_us < US_MIN_ECHO_US) || (width_us > US_MAX_ECHO_US))
    {
        return ULTRASOUND_INVALID_DISTANCE;
    }

    /* speed of sound 340m/s = 0.34mm/us, One Way = round trip x 0.17, Right now mm = us x 17 / 100 */
    mm = ((uint32_t)width_us * 17U) / 100U;

    if ((mm < US_MIN_VALID_MM) || (mm > US_MAX_VALID_MM))
    {
        return ULTRASOUND_INVALID_DISTANCE;
    }

    return mm;
}

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  Initialize the ultrasound library(Configuration 1us time base timer)
 * @retval 1 = success, 0 = Timer initialization failed
 */
uint8_t UltraSound_init(void)
{
    TIM_ClockConfigTypeDef clk = {0};
    uint32_t tim_clock;

    /* time base timer: 1MHz free running counter(no interrupt, Does not occupy interrupt vector) */
    US_TIM_CLK_ENABLE();
    tim_clock = us_tim_clock();

    hus_tim.Instance = US_TIM;
    hus_tim.Init.Prescaler = (tim_clock / 1000000UL) - 1UL; /* 72MHz -> 1MHz, 1 count = 1us */
    hus_tim.Init.CounterMode = TIM_COUNTERMODE_UP;
    hus_tim.Init.Period = 0xFFFFU; /* Free run to full scale */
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

    if (HAL_TIM_Base_Start(&hus_tim) != HAL_OK) /* Start count, No interruption required */
    {
        return 0U;
    }

    /* Let the first call get_dis() can be triggered immediately(No need to wait any longer US_MIN_INTERVAL_MS) */
    us_last_trig_tick = HAL_GetTick() - US_MIN_INTERVAL_MS;
    us_state = US_ST_IDLE;
    us_result = ULTRASOUND_INVALID_DISTANCE;
    us_result_new = 0U;
    us_inited = 1U;

    return 1U;
}

/**
 * @brief  non-blocking ranging: Drives the state machine and returns the most recently completed distance
 * @param  trig_pin  TRIG Pin number, like GPIO_PIN_3
 * @param  trig_port TRIG where GPIO port, like GPIOA
 * @param  echo_pin  ECHO Pin number, like GPIO_PIN_2
 * @param  echo_port ECHO where GPIO port, like GPIOA
 * @retval distance(mm), invalid/Returns when has not been detected yet ULTRASOUND_INVALID_DISTANCE(0)
 */
uint32_t UltraSound_get_dis(uint16_t trig_pin, GPIO_TypeDef *trig_port,
                            uint16_t echo_pin, GPIO_TypeDef *echo_port)
{
    uint32_t now_tick;
    uint16_t width_us;
    GPIO_InitTypeDef gpio = {0};

    /* 0) Automatic initialization when called for the first time, Users don’t have to worry about */
    if (us_inited == 0U)
    {
        if (UltraSound_init() == 0U)
        {
            return ULTRASOUND_INVALID_DISTANCE;
        }
    }

    now_tick = HAL_GetTick();

    /* state machine: Each call only advances one step, Return immediately */
    switch (us_state)
    {
    case US_ST_IDLE:
        /* At least the distance from the last ranging US_MIN_INTERVAL_MS, Prevent echo crosstalk */
        if ((now_tick - us_last_trig_tick) >= US_MIN_INTERVAL_MS)
        {
            /* Save the pins used in this round, Use this group during the measurement process */
            us_trig_port = trig_port;
            us_trig_pin = trig_pin;
            us_echo_port = echo_port;
            us_echo_pin = echo_pin;

            /* Configuration pins: TRIG push-pull output, ECHO floating input */
            us_gpio_clk_enable(us_trig_port);
            us_gpio_clk_enable(us_echo_port);

            HAL_GPIO_WritePin(us_trig_port, us_trig_pin, GPIO_PIN_RESET);

            gpio.Pin = us_trig_pin;
            gpio.Mode = GPIO_MODE_OUTPUT_PP;
            gpio.Pull = GPIO_NOPULL;
            gpio.Speed = GPIO_SPEED_FREQ_HIGH; /* 12us narrow pulse, Use high gear to make edges steeper */
            HAL_GPIO_Init(us_trig_port, &gpio);

            gpio.Pin = us_echo_pin;
            gpio.Mode = GPIO_MODE_INPUT;
            gpio.Pull = GPIO_NOPULL;
            HAL_GPIO_Init(us_echo_port, &gpio);

            /* hair TRIG high pulse(only this 12us Is busy waiting) */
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
            us_result = ULTRASOUND_INVALID_DISTANCE; /* time out: no echo */
            us_state = US_ST_IDLE;
            us_result_new = 1U;
        }
        else if (HAL_GPIO_ReadPin(us_echo_port, us_echo_pin) == GPIO_PIN_SET)
        {
            us_width_start = us_counter(); /* rising edge: Note down the starting time */
            us_state = US_ST_MEASURING;
        }
        break;

    case US_ST_MEASURING:
        if (HAL_GPIO_ReadPin(us_echo_port, us_echo_pin) == GPIO_PIN_RESET)
        {
            width_us = (uint16_t)(us_counter() - us_width_start); /* falling edge: width available */
            us_result = us_calc_mm(width_us);
            us_state = US_ST_IDLE;
            us_result_new = 1U;
        }
        else if ((uint16_t)(us_counter() - us_width_start) >= US_MAX_ECHO_US)
        {
            us_result = ULTRASOUND_INVALID_DISTANCE; /* Out of range */
            us_state = US_ST_IDLE;
            us_result_new = 1U;
        }
        else if ((now_tick - us_trig_tick) >= US_ECHO_TIMEOUT_MS)
        {
            us_result = ULTRASOUND_INVALID_DISTANCE; /* Timeout protection, Prevent stuck */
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
 * @brief  Check if there is"New completion result"To be read(Cooperate with multi-sensor polling)
 * @param  out_mm Output distance(mm); Will not write when there are no new results
 * @retval 1 = There are new completion results(out_mm updated); 0 = This measurement is not over yet
 * @note   every call UltraSound_get_dis() After driving the state machine, Call this function again,
 *         You can know"This sensor is currently"Has the test been completed? The result is cleared as soon as it is read.,
 *         Each completion result is reported only once, Provides correct attribution when polling multiple sensors.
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
