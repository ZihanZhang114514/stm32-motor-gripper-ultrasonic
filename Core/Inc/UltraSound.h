/**
 ******************************************************************************
 * @file    UltraSound.h
 * @brief   HY-SRF05 超声波测距库(STM32F1 + HAL) —— 非阻塞版
 *
 * 移植到新工程的 3 步:
 *   1) 把 UltraSound.h / UltraSound.c 分别放进 Core/Inc 和 Core/Src
 *   2) 把 UltraSound.c 加入 Keil 工程的编译列表(Application/User/Core 组)
 *   3) 在需要测距的 .c 文件里 #include "UltraSound.h"
 *
 * 用法(非阻塞, 放在主循环里即可):
 *
 *       while (1)
 *       {
 *           uint16_t d = UltraSound_get_dis();      // 立即返回, 不阻塞
 *           if (d != ULTRASOUND_INVALID_DISTANCE)   // 0 = 还没测到/本次无效
 *           {
 *               // d 是最近一次已完成测距的结果, 单位 mm
 *           }
 *           ... 继续做电机/舵机/串口等其它事情 ...
 *       }
 *
 * 工作方式:
 *   UltraSound_get_dis() 每次调用都立即返回, 内部用一个状态机在后台完成
 *   "发 TRIG -> 等回波 -> 量脉宽 -> 换算", 测距完成后自动安排下一次
 *   (两次测距间隔 >= US_MIN_INTERVAL_MS)。返回值永远是"最近一次已完成"的距离。
 *
 * 设计要点:
 *   - 库内部占用 US_TIM(默认 TIM3)做 1MHz 自由运行计数器, 1 个计数 = 1us,
 *     不产生中断, 不占中断向量, 因此不用改 stm32f1xx_it.c
 *   - TRIG/ECHO 引脚由库在初始化时自己配置, 不依赖 MX_GPIO_Init
 *   - 除发 TRIG 脉冲的 12us 忙等外, 其余全靠状态机推进, 不占 CPU
 *   - 与 TIM2(电机 PWM)、TIM4(抓夹舵机 PWM)无冲突
 *
 * 注意:
 *   本库已经把 TIM3 独占使用。如果以后 CubeMX 里要用 TIM3,
 *   请把下面的 US_TIM / US_TIM_CLK_ENABLE 换成其它空闲的通用定时器
 *   (本工程 TIM2 = 电机 PWM, TIM4 = 抓夹舵机 PWM)。
 ******************************************************************************
 */
#ifndef __ULTRASOUND_H
#define __ULTRASOUND_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "main.h"

/* ---------------------------------------------------------------------------
 * 一、硬件连接(换引脚只改这 6 行)
 * -------------------------------------------------------------------------*/
#define US_TRIG_GPIO_PORT GPIOA /* TRIG: 单片机输出, 接模块 TRIG */
#define US_TRIG_PIN GPIO_PIN_3
#define US_TRIG_CLK_ENABLE() __HAL_RCC_GPIOA_CLK_ENABLE()

#define US_ECHO_GPIO_PORT GPIOA /* ECHO: 单片机输入, 接模块 ECHO */
#define US_ECHO_PIN GPIO_PIN_2
#define US_ECHO_CLK_ENABLE() __HAL_RCC_GPIOA_CLK_ENABLE()

/* ---------------------------------------------------------------------------
 * 二、时基定时器(必须是一个没被占用的通用定时器)
 * -------------------------------------------------------------------------*/
#define US_TIM TIM3
#define US_TIM_CLK_ENABLE() __HAL_RCC_TIM3_CLK_ENABLE()

/* ---------------------------------------------------------------------------
 * 三、可调参数
 * -------------------------------------------------------------------------*/
#define ULTRASOUND_INVALID_DISTANCE 0U /* 测距失败(无回波/超量程)时返回的值 */

#define US_TRIG_PULSE_US 12U   /* TRIG 高电平宽度, HY-SRF05 要求 >= 10us, 留余量 */
#define US_ECHO_TIMEOUT_MS 50U /* 单次测距的超时时间(50ms 往返约 8.5m) */
#define US_MIN_INTERVAL_MS 60U /* 两次测距的最小间隔, 防止上一次回波串扰(0 = 不限制) */

/* 量程限制: 下面 4 个宏要一起改
   换算关系 mm = us x 17 / 100, 反算 us = mm x 100 / 17 */
#define US_MIN_VALID_MM 20U   /* 小于 20mm 判为无效(盲区/串扰) */
#define US_MAX_VALID_MM 4500U /* 大于 4500mm 判为无效(超量程) */
#define US_MIN_ECHO_US 118U   /* 对应 US_MIN_VALID_MM */
#define US_MAX_ECHO_US 26470U /* 对应 US_MAX_VALID_MM */

    /* ---------------------------------------------------------------------------
     * 四、对外接口
     * -------------------------------------------------------------------------*/

    /**
     * @brief  初始化超声波库(配置 TRIG/ECHO 引脚 + 1us 时基定时器)
     * @note   UltraSound_get_dis() 首次调用会自己调用本函数, 一般不用手动调用。
     *         重复调用是安全的(会重新配置一遍)。
     * @retval 1 = 成功, 0 = 定时器初始化失败
     */
    uint8_t UltraSound_init(void);

    /**
     * @brief  非阻塞测距: 驱动状态机并返回最近一次已完成的距离
     * @note   每次调用立即返回(内部只有发 TRIG 的 12us 忙等), 可放心放在主循环里。
     *         在"正在测量"期间返回上一次的结果; 从未测到过时返回
     *         ULTRASOUND_INVALID_DISTANCE(0)。
     * @retval 距离, 单位 mm, 范围 US_MIN_VALID_MM ~ US_MAX_VALID_MM;
     *         无回波 / 超时 / 超量程时返回 ULTRASOUND_INVALID_DISTANCE(0)
     */
    uint16_t UltraSound_get_dis(void);

#ifdef __cplusplus
}
#endif

#endif /* __ULTRASOUND_H */
