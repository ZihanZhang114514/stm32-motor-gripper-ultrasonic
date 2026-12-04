/**
 ******************************************************************************
 * @file    UltraSound.h
 * @brief   HY-SRF05 Ultrasonic ranging library(STM32F1 + HAL) —— non-blocking version
 *
 * Migrated to new project 3 step:
 *   1) Bundle UltraSound.h / UltraSound.c Put them in separately Core/Inc and Core/Src
 *   2) Bundle UltraSound.c join in Keil Project compilation list(Application/User/Core Group)
 *   3) When distance measurement is required .c in the file #include "UltraSound.h"
 *
 * usage(non-blocking, Just put it in the main loop, TRIG/ECHO The pin is passed in every time it is called):
 *
 *       while (1)
 *       {
 *           // Parameter order: TRIGpin, TRIGlocationGPIOGroup, ECHOpin, ECHOlocationGPIOGroup
 *           uint32_t d = UltraSound_get_dis(GPIO_PIN_3, GPIOA,
 *                                           GPIO_PIN_2, GPIOA);
 *           if (d != ULTRASOUND_INVALID_DISTANCE)   // 0 = Haven't measured it yet/Invalid this time
 *           {
 *               // d It is the result of the most recent ranging measurement., unit mm
 *           }
 *           ... Keep making motors/steering gear/Serial port and other things ...
 *       }
 *
 * working method:
 *   UltraSound_get_dis() Each call returns immediately, Internally, a state machine is used to complete the process in the background.
 *   "hair TRIG -> Wait for echo -> measure pulse width -> Conversion", After ranging is completed, the next time will be automatically scheduled.
 *   (The interval between two measuring ranges >= US_MIN_INTERVAL_MS)。The return value is always"Last completed"distance.
 *
 * Design points:
 *   - Library internal occupation US_TIM(default TIM3)Do 1MHz free running counter, 1 count = 1us,
 *     no interrupt, Does not occupy interrupt vector, So no need to change stm32f1xx_it.c
 *   - TRIG/ECHO The pin is sent every time TRIG The former is configured by the library according to the incoming parameters., not dependent on MX_GPIO_Init
 *   - Hair removal TRIG pulsed 12us Busy and waiting, The rest is all driven by the state machine, Not occupy CPU
 *   - and TIM2(motor PWM)、TIM4(Grip servo PWM)No conflict
 *
 * Notice:
 *   This library has already put TIM3 Exclusive use. If later CubeMX Need to use it TIM3,
 *   Please put the following US_TIM / US_TIM_CLK_ENABLE Replace with other idle general timers
 *   (This project TIM2 = motor PWM, TIM4 = Grip servo PWM)。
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
 * 1. Time base timer(Must be an unoccupied general timer)
 * -------------------------------------------------------------------------*/
#define US_TIM TIM3
#define US_TIM_CLK_ENABLE() __HAL_RCC_TIM3_CLK_ENABLE()

/* ---------------------------------------------------------------------------
 * 2. Adjustable parameters
 * -------------------------------------------------------------------------*/
#define ULTRASOUND_INVALID_DISTANCE 0U /* Ranging failed(No echo/Over range)The value returned when */

#define US_TRIG_PULSE_US 12U   /* TRIG High level width, HY-SRF05 Require >= 10us, leave margin */
#define US_ECHO_TIMEOUT_MS 50U /* Timeout for a single range measurement(50ms Round trip approx. 8.5m) */
#define US_MIN_INTERVAL_MS 60U /* Minimum interval between two ranging measurements, Prevent last echo crosstalk(0 = no limit) */

/* Range limit: under 4 All macros need to be modified together
   Conversion relationship mm = us x 17 / 100, Back calculation us = mm x 100 / 17 */
#define US_MIN_VALID_MM 20U   /* less than 20mm ruled as invalid(blind spot/crosstalk) */
#define US_MAX_VALID_MM 4500U /* greater than 4500mm ruled as invalid(Over range) */
#define US_MIN_ECHO_US 118U   /* correspond US_MIN_VALID_MM */
#define US_MAX_ECHO_US 26470U /* correspond US_MAX_VALID_MM */

   /* ---------------------------------------------------------------------------
    * 3. External interface
    * -------------------------------------------------------------------------*/

   /**
    * @brief  Initialize the ultrasound library(Configuration 1us time base timer)
    * @note   UltraSound_get_dis() The first call will call this function itself., Generally there is no need to call it manually.
    *         It is safe to call repeatedly(The timer will be reconfigured)。
    * @retval 1 = success, 0 = Timer initialization failed
    */
   uint8_t UltraSound_init(void);

   /**
    * @brief  non-blocking ranging: Drives the state machine and returns the most recently completed distance
    * @param  trig_pin  TRIG Pin number, like GPIO_PIN_3
    * @param  trig_port TRIG where GPIO port, like GPIOA
    * @param  echo_pin  ECHO Pin number, like GPIO_PIN_2
    * @param  echo_port ECHO where GPIO port, like GPIOA
    * @note   Return immediately after each call(There is only hair inside TRIG of 12us Busy waiting), You can safely put it in the main loop.
    *         exist"Measuring"Returns the last result during the period; Returns when never detected
    *         ULTRASOUND_INVALID_DISTANCE(0)。
    * @retval distance, unit mm, scope US_MIN_VALID_MM ~ US_MAX_VALID_MM;
    *         No echo / time out / Return when over range ULTRASOUND_INVALID_DISTANCE(0)
    */
   uint32_t UltraSound_get_dis(uint16_t trig_pin, GPIO_TypeDef *trig_port,
                               uint16_t echo_pin, GPIO_TypeDef *echo_port);

   /**
    * @brief  Check if there is"New completion result"To be read(Cooperate with multi-sensor polling)
    * @param  out_mm Output distance(mm); Will not write when there are no new results
    * @retval 1 = There are new completion results; 0 = This measurement is not over yet
    * @note   every call UltraSound_get_dis() After driving the state machine, Call this function again,
    *         You can know"This sensor is currently"Has the test been completed? The result is cleared as soon as it is read.
    */
   uint8_t UltraSound_result_ready(uint32_t *out_mm);

#ifdef __cplusplus
}
#endif

#endif /* __ULTRASOUND_H */
