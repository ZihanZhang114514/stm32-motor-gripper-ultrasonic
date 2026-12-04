/**
 ******************************************************************************
 * @file    funcs.h
 * @brief   Custom function module function declaration
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __FUNCS_H
#define __FUNCS_H

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ------------------------------------------------------------------*/
/* stm32f1xx_hal.h Included inside <stdint.h>，for uint8_t / uint16_t / uint32_t wait
   The standard integer types provide definitions, so every module that uses these types must include it (or directly include stdint.h） */
#include "stm32f1xx_hal.h"

    /* USER CODE BEGIN Includes */

    /* USER CODE END Includes */

    /* Private define ------------------------------------------------------------*/
    /* USER CODE BEGIN PD */
#define AIN1 GPIO_PIN_5
#define AIN2 GPIO_PIN_6
#define STBY GPIO_PIN_11

    /* USER CODE END PD */

    /* USER CODE BEGIN PV */
    /* Only do here“statement”（extern），for real“definition”put on main.c middle.
       otherwise main.c / RDC.c / serial_receive.c When both include this header file,
       Link stage report PWM_High / rx_buffer ... multiply defined */
    extern uint16_t PWM_High; // at high speedPWM CRRRegister value
    extern uint16_t PWM_Low;  // at low speedPWM CRRRegister value
    extern uint8_t rx_buffer; // Serial port receive buffer
    extern UART_HandleTypeDef *huart_pin;
    extern TIM_HandleTypeDef *motor_tim_pin;
    extern TIM_HandleTypeDef *grip_tim_pin;       // Handle that controls the gripper servo timer
    extern TIM_HandleTypeDef *arm_tim_pin;        // The handle of the timer that controls the robot arm
    extern TIM_HandleTypeDef *dump_track_tim_pin; // The handle of the timer that controls the dump servo
    // Grip servo angle
    extern uint16_t grip_CCR;             // The angle of gripping clamp (90du）CorrespondingCCRvalue
    extern uint16_t release_CCR;          // The angle at which the gripper is released (180du）CorrespondingCCRvalue
    extern uint16_t arm_flip_CCR;         // The mechanical arm turns over to the corresponding angle.CCRvalue
    extern uint16_t arm_reset_CCR;        // Corresponding to when the robotic arm returns to alignmentCCRvalue
    extern uint16_t dump_track_flip_CCR;  // The angle corresponding to the tipping bucketCCRvalue
    extern uint16_t dump_track_reset_CCR; // The tilting bucket reset angle corresponds toCCRvalue
    extern volatile uint8_t cmd_ready;    // Serial port command arrival flag: interrupt set1，Main loop clear execution
    // The delay sum of grabbing the servocrrstep size
    extern uint16_t grip_delay;
    extern uint16_t grip_crr_step;
    // The delay sum of the servo when the robotic arm is raisedcrrstep size
    extern uint16_t arm_flip_delay;
    extern uint16_t arm_flip_crr_step;
    // The delay sum of the servo when the robot arm is resetcrrstep size
    extern uint16_t arm_reset_delay;
    extern uint16_t arm_reset_crr_step;

    // Each motor control pin (defined in main.c middle)
    extern uint16_t front_A01; // front wheel control panelA01pin
    extern uint16_t front_A02; // front wheel control panelA02pin
    extern uint16_t front_B01; // front wheel control panelB01pin
    extern uint16_t front_B02; // front wheel control panelB02pin
    extern uint16_t back_A01;  // rear wheel control panelA01pin
    extern uint16_t back_A02;  // rear wheel control panelA02pin
    extern uint16_t back_B01;  // rear wheel control panelB01pin
    extern uint16_t back_B02;  // rear wheel control panelB02pin
    extern uint16_t stby;      // Motor control boardSTBYpin
    // Automatic manual switch flag
    extern uint8_t if_auto;
    // motorPWMHigh level time pointer statement
    //  Pointer points to Direction_Control.c inside front_left_PWM / front_right_PWM，
    //  Bluetooth commands 0xFA / 0xFB It is through these two pointers that the duty cycle is changed.
    extern uint32_t *p_front_left_PWM;  // Left front wheel duty cycle(TIM2_CH1 / PA0)
    extern uint32_t *p_front_right_PWM; // Right front wheel duty cycle(TIM2_CH2 / PA1)

    void RDC(uint8_t direct_var);
    void Grip_grip_grip();
    void Grip_release();
    void Direction_control(int direct_var, uint8_t if_high);
    void Direction_PWM_Apply(void); // Write the current duty cycle immediately TIM2 of CCR
    void arm_flip();
    void arm_reset();
    void UOA();
    void UOA_debug_print(const char *s, uint16_t len);
    /* USER CODE BEGIN EFP */

    /* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __FUNCS_H */
