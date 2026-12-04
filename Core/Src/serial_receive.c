#include "func_var_define.h"

/* Reception completion callback: only set the flag, and leave the specific actions to the main loop for execution
   （Avoid calling interrupts containing HAL_Delay Servo function, otherwise you will die, etc.) */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == huart_pin)
  {
    cmd_ready = 1;                                 // Only set the flag and leave the specific actions to the main loop for execution.
    HAL_UART_Receive_IT(huart_pin, &rx_buffer, 1); // rearm receive interrupt
  }
}

/* Serial port error callback (overflow ORE / frame error FE / noise NE / check PE）
 *
 * why it must be implemented (the default is an empty function, which is exactly“stuck”One of the culprits):
 *   HAL_UART_Receive_IT() yes“receive 1 Turn off the byte RXNE interrupt”mode, finished by
 *   HAL_UART_RxCpltCallback() Re-arm. Once it overflows(ORE)，STM32F1 of HAL Can walk
 *   UART_EndRxTransfer()：Bundle RXNE / PE / ERR All three interrupts are turned off and the RxState reset
 *   READY，Then call this callback. If the receive interrupt is not re-opened here, the serial port will become
 *   “I can still send, but I will never receive anything.”，It can only be restored by resetting the microcontroller.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != huart_pin)
  {
    return;
  }

  if (huart->RxState == HAL_UART_STATE_READY) /* HAL The reception process has been dismantled and needs to be re-armed */
  {
    __HAL_UART_CLEAR_OREFLAG(huart); /* read SR + read DR，clear ORE logo */
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    HAL_UART_Receive_IT(huart_pin, &rx_buffer, 1);
  }
}
