#include "func_var_define.h"
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == huart_pin)
  {
    cmd_ready = 1;                                 // 只置标志，具体动作交给主循环执行（避免在中断里 HAL_Delay）
	//RDC(rx_buffer);                                //已将Systick优先级置1，干烂它
    HAL_UART_Receive_IT(huart_pin, &rx_buffer, 1); // 重新开启串口接收中断
  }
}