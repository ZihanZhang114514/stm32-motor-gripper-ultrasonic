#include "func_var_define.h"

/* 接收完成回调：只置标志，具体动作交给主循环执行
   （避免在中断里调用含 HAL_Delay 的舵机函数，那样会死等） */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == huart_pin)
  {
    cmd_ready = 1;                                 // 只置标志，具体动作交给主循环执行
    HAL_UART_Receive_IT(huart_pin, &rx_buffer, 1); // 重新武装接收中断
  }
}

/* 串口出错回调（溢出 ORE / 帧错误 FE / 噪声 NE / 校验 PE）
 *
 * 为什么必须实现它（默认是空函数，这正是“卡死”的元凶之一）：
 *   HAL_UART_Receive_IT() 是“收 1 个字节就关掉 RXNE 中断”的模式，收完由
 *   HAL_UART_RxCpltCallback() 重新武装。一旦上溢(ORE)，STM32F1 的 HAL 会走
 *   UART_EndRxTransfer()：把 RXNE / PE / ERR 三个中断全部关闭、把 RxState 置回
 *   READY，然后调用本回调。如果不在这里重新打开接收中断，串口就变成
 *   “还能发，但永远收不到任何东西”，只能复位单片机才能恢复。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != huart_pin)
  {
    return;
  }

  if (huart->RxState == HAL_UART_STATE_READY) /* HAL 已经把接收流程拆掉了，需要重新武装 */
  {
    __HAL_UART_CLEAR_OREFLAG(huart); /* 读 SR + 读 DR，清掉 ORE 标志 */
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    HAL_UART_Receive_IT(huart_pin, &rx_buffer, 1);
  }
}
