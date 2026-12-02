/* HAL 串口回调入口：仅转发事件，业务在任务循环中执行。 */
#include "px4_uart.h"
#include "vision_uart_rx.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  vision_uart_rx_event(huart, size);
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
  px4_uart_rx_half_complete(huart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  px4_uart_rx_complete(huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  px4_uart_tx_complete(huart);
}

void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *huart)
{
  px4_uart_tx_abort_complete(huart);
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
  px4_uart_rx_abort_complete(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart8) px4_uart_error(huart);
  else vision_uart_rx_error(huart);
}

