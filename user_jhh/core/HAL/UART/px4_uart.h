/* UART8 传输接口；DMA 状态和队列均由 px4_uart.c 私有管理。 */
#ifndef PX4_UART_H
#define PX4_UART_H
#include "flight_app.h"
#include "usart.h"

void px4_uart_clock_init(void);
uint32_t px4_uart_clock_ticks(void);
void px4_uart_init(FlightApp *app);
void px4_uart_before_tick(void);
int px4_uart_can_tick(void);
void px4_uart_send(const uint8_t *data, uint16_t length);
void px4_uart_after_tick(void);
void px4_uart_invalidate(void);
uint32_t px4_uart_error_code(void);

/* 由 core/System/Callback.c 在 HAL 中断回调中转发；不进行阻塞处理。 */
void px4_uart_rx_half_complete(UART_HandleTypeDef *huart);
void px4_uart_rx_complete(UART_HandleTypeDef *huart);
void px4_uart_tx_complete(UART_HandleTypeDef *huart);
void px4_uart_tx_abort_complete(UART_HandleTypeDef *huart);
void px4_uart_rx_abort_complete(UART_HandleTypeDef *huart);
void px4_uart_error(UART_HandleTypeDef *huart);
#endif
