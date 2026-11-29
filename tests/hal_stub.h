#ifndef TEST_HAL_STUB
#define TEST_HAL_STUB
#define __MAIN_H
#define __USART_H__
#include <stdint.h>
typedef struct { uint32_t State,remaining; } DMA_HandleTypeDef;
typedef struct { uint32_t gState,ErrorCode; DMA_HandleTypeDef *hdmarx; } UART_HandleTypeDef;
typedef int HAL_StatusTypeDef;
enum { HAL_OK=0, HAL_UART_STATE_READY=0, HAL_UART_STATE_BUSY_TX=1, HAL_DMA_STATE_ABORT=2 };
extern UART_HandleTypeDef huart2;
uint32_t HAL_GetTick(void);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *,uint8_t *,uint16_t);
int HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *);
int HAL_UART_AbortReceive(UART_HandleTypeDef *);
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
#define __DMB() __asm__ volatile ("" ::: "memory")
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#define __HAL_DMA_GET_COUNTER(d) ((d)->remaining)
#endif
