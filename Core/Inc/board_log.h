#ifndef BOARD_LOG_H
#define BOARD_LOG_H

#include <stdint.h>

void board_log_start(void (*flight_task)(void *));
void board_log_tick(void);
void board_log_camera_rx(const volatile uint8_t *data, uint32_t length);

#endif
