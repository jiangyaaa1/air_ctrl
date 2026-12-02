/* 飞行任务装配与周期调度；不承载协议解析或控制算法实现。 */
#include "flight_task.h"
#include "flight_app.h"
#include "board_log.h"
#include "vision_uart_rx.h"
#include "mavlink_flash_hal.h"
#include "px4_uart.h"

static FlightApp flight;
static uint32_t last_telemetry_ms;
volatile uint32_t g_uart_loop_max_ticks;

static void flight_loop(void *argument)
{
  (void)argument;
  while (1) {
    uint32_t loop_started_ticks = px4_uart_clock_ticks();
    vision_uart_rx_service();
    px4_uart_before_tick();
    /* Parsing may take time. Read the app clock after draining the UART. */
    if (px4_uart_can_tick())
      flight_tick(&flight, HAL_GetTick(), px4_uart_send);
    px4_uart_after_tick();
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_telemetry_ms) >= 100u) {
      last_telemetry_ms = now;
      flight_publish_telemetry(&flight, now, px4_uart_error_code());
    }
    if (mavflash_hardware_poll(&flight, HAL_GetTick()))
      px4_uart_invalidate();
    uint32_t loop_ticks = px4_uart_clock_ticks() - loop_started_ticks;
    if (loop_ticks > g_uart_loop_max_ticks) g_uart_loop_max_ticks = loop_ticks;
  }
}

void flight_task_init(void)
{
  vision_uart_rx_init();
  px4_uart_clock_init();
  flight_init(&flight);
  mavflash_hardware_init();
  px4_uart_init(&flight);
}

void flight_task_start(void)
{
  board_log_start(flight_loop);
}
