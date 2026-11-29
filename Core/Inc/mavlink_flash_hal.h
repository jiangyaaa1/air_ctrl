#ifndef MAVLINK_FLASH_HAL_H
#define MAVLINK_FLASH_HAL_H
#include "flight_app.h"
static inline int mavflash_erase_allowed(const FlightApp *app,uint32_t now)
{
  return app->ever_disarmed && !app->armed && app->heartbeat_ms &&
         (uint32_t)(now-app->heartbeat_ms)<=1000u && app->config_valid &&
         !app->config.auto_arm && !(g_flight_config_seq & 1u) &&
         app->config_applied_seq==g_flight_config_seq;
}
void mavflash_hardware_init(void);
int mavflash_hardware_poll(const FlightApp *app, uint32_t now_ms);
#endif
