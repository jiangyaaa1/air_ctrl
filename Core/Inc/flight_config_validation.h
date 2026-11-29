#ifndef FLIGHT_CONFIG_VALIDATION_H
#define FLIGHT_CONFIG_VALIDATION_H

#include "flight_config.h"
#include <math.h>

static inline int flight_config_float_in_range(float value, float minimum,
                                               float maximum)
{
  return isfinite(value) && value >= minimum && value <= maximum;
}

/* Keep these bounds aligned with web/server.py's FIELDS and validate_config.
   A rejected RAM update must never replace the last validated configuration. */
static inline int flight_config_valid(const FlightConfig *c)
{
  if (c == 0 || c->abi_version != FLIGHT_CONFIG_ABI ||
      c->extra_count > FLIGHT_EXTRA_WAYPOINTS ||
      c->auto_arm > 1u || c->takeoff_protection_enabled > 1u ||
      c->takeoff_confirmation_enabled > 1u)
    return 0;

  if (!flight_config_float_in_range(c->target_x_m, -30.0f, 30.0f) ||
      !flight_config_float_in_range(c->target_y_m, -30.0f, 30.0f) ||
      !flight_config_float_in_range(c->target_up_m, 0.0f, 20.0f) ||
      !flight_config_float_in_range(c->climb_rate_m_s, 0.1f, 20.0f) ||
      !flight_config_float_in_range(c->horizontal_speed_m_s, 0.1f, 20.0f) ||
      !flight_config_float_in_range(c->horizontal_accel_m_s2, 0.1f, 30.0f) ||
      !flight_config_float_in_range(c->climb_accel_m_s2, 0.1f, 30.0f) ||
      !flight_config_float_in_range(c->arrival_xy_m, 0.05f, 2.0f) ||
      !flight_config_float_in_range(c->arrival_z_m, 0.05f, 2.0f) ||
      !flight_config_float_in_range(c->horizontal_tracking_accel_m_s2,
                                    0.1f, 30.0f) ||
      !flight_config_float_in_range(c->horizontal_lead_m, 0.1f, 2.0f) ||
      !flight_config_float_in_range(c->departure_speed_m_s, 0.1f, 20.0f) ||
      !flight_config_float_in_range(c->departure_accel_m_s2, 0.1f, 30.0f) ||
      !flight_config_float_in_range(c->impact_threshold_m_s2, 15.0f, 80.0f) ||
      !flight_config_float_in_range(c->impact_max_retreat_m, 0.0f, 2.0f) ||
      !flight_config_float_in_range(c->vision_pursuit_speed_m_s,
                                    0.0f, 20.0f) ||
      !flight_config_float_in_range(c->vision_follow_distance_m, 0.0f, 10.0f))
    return 0;

  if (c->hover_ms > 600000u ||
      c->arm_wait_ms < 500u || c->arm_wait_ms > 30000u ||
      c->arm_retry_ms < 500u || c->arm_retry_ms > 10000u ||
      c->offboard_prestream_ms < 1000u || c->offboard_prestream_ms > 10000u ||
      c->position_timeout_ms < 200u || c->position_timeout_ms > 5000u ||
      (c->heartbeat_timeout_ms != 0u && c->heartbeat_timeout_ms < 500u) ||
      c->heartbeat_timeout_ms > 10000u ||
      c->setpoint_period_ms < 40u || c->setpoint_period_ms > 200u ||
      c->mode_retry_ms < 500u || c->mode_retry_ms > 10000u ||
      c->land_retry_ms < 500u || c->land_retry_ms > 10000u)
    return 0;

  /* Inactive slots are not part of the configured mission. Check the count
     above before using it either as a loop bound or an action-array index. */
  for (uint32_t i = 0; i < c->extra_count; ++i) {
    const FlightWaypoint *wp = &c->extra_waypoints[i];
    if (!flight_config_float_in_range(wp->x_m, -30.0f, 30.0f) ||
        !flight_config_float_in_range(wp->y_m, -30.0f, 30.0f) ||
        !flight_config_float_in_range(wp->up_m, 0.0f, 20.0f))
      return 0;
  }
  for (uint32_t i = 0; i <= c->extra_count; ++i)
    if (c->waypoint_actions[i] > FLIGHT_ACTION_FLY_THROUGH_IMPACT_HOLD)
      return 0;

  uint32_t last_action = c->waypoint_actions[c->extra_count];
  return last_action == FLIGHT_ACTION_NEXT ||
         last_action == FLIGHT_ACTION_LAND_STOP ||
         last_action == FLIGHT_ACTION_HOLD;
}

#endif
