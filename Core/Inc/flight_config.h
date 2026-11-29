#ifndef FLIGHT_CONFIG_H
#define FLIGHT_CONFIG_H

#include <stdint.h>

#define FLIGHT_CONFIG_ABI 14u
#define FLIGHT_EXTRA_WAYPOINTS 7u
#define FLIGHT_WAYPOINT_COUNT (FLIGHT_EXTRA_WAYPOINTS + 1u)
#define FLIGHT_ACTION_NEXT 0u
#define FLIGHT_ACTION_LAND_STOP 1u
#define FLIGHT_ACTION_LAND_REARM 2u
#define FLIGHT_ACTION_HOLD 3u
#define FLIGHT_ACTION_LAND_WAIT 4u
#define FLIGHT_ACTION_FLY_THROUGH 5u
#define FLIGHT_ACTION_FLY_THROUGH_IMPACT_SKIP 6u
#define FLIGHT_ACTION_FLY_THROUGH_IMPACT_HOLD 7u

typedef struct {
  float x_m, y_m, up_m;
} FlightWaypoint;

/* All fields are 32-bit words so OpenOCD can update them over SWD. */
typedef struct {
  uint32_t abi_version;
  float target_x_m;
  float target_y_m;
  float target_up_m;
  float climb_rate_m_s;
  float horizontal_speed_m_s;
  float horizontal_accel_m_s2;
  float climb_accel_m_s2;
  uint32_t hover_ms;
  uint32_t arm_wait_ms;
  uint32_t arm_retry_ms;
  uint32_t offboard_prestream_ms;
  uint32_t position_timeout_ms;
  uint32_t heartbeat_timeout_ms; /* 0: wait indefinitely after first heartbeat. */
  uint32_t setpoint_period_ms;
  uint32_t mode_retry_ms;
  uint32_t land_retry_ms;
  float arrival_xy_m;
  float arrival_z_m;
  float horizontal_tracking_accel_m_s2;
  float horizontal_lead_m;
  float departure_speed_m_s;
  float departure_accel_m_s2;
  uint32_t extra_count;
  FlightWaypoint extra_waypoints[FLIGHT_EXTRA_WAYPOINTS];
  uint32_t auto_arm;
  uint32_t takeoff_protection_enabled;
  uint32_t takeoff_confirmation_enabled;
  uint32_t waypoint_actions[FLIGHT_WAYPOINT_COUNT];
  float impact_threshold_m_s2;
  float impact_max_retreat_m;
  /* Desired speed along the camera approach at the target, m/s; 0 stops. */
  float vision_pursuit_speed_m_s;
  float vision_follow_distance_m; /* optical depth at which forward motion stops */
} FlightConfig;

extern volatile uint32_t g_flight_config_seq;
extern volatile FlightConfig g_flight_config;

#endif
