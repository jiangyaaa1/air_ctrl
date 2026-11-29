/* Generated from web/config.json by web/server.py. */
#ifndef FLIGHT_CONFIG_GENERATED_H
#define FLIGHT_CONFIG_GENERATED_H
#define FLIGHT_CONFIG_DEFAULTS { \
  .abi_version = FLIGHT_CONFIG_ABI, \
  .target_x_m = 0.0f, \
  .target_y_m = 0.0f, \
  .target_up_m = 1.0f, \
  .climb_rate_m_s = 0.6f, \
  .horizontal_speed_m_s = 1.0f, \
  .horizontal_accel_m_s2 = 1.0f, \
  .climb_accel_m_s2 = 1.5f, \
  .hover_ms = 1000u, \
  .arm_wait_ms = 1000u, \
  .arm_retry_ms = 1000u, \
  .offboard_prestream_ms = 1200u, \
  .position_timeout_ms = 500u, \
  .heartbeat_timeout_ms = 1500u, \
  .setpoint_period_ms = 50u, \
  .mode_retry_ms = 1000u, \
  .land_retry_ms = 1000u, \
  .arrival_xy_m = 0.15f, \
  .arrival_z_m = 0.15f, \
  .horizontal_tracking_accel_m_s2 = 1.0f, \
  .horizontal_lead_m = 0.25f, \
  .departure_speed_m_s = 0.18f, \
  .departure_accel_m_s2 = 0.1f, \
  .impact_threshold_m_s2 = 30.0f, \
  .impact_max_retreat_m = 0.3f, \
  .vision_pursuit_speed_m_s = 1.0f, \
  .vision_follow_distance_m = 0.0f, \
  .extra_count = 0u, \
  .auto_arm = 1u, \
  .takeoff_protection_enabled = 0u, \
  .takeoff_confirmation_enabled = 1u, \
  .waypoint_actions[0] = 3u \
}
#endif
