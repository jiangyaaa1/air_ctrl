#ifndef FLIGHT_TELEMETRY_H
#define FLIGHT_TELEMETRY_H

#include <stdint.h>

#define FLIGHT_TELEMETRY_ABI 8u

/* Snapshot for the local dashboard, published at 10 Hz. */
typedef struct {
  uint32_t abi_version, build_id, now_ms, config_applied_seq;
  uint32_t target_sysid, armed, offboard, terminal, landing;
  uint32_t heartbeat_age_ms, position_age_ms;
  uint32_t arm_request_count, last_arm_ack_result, arm_ack_age_ms;
  uint32_t mode_request_count, last_mode_ack_result, mode_ack_age_ms;
  uint32_t rx_bytes, rx_frames, rx_heartbeats, rx_positions;
  uint32_t rx_arm_acks, rx_statuses, last_rx_msgid, uart_error_code;
  uint32_t estimator_flags, estimator_age_ms, rx_estimators;
  uint32_t waypoint_index, waypoint_count;
  float x, y, z, relative_x, relative_y, relative_up;
  float home_x, home_y, home_z, setpoint_x, setpoint_y, setpoint_up;
  char last_status[52];
  uint32_t mission_phase;
  uint32_t landed_state, ground_confirmed, landed_state_age_ms;
  float imu_accel_m_s2;
  uint32_t imu_age_ms, impact_skip_count, impact_hold_active, impact_hold_count;
  uint32_t impact_braking;
} FlightTelemetry;

extern volatile uint32_t g_flight_telemetry_seq;
extern volatile FlightTelemetry g_flight_telemetry;

#endif
