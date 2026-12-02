#ifndef FLIGHT_CONFIG_H
#define FLIGHT_CONFIG_H

#include <stdint.h>

#define FLIGHT_CONFIG_ABI 22u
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
  /* up_m is ground-relative AGL in the unified-height firmware. */
  float x_m, y_m, up_m;
} FlightWaypoint;

/* All fields are 32-bit words so OpenOCD can update them over SWD. */
typedef struct {
  uint32_t abi_version;
  float target_x_m;
  float target_y_m;
  float target_up_m;
  float climb_rate_m_s; /* takeoff / ordinary waypoint vertical speed limit */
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
  float safety_tilt_limit_deg; /* total roll/pitch tilt from upright, 5..90 deg */
  float vision_climb_rate_m_s; /* camera approach vertical speed limit, 0.1..20 */
  float takeoff_accel_m_s2; /* independent up/down braking acceleration, .1..5 */
  float vision_height_tolerance_m; /* alignment height error <= limit, .01..0.5 */
  float vision_height_stable_speed_m_s; /* measured |vz| < limit, .01..1 */
  uint32_t vision_height_stable_ms; /* continuous alignment stability, 0..10000 */
  float vision_height_align_speed_m_s; /* stationary alignment |vertical speed|, .05..2 */
  float vision_height_align_accel_m_s2; /* stationary alignment accel/braking, .1..5 */
  /* Vision time/height protection, ABI 22; existing fields retain offsets. */
  /* Camera translation/installation rotation and hit point: FLU, Rz*Ry*Rx.
     Camera extrinsics apply ONLY to explicitly tagged optical CV frames. */
  float cam_tx_m;
  float cam_ty_m;
  float cam_tz_m;
  float cam_roll_deg;
  float cam_pitch_deg;
  float cam_yaw_deg;
  /* Range X/Y translation: FRD, used by ground-height feedback. */
  float rf_tx_m;
  float rf_ty_m;
  float rf_tz_m; /* visual target ONLY: body-down offset, projected at exposure */
  uint32_t vis_time_mode; /* 0 synced camera exposure, 1 rx - total latency */
  float vis_latency_ms;
  float hit_tx_m;
  float hit_ty_m;
  float hit_tz_m;
  float vision_height_approach_speed_m_s;
  float vision_height_approach_accel_m_s2;
  uint32_t vision_height_gate_calibrated; /* measured calibration prerequisite */
  float vision_height_gate_half_m;
  uint32_t vision_height_consist_frames;
  float vision_height_consist_span_m;
  float vision_height_pitch_rate_rad_s;
  float vision_height_min_dist_m;
  float vision_height_max_dist_m;
  float vision_height_blind_lock_m;
  uint32_t vision_height_loss_lock_ms;
  uint32_t vision_height_window_gap_ms;
} FlightConfig;

extern volatile uint32_t g_flight_config_seq;
extern volatile FlightConfig g_flight_config;

#endif
