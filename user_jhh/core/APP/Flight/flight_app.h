#ifndef FLIGHT_APP_H
#define FLIGHT_APP_H

#include "mavlink_min.h"
#include "flight_config.h"
#include "flight_telemetry.h"
#include "nav_fusion.h"
#include "nav_log.h"
#include "ground_height.h"
#include "takeoff_profile.h"
#include "vision_servo.h"
#include "vision_approach.h"
#include <stdint.h>

enum {
  FLIGHT_FAULT_NONE, FLIGHT_FAULT_ESTIMATOR, FLIGHT_FAULT_RANGE_LOST,
  FLIGHT_FAULT_HEIGHT_DISAGREEMENT, FLIGHT_FAULT_VERTICAL_DIRECTION,
  FLIGHT_FAULT_HEIGHT_LIMIT, FLIGHT_FAULT_ATTITUDE_LOST,
  FLIGHT_FAULT_TAKEOFF_TIMEOUT
};

/* Separate read-only snapshot: existing telemetry and stored logs keep ABI 8. */
typedef struct {
  uint32_t version, fault, fault_ms, waiting, range_age_ms, attitude_age_ms;
  uint32_t land_requests;
  float measured_up, height_error, roll, pitch;
  /* Version 2 extension. First 44 bytes remain readable by the old Web. */
  uint32_t height_ready,height_status,height_age_ms,height_frame;
  float height_agl,height_vup,target_height_agl,px4_relative_up;
  /* Log-only fixed-vector diagnostic appended after the Web safety fields.
   * bench_ned_* are metres for Watch; the SD CSV stores millimetres. */
  uint32_t bench_frd_valid;
  float bench_ned_n, bench_ned_e, bench_ned_d;
  /* Camera record valid only after the whole route has completed. */
  uint32_t vision_route_complete, vision_valid, vision_age_ms;
  float vision_frd_x, vision_frd_y, vision_frd_z;
  float vision_ned_n, vision_ned_e, vision_ned_d;
  /* Camera XYZ retained as received; nav_log.vision_coordinate_frame tags it. */
  uint32_t vision_control;
  float vision_raw_x, vision_raw_y, vision_raw_z;
  uint32_t nav_status, nav_px4_sync, nav_camera_sync, nav_image_age_ms;
  uint32_t nav_attitude_ms, nav_position_ms;
  int64_t nav_px4_offset_ns, nav_camera_offset_ns, nav_image_px4_ns;
  uint64_t nav_imu_time_usec;
  float nav_rates[3], nav_gyro[3], nav_relative_now[3];
  float nav_yaw_target;
  uint32_t nav_yaw_active;
  NavLogSnapshot nav_log; /* append-only SD diagnostic snapshot */
} FlightSafetyTelemetry;
extern volatile FlightSafetyTelemetry g_flight_safety;
extern volatile uint32_t g_flight_safety_seq;

typedef struct {
  MavParser parser;
  uint8_t tx_seq, armed, offboard, seen_offboard, ever_disarmed, terminal;
  uint8_t target_sysid, target_compid, landing, runaway_abort, reset_abort;
  uint8_t mission_phase, resume_after_land, landed_state, ground_confirmed;
  uint32_t resume_seen_seq;
  uint32_t heartbeat_ms, position_ms, ready_since_ms, arm_request_ms;
  uint32_t origin_frozen_ms;
  uint32_t arm_request_count;
  uint32_t stream_start_ms, mode_request_ms;
  uint32_t mode_request_count;
  uint32_t landed_at_ms, land_request_ms, last_tx_ms;
  uint32_t landed_state_ms, landed_since_ms, state_request_ms, disarm_request_ms;
  uint32_t range_ms, range_request_ms, landed_request_ms;
  uint32_t takeoff_started_ms, airborne_since_ms, airborne_range_ms;
  uint32_t waypoint_index;
  float x, y, z, vx, vy, vz, home_x, home_y, home_z;
  float setpoint_x, setpoint_y, setpoint_up;
  float setpoint_vx, setpoint_vy, setpoint_vup;
  float setpoint_ax, setpoint_ay, setpoint_aup;
  float relative_x, relative_y, relative_up;
  float range_m, ground_range_m, takeoff_origin_z;
  float takeoff_release_height_m;
  float takeoff_hold_x, takeoff_hold_y;
  uint8_t range_valid, ground_range_valid, takeoff_pending;
  uint8_t home_valid, origin_frozen, config_valid;
  uint32_t rx_frame_started_ms;
  uint32_t rx_gap_count, last_rx_gap_ms;
  uint8_t last_arm_ack_result;
  uint32_t last_arm_ack_ms, last_status_ms;
  uint8_t last_mode_ack_result;
  uint32_t last_mode_ack_ms;
  uint16_t estimator_flags;
  uint32_t estimator_ms, rx_estimators;
  char last_status[51];
  FlightConfig config;
  uint32_t config_applied_seq;
  uint32_t rx_bytes, rx_frames, rx_heartbeats, rx_positions;
  uint32_t rx_arm_acks, rx_statuses, last_rx_msgid;
  uint32_t imu_request_ms; /* gyro diagnostic subscription only */
  /* Independent indoor, level-floor consistency monitor. Never drives thrust. */
  uint32_t safety_fault, safety_fault_ms, safety_wait;
  uint32_t estimator_request_ms, attitude_request_ms, attitude_ms;
  uint32_t safety_height_since_ms, safety_direction_since_ms;
  uint32_t safety_height_hard_since_ms, safety_height_recover_since_ms;
  uint32_t safety_height_wait_since_ms;
  uint8_t safety_height_wait;
  uint32_t safety_range_seen_ms, safety_previous_range_ms;
  uint32_t safety_height_samples, safety_direction_samples;
  uint32_t safety_land_requests;
  uint32_t safety_estimate_bad_since_ms;
  uint8_t system_state, range_sensor_id, range_sensor_locked;
  uint8_t safety_reference_valid;
  uint8_t bench_yaw_valid;
  uint8_t bench_route_changed;
  uint32_t bench_route_complete_ms;
  float bench_yaw;
  /* Latched when the last waypoint's arrival action finishes; it makes the
   * camera frame valid. Cleared when a new task starts. */
  uint8_t vision_route_complete;
  uint8_t vision_gate_seen;
  /* Relative XYZ position waypoints after the last mission waypoint. */
  uint8_t vision_control_active;
  uint32_t vision_updates;
  VisionApproach approach;
  float vision_raw_x, vision_raw_y, vision_raw_z;
  float vision_error_x, vision_error_y, vision_depth;
  VisionServoCommand vision_command;
  int64_t vision_image_local_ns;
  uint8_t vision_velocity_mode;
  int64_t vision_gate_ns;
  uint64_t vision_last_frame_ns;
  uint32_t nav_request_ms, nav_stream_request_ms, yaw_step_ms;
  uint8_t vision_track_valid, yaw_active, nav_stream_kind;
  float yaw_setpoint;
  float roll, pitch, safety_ground_range, safety_reference_z;
  float safety_range_up, safety_height_error, safety_previous_range;
  float safety_previous_vz;
  GroundHeight ground_height;
  uint32_t range_boot_ms,height_wait_since_ms;
  uint8_t range_pending,height_ready;
  float height_agl,height_vup,target_height_agl,takeoff_origin_agl;
  int64_t height_safety_seen_ns;
  float vision_image_height_agl,vision_vertical_delta_down,vision_image_q[4];
  TakeoffProfile takeoff_profile;
  uint32_t control_period_ms,control_step_ms; /* requested / last executed */
  /* 0 inactive, 1 waiting for first image, 2 aligning, 3 released to approach. */
  uint32_t height_align_phase;
  float height_align_x,height_align_y,height_align_wait_up;
  VisionHeightStability height_align_stability;
  int64_t height_control_px4_ns,height_range_px4_ns,vision_height_range_px4_ns;
  int64_t vision_height_image_px4_ns;
  int64_t height_last_control_px4_ns;
  uint64_t vision_seen_frame_ns;
  int64_t vision_confirmed_local_ns,vision_pair_dt_ns; /* confirmed HEIGHT exposure / pose pair */
  uint32_t vision_camera_session,vision_time_mode,vision_coordinate_frame;
} FlightApp;

typedef void (*FlightSend)(const uint8_t *data, uint16_t len);

extern volatile uint32_t g_flight_resume_request;

void flight_init(FlightApp *app);
void flight_receive(FlightApp *app, uint8_t byte, uint32_t now_ms);
/* Discard ambiguous/stale RX data and stop an already active mission. */
void flight_receive_gap(FlightApp *app, uint32_t now_ms);
void flight_tick(FlightApp *app, uint32_t now_ms, FlightSend send);
void flight_publish_telemetry(const FlightApp *app, uint32_t now_ms,
                              uint32_t uart_error_code);

#endif
