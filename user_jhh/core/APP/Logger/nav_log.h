#ifndef NAV_LOG_H
#define NAV_LOG_H
#include "nav_fusion.h"
#include "vision_height.h"
#include <stddef.h>

/* Published by the flight task under g_flight_safety_seq; never read the
 * mutable fusion state from the SD task (64-bit fields can otherwise tear). */
typedef struct {
  uint32_t version, snapshot_ms;
  int64_t local_now_ns;
  NavClock px4, camera;
  NavDiagnostics diag;
  uint32_t camera_ready, camera_sessions, camera_requests, camera_replies, camera_accepted;
  uint32_t camera_crc_errors, camera_format_errors, camera_frames, camera_duplicates;
  uint32_t attitude_count, position_count, fused, rejected_samples, mount_valid;
  uint32_t estimator_age_ms, attitude_age_ms;
  int64_t latest_attitude_ns, latest_position_ns;
  NavAttempt attempt;
  uint32_t image_aim_valid, image_track_valid, setpoint_frame;
  int32_t image_error_x_ppm, image_error_y_ppm, optical_depth_mm;
  int32_t forward_mm_s, down_mm_s, yaw_rate_mrad_s;
  uint32_t approach_phase;
  int32_t target_n_mm,target_e_mm,target_d_mm,terminal_mm_s,actual_speed_mm_s;
  int32_t command_ned_mm_s[3];
  uint32_t height_over_limit_ms, height_wait_ms, height_recover_ms;
  int32_t height_raw_d_mm, height_estimated_d_mm, height_distance_mm;
  uint32_t height_gain_ppm, height_confidence_ppm, height_samples, height_rejected;
  uint32_t height_eta_ms, height_plan_flags;
  int32_t height_reference_d_mm_s, height_required_mm_s, height_required_mm_s2;
  int32_t height_zero_effort_error_mm, crossing_height_error_mm, crossing_d_mm_s;
  int32_t height_path_d_mm, height_path_d_mm_s, height_path_d_mm_s2;
  int32_t height_accel_min_mm_s2, height_accel_max_mm_s2, height_command_d_mm_s2;
  uint32_t ground_height_valid,ground_height_status,ground_height_age_ms,height_frame;
  int32_t ground_height_agl_mm,ground_height_vup_mm_s,target_height_agl_mm;
  int32_t px4_relative_up_mm,ground_height_raw_mm;
  uint32_t ground_height_samples,ground_height_rejected;
  int32_t target_image_height_agl_mm,target_delta_down_mm,target_image_q_ppm[4];
  int32_t height_tracking_accel_mm_s2;
  uint32_t height_tracking_horizon_ms,horizontal_response_ms,horizontal_response_samples;
  uint32_t takeoff_profile_active,takeoff_profile_flags;
  int32_t takeoff_reference_vup_mm_s,takeoff_reference_aup_mm_s2,takeoff_reference_lead_mm;
  uint32_t control_period_ms,control_step_ms;
  int32_t height_required_mm_s3,height_predicted_arrival_error_mm;
  uint32_t height_align_phase,height_align_stable_ms;
  int32_t height_visual_agl_mm,height_reference_agl_mm;
  int64_t height_control_px4_ns,height_range_px4_ns;
  int64_t height_image_px4_ns,height_image_range_px4_ns;
  int64_t height_feedback_px4_ns;
  uint32_t clock_old_ticks,vision_height_phase,vision_reject_reason;
  uint32_t vision_window_count,vision_base_valid,vision_gate_enabled;
  int32_t vision_base_agl_mm,vision_confirmed_agl_mm,vision_pair_dt_us;
  uint32_t vision_time_mode,vision_coordinate_frame;
  uint32_t vision_reject_counts[REJECT_DUPLICATE_FRAME+1];
} NavLogSnapshot;

/* Both strings end with a comma, immediately before maxicam_uart2_hex. */
const char *nav_log_columns(void);
int nav_log_csv(char *output, size_t capacity, const NavLogSnapshot *snapshot);
#endif
