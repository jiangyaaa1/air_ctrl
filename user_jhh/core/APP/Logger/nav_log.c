#include "nav_log.h"
#include <string.h>
#include <limits.h>

/* One schema generates both the CSV header and row, keeping their order equal.
 * Use decimal strings: newlib-nano printf does not support %lld. */
#define NAV_LOG_FIELDS(X) \
  X(U, "maxicam_sync_log_version", version) \
  X(U, "maxicam_sync_snapshot_ms", snapshot_ms) \
  X(S, "maxicam_stm32_now_ns", local_now_ns) \
  X(U, "maxicam_px4_sync_samples", px4.samples) \
  X(U, "maxicam_px4_sync_rejected", px4.rejected) \
  X(U, "maxicam_px4_sync_reject_reason", px4.last_reject) \
  X(S, "maxicam_px4_sync_pending_ns", px4.pending_ns) \
  X(S, "maxicam_px4_sync_last_good_ns", px4.last_good_ns) \
  X(S, "maxicam_px4_sync_best_rtt_ns", px4.best_rtt_ns) \
  X(S, "maxicam_px4_sync_request_local_ns", px4.request_ns) \
  X(S, "maxicam_px4_sync_echo_local_ns", px4.echo_ns) \
  X(S, "maxicam_px4_sync_remote_rx_ns", px4.remote_rx_ns) \
  X(S, "maxicam_px4_sync_remote_tx_ns", px4.remote_tx_ns) \
  X(S, "maxicam_px4_sync_reply_local_ns", px4.reply_local_ns) \
  X(S, "maxicam_px4_sync_last_rtt_ns", px4.last_rtt_ns) \
  X(S, "maxicam_px4_sync_sample_offset_ns", px4.last_offset_ns) \
  X(U, "maxicam_camera_sync_samples", camera.samples) \
  X(U, "maxicam_camera_sync_rejected", camera.rejected) \
  X(U, "maxicam_camera_sync_reject_reason", camera.last_reject) \
  X(S, "maxicam_camera_sync_pending_ns", camera.pending_ns) \
  X(S, "maxicam_camera_sync_last_good_ns", camera.last_good_ns) \
  X(S, "maxicam_camera_sync_best_rtt_ns", camera.best_rtt_ns) \
  X(S, "maxicam_camera_sync_request_local_ns", camera.request_ns) \
  X(S, "maxicam_camera_sync_echo_local_ns", camera.echo_ns) \
  X(S, "maxicam_camera_sync_remote_rx_ns", camera.remote_rx_ns) \
  X(S, "maxicam_camera_sync_remote_tx_ns", camera.remote_tx_ns) \
  X(S, "maxicam_camera_sync_reply_local_ns", camera.reply_local_ns) \
  X(S, "maxicam_camera_sync_last_rtt_ns", camera.last_rtt_ns) \
  X(S, "maxicam_camera_sync_sample_offset_ns", camera.last_offset_ns) \
  X(U, "maxicam_px4_sync_requests", diag.px4_requests) \
  X(U, "maxicam_px4_sync_replies", diag.px4_replies) \
  X(U, "maxicam_px4_sync_accepted", diag.px4_accepted) \
  X(U, "maxicam_px4_sync_wrong_target", diag.px4_wrong_target) \
  X(U, "maxicam_px4_peer_sync_requests", diag.px4_peer_requests) \
  X(U, "maxicam_px4_attitude_frames", diag.attitude_frames) \
  X(U, "maxicam_px4_position_frames", diag.position_frames) \
  X(U, "maxicam_px4_gyro_frames", diag.gyro_frames) \
  X(U, "maxicam_camera_ready", camera_ready) \
  X(U, "maxicam_camera_sessions", camera_sessions) \
  X(U, "maxicam_camera_sync_requests", camera_requests) \
  X(U, "maxicam_camera_sync_replies", camera_replies) \
  X(U, "maxicam_camera_sync_accepted", camera_accepted) \
  X(U, "maxicam_camera_crc_errors", camera_crc_errors) \
  X(U, "maxicam_camera_format_errors", camera_format_errors) \
  X(U, "maxicam_camera_frames", camera_frames) \
  X(U, "maxicam_camera_duplicate_frames", camera_duplicates) \
  X(U, "maxicam_attitude_history_count", attitude_count) \
  X(U, "maxicam_position_history_count", position_count) \
  X(U, "maxicam_fused_count", fused) \
  X(U, "maxicam_rejected_sensor_samples", rejected_samples) \
  X(U, "maxicam_mount_valid", mount_valid) \
  X(U, "maxicam_estimator_age_ms", estimator_age_ms) \
  X(U, "maxicam_attitude_age_ms", attitude_age_ms) \
  X(S, "maxicam_latest_attitude_px4_ns", latest_attitude_ns) \
  X(S, "maxicam_latest_position_px4_ns", latest_position_ns) \
  X(U, "maxicam_attempt_sequence", attempt.sequence) \
  X(U, "maxicam_attempt_status", attempt.status) \
  X(U, "maxicam_attempt_image_camera_ns", attempt.camera_image_ns) \
  X(S, "maxicam_attempt_stm32_ns", attempt.local_now_ns) \
  X(S, "maxicam_attempt_image_stm32_ns", attempt.image_local_ns) \
  X(S, "maxicam_attempt_image_px4_ns", attempt.image_px4_ns) \
  X(S, "maxicam_attempt_attitude_before_px4_ns", attempt.attitude_before_ns) \
  X(S, "maxicam_attempt_attitude_after_px4_ns", attempt.attitude_after_ns) \
  X(S, "maxicam_attempt_position_before_px4_ns", attempt.position_before_ns) \
  X(S, "maxicam_attempt_position_after_px4_ns", attempt.position_after_ns) \
  X(U, "maxicam_px4_sync_compat_accepted", diag.px4_compat_accepted) \
  X(U, "maxicam_px4_sync_unmatched_echo", diag.px4_unmatched_echo) \
  X(U, "maxicam_px4_sync_other_source", diag.px4_other_source) \
  X(U, "maxicam_px4_sync_reply_target_system", diag.px4_reply_target_system) \
  X(U, "maxicam_px4_sync_reply_target_component", diag.px4_reply_target_component) \
  X(U, "maxicam_px4_sync_reply_wire_len", diag.px4_reply_wire_len) \
  X(U, "maxicam_px4_sync_reply_echo_matched", diag.px4_reply_echo_matched) \
  X(S, "maxicam_px4_sync_reply_tc1_ns", diag.px4_reply_tc1_ns) \
  X(S, "maxicam_px4_sync_reply_ts1_ns", diag.px4_reply_ts1_ns) \
  X(S, "maxicam_px4_sync_reply_stm32_ns", diag.px4_reply_local_ns) \
  X(U, "maxicam_image_aim_valid", image_aim_valid) \
  X(U, "maxicam_image_track_valid", image_track_valid) \
  X(U, "maxicam_setpoint_frame", setpoint_frame) \
  X(S, "maxicam_image_error_x_ppm", image_error_x_ppm) \
  X(S, "maxicam_image_error_y_ppm", image_error_y_ppm) \
  X(S, "maxicam_optical_depth_mm", optical_depth_mm) \
  X(S, "maxicam_forward_mm_s", forward_mm_s) \
  X(S, "maxicam_down_mm_s", down_mm_s) \
  X(S, "maxicam_yaw_rate_mrad_s", yaw_rate_mrad_s) \
  X(U, "maxicam_approach_phase", approach_phase) \
  X(S, "maxicam_target_n_mm", target_n_mm) \
  X(S, "maxicam_target_e_mm", target_e_mm) \
  X(S, "maxicam_target_d_mm", target_d_mm) \
  X(S, "maxicam_terminal_speed_mm_s", terminal_mm_s) \
  X(S, "maxicam_actual_speed_mm_s", actual_speed_mm_s) \
  X(S, "maxicam_command_n_mm_s", command_ned_mm_s[0]) \
  X(S, "maxicam_command_e_mm_s", command_ned_mm_s[1]) \
  X(S, "maxicam_command_d_mm_s", command_ned_mm_s[2]) \
  X(U, "maxicam_height_over_limit_ms", height_over_limit_ms) \
  X(U, "maxicam_height_wait_ms", height_wait_ms) \
  X(U, "maxicam_height_recover_ms", height_recover_ms) \
  X(S, "maxicam_height_raw_d_mm", height_raw_d_mm) \
  X(S, "maxicam_height_estimated_d_mm", height_estimated_d_mm) \
  X(S, "maxicam_height_distance_mm", height_distance_mm) \
  X(U, "maxicam_height_gain_ppm", height_gain_ppm) \
  X(U, "maxicam_height_confidence_ppm", height_confidence_ppm) \
  X(U, "maxicam_height_samples", height_samples) \
  X(U, "maxicam_height_rejected", height_rejected) \
  X(U, "maxicam_height_eta_ms", height_eta_ms) \
  X(U, "maxicam_height_plan_flags", height_plan_flags) \
  X(S, "maxicam_height_reference_d_mm_s", height_reference_d_mm_s) \
  X(S, "maxicam_height_required_mm_s", height_required_mm_s) \
  X(S, "maxicam_height_required_mm_s2", height_required_mm_s2) \
  X(S, "maxicam_height_zero_effort_error_mm", height_zero_effort_error_mm) \
  X(S, "maxicam_crossing_height_error_mm", crossing_height_error_mm) \
  X(S, "maxicam_crossing_d_mm_s", crossing_d_mm_s) \
  X(S, "maxicam_height_path_d_mm", height_path_d_mm) \
  X(S, "maxicam_height_path_d_mm_s", height_path_d_mm_s) \
  X(S, "maxicam_height_path_d_mm_s2", height_path_d_mm_s2) \
  X(S, "maxicam_height_accel_min_mm_s2", height_accel_min_mm_s2) \
  X(S, "maxicam_height_accel_max_mm_s2", height_accel_max_mm_s2) \
  X(S, "maxicam_height_command_d_mm_s2", height_command_d_mm_s2) \
  X(U, "ground_height_valid", ground_height_valid) \
  X(U, "ground_height_status", ground_height_status) \
  X(U, "ground_height_age_ms", ground_height_age_ms) \
  X(U, "height_coordinate_frame", height_frame) \
  X(S, "ground_height_agl_mm", ground_height_agl_mm) \
  X(S, "ground_height_vup_mm_s", ground_height_vup_mm_s) \
  X(S, "target_height_agl_mm", target_height_agl_mm) \
  X(S, "px4_relative_up_mm", px4_relative_up_mm) \
  X(S, "ground_height_raw_mm", ground_height_raw_mm) \
  X(U, "ground_height_samples", ground_height_samples) \
  X(U, "ground_height_rejected", ground_height_rejected) \
  X(S, "target_image_height_agl_mm", target_image_height_agl_mm) \
  X(S, "target_delta_down_mm", target_delta_down_mm) \
  X(S, "target_image_qw_ppm", target_image_q_ppm[0]) \
  X(S, "target_image_qx_ppm", target_image_q_ppm[1]) \
  X(S, "target_image_qy_ppm", target_image_q_ppm[2]) \
  X(S, "target_image_qz_ppm", target_image_q_ppm[3]) \
  X(S, "maxicam_height_tracking_accel_mm_s2", height_tracking_accel_mm_s2) \
  X(U, "maxicam_height_tracking_horizon_ms", height_tracking_horizon_ms) \
  X(U, "maxicam_horizontal_response_ms", horizontal_response_ms) \
  X(U, "maxicam_horizontal_response_samples", horizontal_response_samples) \
  X(U, "takeoff_profile_active", takeoff_profile_active) \
  X(U, "takeoff_profile_flags", takeoff_profile_flags) \
  X(S, "takeoff_reference_vup_mm_s", takeoff_reference_vup_mm_s) \
  X(S, "takeoff_reference_aup_mm_s2", takeoff_reference_aup_mm_s2) \
  X(S, "takeoff_reference_lead_mm", takeoff_reference_lead_mm) \
  X(U, "control_period_ms", control_period_ms) \
  X(U, "control_step_ms", control_step_ms) \
  X(S, "maxicam_height_required_mm_s3", height_required_mm_s3) \
  X(S, "maxicam_height_predicted_arrival_error_mm", height_predicted_arrival_error_mm) \
  X(U, "height_align_phase", height_align_phase) \
  X(U, "height_align_stable_ms", height_align_stable_ms) \
  X(S, "height_visual_agl_mm", height_visual_agl_mm) \
  X(S, "height_reference_agl_mm", height_reference_agl_mm) \
  X(S, "height_control_px4_ns", height_control_px4_ns) \
  X(S, "height_range_px4_ns", height_range_px4_ns) \
  X(S, "height_image_px4_ns", height_image_px4_ns) \
  X(S, "height_image_range_px4_ns", height_image_range_px4_ns) \
  X(S, "height_feedback_px4_ns", height_feedback_px4_ns) \
  X(U, "stm32_old_tick_count", clock_old_ticks) \
  X(U, "vision_height_phase", vision_height_phase) \
  X(U, "vision_height_reject_reason", vision_reject_reason) \
  X(U, "vision_height_window_count", vision_window_count) \
  X(U, "vision_height_base_valid", vision_base_valid) \
  X(U, "vision_height_gate_enabled", vision_gate_enabled) \
  X(S, "vision_height_base_agl_mm", vision_base_agl_mm) \
  X(S, "vision_height_confirmed_agl_mm", vision_confirmed_agl_mm) \
  X(S, "vision_pair_dt_us", vision_pair_dt_us) \
  X(U, "vision_timestamp_mode", vision_time_mode) \
  X(U, "vision_coordinate_frame", vision_coordinate_frame) \
  X(U, "vision_reject_valid_count", vision_reject_counts[0]) \
  X(U, "vision_reject_time_count", vision_reject_counts[1]) \
  X(U, "vision_reject_pitch_rate_count", vision_reject_counts[2]) \
  X(U, "vision_reject_distance_count", vision_reject_counts[3]) \
  X(U, "vision_reject_gate_count", vision_reject_counts[4]) \
  X(U, "vision_reject_inconsistent_count", vision_reject_counts[5]) \
  X(U, "vision_reject_terminal_count", vision_reject_counts[6]) \
  X(U, "vision_reject_bad_count", vision_reject_counts[7]) \
  X(U, "vision_reject_duplicate_count", vision_reject_counts[8])

const char *nav_log_columns(void)
{
#define COLUMN(kind, name, field) name ","
  return NAV_LOG_FIELDS(COLUMN);
#undef COLUMN
}

int nav_log_csv(char *output,size_t capacity,const NavLogSnapshot *s)
{
  size_t used=0;
  char value[22];
  if(!output || !capacity || !s) return -1;
  output[0]=0;
#define FORMAT_U(field) nav_format_u64(value,(uint64_t)s->field)
#define FORMAT_S(field) nav_format_i64(value,(int64_t)s->field)
#define FIELD(kind, name, field) do { \
    FORMAT_##kind(field); \
    size_t length=strlen(value); \
    if(length+1u>=capacity-used) return -1; \
    memcpy(output+used,value,length);used+=length; \
    output[used++]=',';output[used]=0; \
  } while(0);
  NAV_LOG_FIELDS(FIELD)
#undef FIELD
#undef FORMAT_S
#undef FORMAT_U
  return used>(size_t)INT_MAX ? -1 : (int)used;
}

