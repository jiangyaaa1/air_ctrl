#ifndef NAV_LOG_H
#define NAV_LOG_H
#include "nav_fusion.h"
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
} NavLogSnapshot;

/* Both strings end with a comma, immediately before maxicam_uart2_hex. */
const char *nav_log_columns(void);
int nav_log_csv(char *output, size_t capacity, const NavLogSnapshot *snapshot);
#endif
