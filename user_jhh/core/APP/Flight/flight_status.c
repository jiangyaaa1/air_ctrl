/* 遥测模块：汇总应用、保护和导航诊断，发布 SWD/日志快照。 */
#include "flight_internal.h"

volatile uint32_t g_flight_telemetry_seq = 0;
volatile FlightTelemetry g_flight_telemetry = { .abi_version = FLIGHT_TELEMETRY_ABI };
volatile FlightSafetyTelemetry g_flight_safety = { .version = 1u };
volatile uint32_t g_flight_safety_seq;

void flight_publish_telemetry(const FlightApp *a, uint32_t now,
                              uint32_t uart_error_code)
{
  FlightTelemetry t = {0};
  mavlog_flush();
  t.abi_version = FLIGHT_TELEMETRY_ABI;
  t.build_id = g_flight_build_id;
  t.now_ms = now;
  t.config_applied_seq = a->config_applied_seq;
  t.target_sysid = a->target_sysid;
  t.armed = a->armed;
  t.offboard = a->offboard;
  t.terminal = a->terminal;
  t.landing = a->landing;
  t.heartbeat_age_ms = a->heartbeat_ms ? now - a->heartbeat_ms : UINT32_MAX;
  t.position_age_ms = a->position_ms ? now - a->position_ms : UINT32_MAX;
  t.arm_request_count = a->arm_request_count;
  t.last_arm_ack_result = a->last_arm_ack_result;
  t.arm_ack_age_ms = a->last_arm_ack_ms ? now - a->last_arm_ack_ms : UINT32_MAX;
  t.mode_request_count = a->mode_request_count;
  t.last_mode_ack_result = a->last_mode_ack_result;
  t.mode_ack_age_ms = a->last_mode_ack_ms ? now - a->last_mode_ack_ms : UINT32_MAX;
  t.rx_bytes = a->rx_bytes;
  t.rx_frames = a->rx_frames;
  t.rx_heartbeats = a->rx_heartbeats;
  t.rx_positions = a->rx_positions;
  t.rx_arm_acks = a->rx_arm_acks;
  t.rx_statuses = a->rx_statuses;
  t.last_rx_msgid = a->last_rx_msgid;
  t.uart_error_code = uart_error_code;
  t.estimator_flags = a->estimator_flags;
  t.estimator_age_ms = a->estimator_ms ? now - a->estimator_ms : UINT32_MAX;
  t.rx_estimators = a->rx_estimators;
  t.waypoint_index = a->waypoint_index;
  t.waypoint_count = a->config.extra_count + 1u;
  t.x = a->x; t.y = a->y; t.z = a->z;
  /* Task state may stop updating after terminal; telemetry must stay live. */
  t.relative_x = a->home_valid ? a->x - a->home_x : 0.0f;
  t.relative_y = a->home_valid ? a->y - a->home_y : 0.0f;
  t.relative_up = a->height_agl;
  t.home_x = a->home_x; t.home_y = a->home_y; t.home_z = a->home_z;
  t.setpoint_x = a->setpoint_x;
  t.setpoint_y = a->setpoint_y;
  t.setpoint_up = a->setpoint_up;
  memcpy(t.last_status, a->last_status, sizeof(a->last_status));
  t.mission_phase = a->mission_phase;
  t.landed_state = a->landed_state;
  t.ground_confirmed = a->ground_confirmed;
  t.landed_state_age_ms = a->landed_state_ms ? now - a->landed_state_ms : UINT32_MAX;
  /* Retain the Web telemetry ABI; removed impact diagnostics remain zero. */
  t.imu_age_ms = UINT32_MAX;
  ++g_flight_telemetry_seq;
  __asm__ volatile ("" ::: "memory");
  g_flight_telemetry = t;
  __asm__ volatile ("" ::: "memory");
  ++g_flight_telemetry_seq;

  FlightSafetyTelemetry safety = {
    .version = 2u, .fault = a->safety_fault, .fault_ms = a->safety_fault_ms,
    .waiting = a->safety_wait,
    .range_age_ms = a->range_ms ? now - a->range_ms : UINT32_MAX,
    .attitude_age_ms = a->attitude_ms ? now - a->attitude_ms : UINT32_MAX,
    .land_requests = a->safety_land_requests,
    .measured_up = a->height_agl, .height_error = a->safety_height_error,
    .roll = a->roll, .pitch = a->pitch,
    .height_ready=a->height_ready,.height_status=a->ground_height.status,
    .height_age_ms=UINT32_MAX,.height_frame=1u,
    .height_agl=a->height_agl,.height_vup=a->height_vup,
    .target_height_agl=(a->vision_control_active ||
      (a->height_align_phase==2 && a->approach.height.samples)) ? a->target_height_agl :
      (a->waypoint_index ? a->config.extra_waypoints[a->waypoint_index-1u].up_m:a->config.target_up_m),
    .px4_relative_up=a->home_z-a->z,
    .vision_route_complete = a->vision_route_complete ? 1u : 0u,
    .vision_control = a->vision_control_active ? 1u : 0u,
    .vision_age_ms = UINT32_MAX
  };
  if (a->bench_route_complete_ms && !a->bench_route_changed &&
      a->bench_yaw_valid &&
      flight_data_fresh(now, a->attitude_ms, SAFETY_ATTITUDE_MS) &&
      (int32_t)(a->attitude_ms - a->bench_route_complete_ms) > 0) {
    /* First column of Rz(yaw) * Ry(pitch) * Rx(roll) for FRD (1, 0, 0) m.
     * Roll does not contribute to the fixed vector's first column. */
    float horizontal = cosf(a->pitch);
    safety.bench_frd_valid = 1u;
    safety.bench_ned_n = horizontal * cosf(a->bench_yaw);
    safety.bench_ned_e = horizontal * sinf(a->bench_yaw);
    safety.bench_ned_d = -sinf(a->pitch);
  }
  /* Record the camera's FRD vector in NED, only once every waypoint's
   * arrival action has finished. Without flight_data_fresh data the last waypoint's
   * configured mode keeps running unchanged. */
  const VisionPose *vision = vision_uart_rx_pose();
  if (a->vision_route_complete && vision->valid && vision->rx_ms != 0u) {
    uint32_t age = (uint32_t)(now - vision->rx_ms);
    safety.vision_age_ms = age;
    safety.vision_frd_x = vision->x;
    safety.vision_frd_y = vision->y;
    safety.vision_frd_z = vision->z;
    if(vision->coordinate_frame==VISION_FRAME_OPENCV) {
      const float rad=.01745329252f;
      float raw[3]={vision->x,vision->y,vision->z},frd[3];
      float rpy[3]={a->config.cam_roll_deg*rad,a->config.cam_pitch_deg*rad,a->config.cam_yaw_deg*rad};
      float translation[3]={a->config.cam_tx_m,a->config.cam_ty_m,a->config.cam_tz_m};
      if(nav_camera_to_body(raw,rpy,translation,frd)) {
        safety.vision_frd_x=frd[0];safety.vision_frd_y=frd[1];safety.vision_frd_z=frd[2];
      }
    }
    if(a->vision_track_valid && vision->timestamp_ns==a->vision_last_frame_ns &&
       nav_now_ns(now)-a->vision_image_local_ns<=NAV_IMAGE_MAX_AGE_NS) {
      safety.vision_valid=1u;
    }
  } else if (a->vision_route_complete && vision->rx_ms != 0u) {
    safety.vision_age_ms = (uint32_t)(now - vision->rx_ms);
  }
  if (a->vision_control_active) {
    safety.vision_raw_x = a->vision_raw_x;
    safety.vision_raw_y = a->vision_raw_y;
    safety.vision_raw_z = a->vision_raw_z;
    if(a->vision_track_valid) {
      safety.vision_ned_n=a->approach.target[0]-a->x;
      safety.vision_ned_e=a->approach.target[1]-a->y;
      safety.vision_ned_d=a->approach.target[2]-flight_height_down(a);
    }
  }
  int64_t clock=nav_now_ns(now);
  if(a->ground_height.count && nav_clock_valid(&g_nav_fusion.px4_clock,clock)) {
    int64_t sample=a->ground_height.history[(a->ground_height.head+GROUND_HEIGHT_HISTORY-1u)%GROUND_HEIGHT_HISTORY].ns;
    int64_t age=clock+g_nav_fusion.px4_clock.offset_ns-sample;
    if(age>=0) safety.height_age_ms=(uint32_t)(age/1000000LL);
  }
  safety.nav_status=g_nav_fusion.status;
  safety.nav_px4_sync=nav_clock_valid(&g_nav_fusion.px4_clock,clock);
  safety.nav_camera_sync=nav_clock_valid(&g_nav_fusion.camera_clock,clock);
  safety.nav_px4_offset_ns=g_nav_fusion.px4_clock.offset_ns;
  safety.nav_camera_offset_ns=g_nav_fusion.camera_clock.offset_ns;
  safety.nav_image_px4_ns=a->vision_track_valid ?
      a->vision_image_local_ns+g_nav_fusion.px4_clock.offset_ns : 0;
  safety.nav_image_age_ms=a->vision_image_local_ns>0 ?
    (uint32_t)((clock-a->vision_image_local_ns)/1000000LL):UINT32_MAX;
  safety.nav_attitude_ms=g_nav_fusion.attitude_boot_ms;
  safety.nav_position_ms=g_nav_fusion.position_boot_ms;
  safety.nav_imu_time_usec=g_nav_fusion.imu_time_usec;
  memcpy(safety.nav_gyro,g_nav_fusion.gyro_rad_s,sizeof(safety.nav_gyro));
  safety.nav_yaw_target=a->yaw_setpoint;safety.nav_yaw_active=a->yaw_active;
  NavLogSnapshot *log=&safety.nav_log;
  log->version=13;log->snapshot_ms=now;log->local_now_ns=clock;
  log->px4=g_nav_fusion.px4_clock;log->camera=g_nav_fusion.camera_clock;
  log->diag=g_nav_diag;
  log->camera_ready=g_vision_uart_stats.camera_ready;
  log->camera_sessions=g_vision_uart_stats.camera_sessions;
  log->camera_requests=g_vision_uart_stats.sync_requests;
  log->camera_replies=g_vision_uart_stats.sync_replies;
  log->camera_accepted=g_vision_uart_stats.sync_accepted;
  log->camera_crc_errors=g_vision_uart_stats.crc_errors;
  log->camera_format_errors=g_vision_uart_stats.format_errors;
  log->camera_frames=g_vision_uart_stats.frames;
  log->camera_duplicates=g_vision_uart_stats.duplicate_frames;
  log->attitude_count=g_nav_fusion.attitude_count;log->position_count=g_nav_fusion.position_count;
  log->fused=g_nav_fusion.fused;log->rejected_samples=g_nav_fusion.rejected_samples;
  log->mount_valid=g_nav_fusion.mount_valid;
  log->estimator_age_ms=t.estimator_age_ms;log->attitude_age_ms=safety.attitude_age_ms;
  if(log->attitude_count) log->latest_attitude_ns=g_nav_fusion.attitudes[
      (g_nav_fusion.attitude_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE].ns;
  if(log->position_count) log->latest_position_ns=g_nav_fusion.positions[
      (g_nav_fusion.position_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE].ns;
  log->attempt=g_nav_fusion.attempt;
  log->image_aim_valid=vision->valid && vision->aim_valid;
  log->image_track_valid=a->vision_track_valid;
  log->setpoint_frame=1u;
  log->image_error_x_ppm=(int32_t)(a->vision_error_x*1000000.0f);
  log->image_error_y_ppm=(int32_t)(a->vision_error_y*1000000.0f);
  log->optical_depth_mm=(int32_t)(a->vision_depth*1000.0f);
  log->forward_mm_s=(int32_t)(a->vision_command.forward*1000.0f);
  log->down_mm_s=(int32_t)(a->vision_command.down*1000.0f);
  log->yaw_rate_mrad_s=(int32_t)(a->vision_command.yaw_rate*1000.0f);
  log->approach_phase=a->approach.phase;
  log->target_n_mm=(int32_t)(a->approach.target[0]*1000.0f);
  log->target_e_mm=(int32_t)(a->approach.target[1]*1000.0f);
  log->target_d_mm=(int32_t)(a->approach.target[2]*1000.0f);
  log->terminal_mm_s=(int32_t)(a->config.vision_pursuit_speed_m_s*1000.0f);
  log->actual_speed_mm_s=(int32_t)(hypotf(hypotf(a->vx,a->vy),a->vz)*1000.0f);
  uint32_t height_now=a->safety_fault ? a->safety_fault_ms : now;
  log->height_over_limit_ms=a->safety_height_since_ms ?
      height_now-a->safety_height_since_ms : 0u;
  log->height_wait_ms=a->safety_height_wait_since_ms ?
      height_now-a->safety_height_wait_since_ms : 0u;
  log->height_recover_ms=a->safety_height_recover_since_ms ?
      height_now-a->safety_height_recover_since_ms : 0u;
  for(unsigned k=0;k<3;++k) log->command_ned_mm_s[k]=
      (int32_t)(a->approach.velocity[k]*1000.0f);
  const VisionHeightEstimate *height=&a->approach.height;
  const VisionHeightPlan *plan=&a->approach.height_plan;
  log->height_raw_d_mm=(int32_t)(height->raw_down*1000);
  log->height_estimated_d_mm=(int32_t)(height->down*1000);
  log->height_distance_mm=(int32_t)(height->distance*1000);
  log->height_gain_ppm=(uint32_t)(height->gain*1000000);
  log->height_confidence_ppm=(uint32_t)(height->confidence*1000000);
  log->height_samples=height->samples;log->height_rejected=height->rejected;
  log->height_eta_ms=(uint32_t)(plan->eta*1000);
  log->height_plan_flags=plan->flags;
  /* Clamp diagnostics before integer conversion: a last-millisecond goal
     correction may require enormous ideal acceleration without being sent. */
#define HEIGHT_MM(value) ((int32_t)fmaxf(-2147483000.0f,fminf(2147483000.0f,(value)*1000)))
  log->height_reference_d_mm_s=HEIGHT_MM(plan->reference_velocity);
  log->height_required_mm_s=(int32_t)fminf(2147483000.0f,plan->required_speed*1000);
  log->height_required_mm_s2=(int32_t)fminf(2147483000.0f,plan->required_accel*1000);
  log->height_zero_effort_error_mm=(int32_t)(plan->zero_effort_error*1000);
  log->crossing_height_error_mm=(int32_t)(a->approach.crossing_height_error*1000);
  log->crossing_d_mm_s=(int32_t)(a->approach.crossing_vertical_speed*1000);
  log->height_path_d_mm=HEIGHT_MM(plan->reference_down);
  log->height_path_d_mm_s=HEIGHT_MM(plan->path_velocity);
  log->height_path_d_mm_s2=HEIGHT_MM(plan->path_accel);
  log->height_accel_min_mm_s2=HEIGHT_MM(plan->required_accel_min);
  log->height_accel_max_mm_s2=HEIGHT_MM(plan->required_accel_max);
  log->height_command_d_mm_s2=HEIGHT_MM(plan->command_accel);
  log->ground_height_valid=a->height_ready;log->ground_height_status=a->ground_height.status;
  log->ground_height_age_ms=safety.height_age_ms;log->height_frame=1u;
  log->ground_height_agl_mm=HEIGHT_MM(a->height_agl);
  log->ground_height_vup_mm_s=HEIGHT_MM(a->height_vup);
  log->target_height_agl_mm=HEIGHT_MM(safety.target_height_agl);
  log->px4_relative_up_mm=HEIGHT_MM(a->home_z-a->z);
  log->ground_height_raw_mm=HEIGHT_MM(a->ground_height.raw_up);
  log->ground_height_samples=a->ground_height.accepted;
  log->ground_height_rejected=a->ground_height.rejected;
  log->target_image_height_agl_mm=HEIGHT_MM(a->vision_image_height_agl);
  log->target_delta_down_mm=HEIGHT_MM(a->vision_vertical_delta_down);
  for(unsigned k=0;k<4;++k) log->target_image_q_ppm[k]=(int32_t)(a->vision_image_q[k]*1000000);
  log->height_tracking_accel_mm_s2=HEIGHT_MM(plan->tracking_accel);
  log->height_tracking_horizon_ms=(uint32_t)(plan->tracking_horizon*1000);
  log->horizontal_response_ms=(uint32_t)(a->approach.horizontal_response_s*1000);
  log->horizontal_response_samples=a->approach.horizontal_response_samples;
  log->takeoff_profile_active=a->takeoff_profile.active;
  log->takeoff_profile_flags=a->takeoff_profile.flags;
  log->takeoff_reference_vup_mm_s=HEIGHT_MM(a->takeoff_profile.velocity);
  log->takeoff_reference_aup_mm_s2=HEIGHT_MM(a->takeoff_profile.accel);
  log->takeoff_reference_lead_mm=HEIGHT_MM(a->takeoff_profile.height-a->height_agl);
  log->control_period_ms=a->control_period_ms;log->control_step_ms=a->control_step_ms;
  log->height_required_mm_s3=HEIGHT_MM(plan->required_jerk);
  log->height_predicted_arrival_error_mm=HEIGHT_MM(plan->predicted_arrival_error);
  log->height_align_phase=a->height_align_phase;
  log->height_align_stable_ms=a->height_align_stability.active ?
      (uint32_t)fminf((float)a->config.vision_height_stable_ms,
                     (float)(now-a->height_align_stability.since_ms)):0;
  log->height_visual_agl_mm=height->samples ? HEIGHT_MM(a->home_z-height->raw_down):0;
  log->height_reference_agl_mm=HEIGHT_MM(a->setpoint_up);
  log->height_control_px4_ns=a->height_last_control_px4_ns;
  log->height_feedback_px4_ns=a->height_control_px4_ns;
  log->height_range_px4_ns=a->height_range_px4_ns;
  log->height_image_px4_ns=a->vision_height_image_px4_ns;
  log->height_image_range_px4_ns=a->vision_height_range_px4_ns;
  log->clock_old_ticks=g_nav_diag.old_tick_count;
  log->vision_height_phase=height->phase;log->vision_reject_reason=height->reject_reason;
  log->vision_window_count=height->window_count;log->vision_base_valid=height->base_valid;
  log->vision_gate_enabled=a->config.vision_height_gate_calibrated;
  log->vision_base_agl_mm=height->base_valid ? HEIGHT_MM(a->home_z-height->base_down):0;
  log->vision_confirmed_agl_mm=height->samples ? HEIGHT_MM(a->home_z-height->down):0;
  log->vision_pair_dt_us=(int32_t)(a->vision_pair_dt_ns/1000LL);
  log->vision_time_mode=a->vision_time_mode;log->vision_coordinate_frame=a->vision_coordinate_frame;
  memcpy(log->vision_reject_counts,height->rejected_by_reason,sizeof(log->vision_reject_counts));
#undef HEIGHT_MM
  ++g_flight_safety_seq;
  __asm__ volatile ("" ::: "memory");
  g_flight_safety = safety;
  __asm__ volatile ("" ::: "memory");
  ++g_flight_safety_seq;
}

