/* 视觉任务：曝光时刻刚体变换、观测门控与高度状态机。 */
#include "flight_internal.h"

static int64_t exposure_local(const FlightApp *a,const VisionPose *v,int64_t now,uint32_t tick)
{
  if(a->config.vis_time_mode==1)
    return now-(int64_t)(uint32_t)(tick-v->rx_ms)*1000000LL-
        (int64_t)(a->config.vis_latency_ms*1000000.0f);
  if(!nav_clock_valid(&g_nav_fusion.camera_clock,now)) return -1;
  return (int64_t)v->timestamp_ns-g_nav_fusion.camera_clock.offset_ns;
}

int flight_vision_raw_ready(FlightApp *a,uint32_t now)
{
  const VisionPose *v=vision_uart_rx_pose();
  /* A camera reboot starts a new timestamp domain. Keep the last confirmed
     world height, but never join a confirmation window across sessions. */
  if(a->vision_camera_session!=g_vision_uart_stats.camera_sessions) {
    a->vision_camera_session=g_vision_uart_stats.camera_sessions;
    a->vision_seen_frame_ns=a->vision_last_frame_ns=0;
    a->approach.height.seen_image_ns=a->approach.height.window_image_ns=0;
    a->approach.height.window_count=a->approach.height.window_head=0;
  }
  if(!v->valid || !a->vision_gate_ns || !a->height_ready ||
     !flight_data_fresh(now,v->rx_ms,VISION_POSE_FRESH_MS) ||
     v->timestamp_ns<=a->vision_seen_frame_ns) return 0;
  if(!a->bench_yaw_valid || !flight_data_fresh(now,a->attitude_ms,SAFETY_ATTITUDE_MS)) {
    g_nav_fusion.status=NAV_NO_ATTITUDE;return 0;
  }
  int64_t clock=nav_now_ns(now),image=exposure_local(a,v,clock,now);
  if(image<0 || image>clock || clock-image>NAV_IMAGE_MAX_AGE_NS) {
    g_nav_fusion.status=NAV_IMAGE_TIME;
    a->vision_seen_frame_ns=v->timestamp_ns;
    vision_height_reject(&a->approach.height,REJECT_TIME_OUT_OF_RANGE);return 0;
  }
  if(image<a->vision_gate_ns ||
     (a->approach.phase==APPROACH_DONE && image<=a->vision_gate_ns)) {
    g_nav_fusion.status=NAV_BEFORE_GATE;return 0;
  }
  g_nav_fusion.status=NAV_OK;return 1;
}

void flight_vision_height_goal(FlightApp *a,uint32_t now)
{
  VisionHeightEstimate *h=&a->approach.height;
  if(!h->samples) return;
  if(a->approach.phase==APPROACH_FLYING) {
    float d=hypotf(a->approach.target[0]-a->x,a->approach.target[1]-a->y);
    int64_t age=nav_now_ns(now)-a->vision_confirmed_local_ns;
    uint32_t ms=age>0 ? (uint32_t)(age/1000000LL):0;
    vision_height_terminal_update(h,d,ms,a->config.vision_height_blind_lock_m,
        a->config.vision_height_loss_lock_ms);
  }
  if(h->phase!=TERMINAL_LOCK) {
    /* Exact world-up lever arm at CURRENT attitude, including roll and z
       cosine. The approximate -z-x*sin(pitch) omits these terms. */
    float hit_up=a->config.hit_tx_m*sinf(a->pitch)+
        a->config.hit_ty_m*cosf(a->pitch)*sinf(a->roll)+
        a->config.hit_tz_m*cosf(a->pitch)*cosf(a->roll);
    a->approach.target[2]=h->down+hit_up;
  }
  a->target_height_agl=a->home_z-a->approach.target[2];
}

/* Height-only checks never decide whether a time-paired planar observation
   can replace X/Y. Their timestamp is separate from planar/yaw freshness. */
static int flight_vision_observe_height(FlightApp *a,const VisionPose *v,
                                      const NavSolution *solution,int64_t now)
{
  const FlightConfig *c=&a->config;
  float image_height,image_vup;int64_t range_ns=0;
  a->vision_height_image_px4_ns=solution->image_px4_ns;
  a->vision_height_range_px4_ns=0;a->vision_image_height_agl=0;
  a->vision_vertical_delta_down=solution->relative_at_image[2];
  memcpy(a->vision_image_q,solution->q,sizeof(a->vision_image_q));
  if(!flight_height_at(a,solution->image_px4_ns,&image_height,&image_vup,&range_ns)) {
    vision_height_reject(&a->approach.height,REJECT_TIME_OUT_OF_RANGE);return 0;
  }
  a->vision_image_height_agl=image_height;
  a->vision_height_range_px4_ns=range_ns;
  /* Apply the visual-only downward offset once at the exposure pose. */
  float down_projection=1-2*(solution->q[1]*solution->q[1]+solution->q[2]*solution->q[2]);
  float target_agl=image_height-solution->relative_at_image[2]+c->rf_tz_m*down_projection;
  float distance=hypotf(solution->relative_at_image[0],solution->relative_at_image[1]);
  float age=(float)(now-solution->image_local_ns)*1e-9f;
  float quality=(1-.75f*fminf(1,age/.3f))/(1+hypotf(solution->rates[0],solution->rates[1]));
  if(v->aim_valid && (fabsf(v->image_error_x)>1 || fabsf(v->image_error_y)>1)) quality*=.25f;
  VisionHeightFilterConfig filter={c->vision_height_consist_frames,c->vision_height_window_gap_ms,
      c->vision_height_consist_span_m,c->vision_height_pitch_rate_rad_s,
      c->vision_height_min_dist_m,c->vision_height_max_dist_m,c->vision_height_gate_half_m,
      c->vision_height_gate_calibrated};
  float roll=atan2f(2*(solution->q[0]*solution->q[1]+solution->q[2]*solution->q[3]),
      1-2*(solution->q[1]*solution->q[1]+solution->q[2]*solution->q[2]));
  /* MAVLink body rates -> actual pitch angle rate at the exposure pose. */
  float pitch_rate=solution->rates[1]*cosf(roll)-solution->rates[2]*sinf(roll);
  return vision_height_observe_filtered(&a->approach.height,a->home_z-target_agl,distance,
      quality,v->timestamp_ns,pitch_rate,&filter);
}

static int flight_vision_planar_target(FlightApp *a,const NavSolution *solution)
{
  VisionApproach *s=&a->approach;
  /* Preserve the final BODY goal when height is locked, including any
     already-frozen contact-point compensation. Never use rejected raw Z. */
  float down=s->height.samples ? s->target[2]:flight_height_down(a);
  float target[3]={solution->target_ned[0],solution->target_ned[1],down};
  if(a->height_align_phase==1 || a->height_align_phase==2 || !s->height.samples) {
    memcpy(s->target,target,sizeof(target));
    /* Cache X/Y while holding the alignment position. A partial height
       window cannot release horizontal flight before real stable alignment. */
    if(s->height.samples && (a->height_align_phase==1 || a->height_align_phase==2))
      a->height_align_phase=2;
    return 1;
  }
  float position[3]={a->x,a->y,flight_height_down(a)};
  float velocity[3]={a->vx,a->vy,-a->height_vup};
  VisionHeightEstimate estimate=s->height;VisionHeightPlan plan=s->height_plan;
  if(!vision_approach_target(s,position,target,velocity)) return 0;
  s->height=estimate;s->height_plan=plan;
  return 1;
}

int flight_vision_accept_raw(FlightApp *a)
{
  const VisionPose *v=vision_uart_rx_pose();
  const FlightConfig *c=&a->config;
  uint32_t tick=HAL_GetTick();int64_t now=nav_now_ns(tick);
  /* Shared validity checks still reject the WHOLE observation. Braking
     cannot be interrupted by any replacement target, even a valid one. */
  if(a->approach.phase==APPROACH_BRAKING || !flight_vision_raw_ready(a,tick)) return 0;
  int64_t image=exposure_local(a,v,now,tick);
  a->vision_time_mode=c->vis_time_mode;a->vision_coordinate_frame=v->coordinate_frame;
  if(g_nav_fusion.attitude_count)
    a->vision_pair_dt_ns=g_nav_fusion.attitudes[
        (g_nav_fusion.attitude_head+NAV_HISTORY_SIZE-1)%NAV_HISTORY_SIZE].ns-
        (image+g_nav_fusion.px4_clock.offset_ns);
  float frd[3]={v->x,v->y,v->z};NavSolution solution;
  if(v->coordinate_frame==VISION_FRAME_OPENCV) {
    const float rad=.01745329252f;
    float rpy[3]={c->cam_roll_deg*rad,c->cam_pitch_deg*rad,c->cam_yaw_deg*rad};
    float t[3]={c->cam_tx_m,c->cam_ty_m,c->cam_tz_m};
    if(!nav_camera_to_body(frd,rpy,t,frd)) {
      a->vision_seen_frame_ns=v->timestamp_ns;
      vision_height_reject(&a->approach.height,REJECT_BAD_OBSERVATION);return 0;
    }
  }
  /* FRD is already at the body origin: do NOT apply camera t/R twice.
     No receive-time attitude fallback and no attitude/position extrapolation. */
  if(!nav_fuse_exposure(image,frd,now,&solution)) {
    /* A delivery tail <=20ms may wait for a real bracketing sample. Never
       extrapolate attitude or silently use the latest pose. */
    int64_t px4=image+g_nav_fusion.px4_clock.offset_ns;
    if(g_nav_fusion.status==NAV_NO_ATTITUDE && g_nav_fusion.attitude_count) {
      int64_t newest=g_nav_fusion.attitudes[
          (g_nav_fusion.attitude_head+NAV_HISTORY_SIZE-1)%NAV_HISTORY_SIZE].ns;
      if(px4>newest && px4-newest<=20000000LL) return 0;
    }
    if(g_nav_fusion.status==NAV_NO_POSITION && g_nav_fusion.position_count) {
      int64_t newest=g_nav_fusion.positions[
          (g_nav_fusion.position_head+NAV_HISTORY_SIZE-1)%NAV_HISTORY_SIZE].ns;
      if(px4>newest && px4-newest<=20000000LL) return 0;
    }
    a->vision_seen_frame_ns=v->timestamp_ns;
    vision_height_reject(&a->approach.height,g_nav_fusion.status==NAV_BAD_VECTOR ?
        REJECT_BAD_OBSERVATION:REJECT_TIME_OUT_OF_RANGE);return 0;
  }
  a->vision_seen_frame_ns=v->timestamp_ns;
  a->vision_pair_dt_ns=g_nav_fusion.attitudes[
      (g_nav_fusion.attitude_head+NAV_HISTORY_SIZE-1)%NAV_HISTORY_SIZE].ns-solution.image_px4_ns;
  if(a->approach.phase==APPROACH_DONE) {
    /* A new round first aligns at the current holding position. */
    flight_height_align_begin(a);
    a->height_align_x=a->x-a->home_x;a->height_align_y=a->y-a->home_y;
  }
  flight_vision_height_goal(a,tick);
  VisionHeightEstimate previous=a->approach.height;
  float previous_down=a->approach.target[2];
  int64_t previous_height_time=a->vision_confirmed_local_ns;
  int height_updated=flight_vision_observe_height(a,v,&solution,now);
  /* Resolve the body-height/contact goal before replacing planar X/Y.
     Entering the blind zone below must freeze this resolved goal. */
  if(height_updated) {
    a->vision_confirmed_local_ns=solution.image_local_ns;
    flight_vision_height_goal(a,tick);
  }
  if(!flight_vision_planar_target(a,&solution)) {
    a->approach.height=previous;a->approach.target[2]=previous_down;
    a->target_height_agl=a->home_z-previous_down;
    a->vision_confirmed_local_ns=previous_height_time;return 0;
  }
  /* Planar-only frames must NOT renew the height-loss lock timer. */
  flight_vision_height_goal(a,tick);
  if(a->height_align_phase!=1 && a->height_align_phase!=2) {
    a->setpoint_x=a->approach.target[0]-a->home_x;
    a->setpoint_y=a->approach.target[1]-a->home_y;
    a->setpoint_up=a->approach.height_plan.initialized ?
        a->home_z-a->approach.height_plan.reference_down:a->height_agl;
  }
  a->vision_raw_x=v->x;a->vision_raw_y=v->y;a->vision_raw_z=v->z;
  a->vision_error_x=v->image_error_x;a->vision_error_y=v->image_error_y;
  a->vision_depth=v->optical_depth;a->vision_updates=v->updates;
  a->vision_image_local_ns=solution.image_local_ns;
  a->vision_last_frame_ns=v->timestamp_ns;a->vision_track_valid=1u;
  return 1;
}

void flight_vision_yaw_command(FlightApp *a,uint32_t now)
{
  const VisionPose *v=vision_uart_rx_pose();
  int64_t clock=nav_now_ns(now);
  uint32_t elapsed=a->yaw_step_ms ? now-a->yaw_step_ms : a->config.setpoint_period_ms;
  a->yaw_step_ms=now;
  /* Only the planar-accepted, current image may steer yaw; a height-only
     rejection does not block it. Translation follows its stored NED target
     independently when image centering is unavailable. */
  if(a->approach.phase==APPROACH_FLYING && g_nav_tracking_config.yaw_enabled &&
     v->valid && v->aim_valid && v->timestamp_ns==a->vision_last_frame_ns &&
     flight_data_fresh(now,v->rx_ms,VISION_POSE_FRESH_MS) &&
     a->bench_yaw_valid && flight_data_fresh(now,a->attitude_ms,SAFETY_ATTITUDE_MS) &&
     (a->config.vis_time_mode==1 || nav_clock_valid(&g_nav_fusion.camera_clock,clock)) &&
     clock>=a->vision_image_local_ns &&
     clock-a->vision_image_local_ns<=NAV_IMAGE_MAX_AGE_NS) {
    float limit=g_nav_tracking_config.yaw_rate_limit_rad_s;
    a->vision_command.yaw_rate=vision_servo_yaw_step(a->vision_command.yaw_rate,
        a->vision_error_x,limit,(float)(elapsed>200u ? 200u : elapsed)*.001f);
    a->yaw_active=isfinite(limit) && limit>0.0f && limit<=1.570796327f;
  } else a->vision_command.yaw_rate=0.0f;
}

void flight_vision_hold(FlightApp *a)
{
  if(a->height_align_phase==1 || a->height_align_phase==2)
    a->height_align_stability=(VisionHeightStability){0};
  if(!a->vision_track_valid) return;
  a->vision_track_valid=0u;
  memset(a->approach.velocity,0,sizeof(a->approach.velocity));
  /* A protection pause breaks the flight reference. Resume from measured
     height/speed, rather than replaying a trajectory advanced before the stop. */
  a->approach.height_plan.initialized=0u;
  a->approach.horizontal_measured_valid=0u;
  /* A protection pause can hold here; the stored tracking target and its raw
     observation remain unchanged and resume once the protection clears. */
  a->setpoint_x=a->relative_x;a->setpoint_y=a->relative_y;
  a->setpoint_up=a->relative_up;
  a->setpoint_vx=a->setpoint_vy=a->setpoint_vup=0;
  a->setpoint_ax=a->setpoint_ay=a->setpoint_aup=0;
  memset(&a->vision_command,0,sizeof(a->vision_command));
  a->vision_velocity_mode=0u;a->yaw_active=0u;
}

