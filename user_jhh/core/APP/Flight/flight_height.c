/* 离地高度适配：对齐测距与姿态时刻，保持 PX4 原始 NED 独立。 */
#include "flight_internal.h"

float flight_height_down(const FlightApp *a) { return a->home_z-a->height_agl; }
float flight_height_hold_up(const FlightApp *a) { return a->height_ready ? a->height_agl:0; }

int flight_height_at(const FlightApp *a,int64_t ns,float *up,float *vup,int64_t *range_ns)
{
  const GroundHeight *s=&a->ground_height;
  /* Choose the newest range no later than the requested time. Later range
     arrivals must not move an earlier exposure-time height into the future. */
  for(unsigned i=0;i<s->count;++i) {
    const GroundHeightSample *b=&s->history[(s->head+GROUND_HEIGHT_HISTORY-1-i)%GROUND_HEIGHT_HISTORY];
    if(b->ns>ns) continue;
    if(ns-b->ns>GROUND_HEIGHT_PREDICT_NS) return 0;
    float delta;
    if(!nav_vertical_motion(b->ns,ns,&delta,vup)) return 0;
    *up=b->up+delta;
    if(!isfinite(*up) || *up<0) return 0;
    if(range_ns) *range_ns=b->ns;
    return 1;
  }
  return 0;
}

void flight_height_update(FlightApp *a,uint32_t now)
{
  int64_t clock=nav_now_ns(now);
  a->height_ready=0;
  a->height_control_px4_ns=0;a->height_range_px4_ns=0;
  if(!nav_clock_valid(&g_nav_fusion.px4_clock,clock)) {
    a->ground_height.head=a->ground_height.count=0;
    a->ground_height.status=GROUND_HEIGHT_NO_TIME;return;
  }
  if(a->range_pending && a->range_valid) {
    int64_t sample=nav_sample_ns(a->range_boot_ms,clock);
    float q[4],rates[3];
    if(sample<0) {
      a->ground_height.status=GROUND_HEIGHT_NO_TIME;
      a->range_pending=0;++a->ground_height.rejected;
    } else if(nav_attitude_at(sample,q,rates)) {
      /* rf_tz_m corrects the visual target only. A negative visual offset
         must not invalidate ground AGL or block the pre-arm height check. */
      float mount[3]={a->config.rf_tx_m,a->config.rf_ty_m,0};
      ground_height_observe_mounted(&a->ground_height,sample,a->range_m,q,
          a->config.climb_accel_m_s2,mount);
      a->range_pending=0;
    } else {
      /* Wait for bracketing attitude; NEVER use receive-time current pose. */
      a->ground_height.status=GROUND_HEIGHT_NO_ATTITUDE;
      if((uint32_t)(now-a->range_ms)>250u) {
        a->range_pending=0;++a->ground_height.rejected;
      }
    }
  }
  a->height_control_px4_ns=clock+g_nav_fusion.px4_clock.offset_ns;
  a->height_ready=(uint8_t)flight_height_at(a,a->height_control_px4_ns,
      &a->height_agl,&a->height_vup,&a->height_range_px4_ns);
  if(!a->height_ready && a->ground_height.status==GROUND_HEIGHT_OK)
    a->ground_height.status=GROUND_HEIGHT_STALE;
  if(a->height_ready) a->relative_up=a->height_agl;
}

void flight_height_align_begin(FlightApp *a)
{
  float ignored;
  flight_route_waypoint(&a->config,a->config.extra_count,
      &a->height_align_x,&a->height_align_y,&ignored);
  a->height_align_wait_up=a->height_agl;
  a->height_align_phase=1;
  a->height_align_stability=(VisionHeightStability){0};
  memset(&a->approach,0,sizeof(a->approach));
  /* Start the vertical trajectory from actual height AND velocity. Keep
     the previous command separately so transitions obey its slew limit. */
  a->approach.height_plan.reference_down=flight_height_down(a);
  a->approach.height_plan.path_velocity=-a->height_vup;
  a->approach.height_plan.initialized=1;
}

void flight_height_align_step(FlightApp *a,uint32_t now,float dt)
{
  VisionApproach *s=&a->approach;
  flight_vision_height_goal(a,now);
  float horizontal_accel=fminf(a->config.horizontal_accel_m_s2,
      a->config.horizontal_tracking_accel_m_s2);
  float speed=hypotf(a->setpoint_vx,a->setpoint_vy);
  float factor=speed>0 ? fmaxf(0,1-horizontal_accel*dt/speed):0;
  float oldx=a->setpoint_vx,oldy=a->setpoint_vy,oldv=a->setpoint_vup;
  a->setpoint_x=a->height_align_x;a->setpoint_y=a->height_align_y;
  a->setpoint_vx*=factor;a->setpoint_vy*=factor;
  a->setpoint_ax=(a->setpoint_vx-oldx)/dt;a->setpoint_ay=(a->setpoint_vy-oldy)/dt;
  float goal=a->home_z-(s->height.samples ? a->target_height_agl:a->height_align_wait_up);
  s->height_plan.measurement_delay_s=0; /* measured vz, no range-difference filter */
  float command=vision_height_hold_velocity(&s->height_plan,goal,flight_height_down(a),
      -a->height_vup,-oldv,a->config.vision_height_align_speed_m_s,
      a->config.vision_height_align_accel_m_s2,dt);
  a->setpoint_up=a->home_z-s->height_plan.reference_down;
  a->setpoint_vup=-command;a->setpoint_aup=(a->setpoint_vup-oldv)/dt;
  memcpy(s->velocity,(float[3]){a->setpoint_vx,a->setpoint_vy,command},sizeof(s->velocity));
  int ready=s->height.samples && a->height_ready &&
      hypotf(a->vx,a->vy)<.3f && hypotf(a->setpoint_vx,a->setpoint_vy)<.01f &&
      !a->safety_height_wait && !a->safety_estimate_bad_since_ms;
  if(vision_height_stable(&a->height_align_stability,now,ready,goal,
      flight_height_down(a),-a->height_vup,a->config.vision_height_tolerance_m,
      a->config.vision_height_stable_speed_m_s,a->config.vision_height_stable_ms)) {
    /* A lost image does not erase the last accepted world target. Preserve
       its estimate and executing reference when beginning the approach. */
    VisionHeightEstimate estimate=s->height;VisionHeightPlan plan=s->height_plan;
    float p[3]={a->x,a->y,flight_height_down(a)},v[3]={a->vx,a->vy,-a->height_vup};
    float target[3];memcpy(target,s->target,sizeof(target));
    vision_approach_target(s,p,target,v);
    s->height=estimate;s->height_plan=plan;
    s->height.phase=HEIGHT_APPROACH;s->height.base_down=s->height.down;
    s->height.base_valid=1;
    s->height.initial_distance=hypotf(target[0]-p[0],target[1]-p[1]);
    s->velocity[0]=a->setpoint_vx;s->velocity[1]=a->setpoint_vy;s->velocity[2]=command;
    a->height_align_phase=3;a->vision_control_active=a->vision_track_valid=1;
  }
}
