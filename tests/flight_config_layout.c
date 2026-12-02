#include "flight_config_generated.h"
#include "flight_config_validation.h"
#include "flight_app.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* Emit the actual C layout for comparison with the Web/SWD encoder. */
int main(int argc,char **argv)
{
  FlightConfig c=FLIGHT_CONFIG_DEFAULTS;
  if(argc==2 && strcmp(argv[1],"safety")==0) {
    FlightSafetyTelemetry s={.version=2,.height_ready=1,.height_age_ms=50,
      .height_frame=1,.height_agl=1.2f,.height_vup=.3f,.target_height_agl=1.4f,
      .px4_relative_up=.9f,.waiting=11};
    size_t bytes=offsetof(FlightSafetyTelemetry,bench_frd_valid);
    return fwrite(&s,bytes,1,stdout)==1 ? 0:4;
  } else if(argc==2 && strcmp(argv[1],"validate")==0) {
    if(fread(&c,sizeof(c),1,stdin)!=1) return 2;
    return flight_config_valid(&c) ? 0 : 3;
  } else if(argc==2 && strcmp(argv[1],"fixture")==0) {
    c.target_x_m=1.25f;c.target_y_m=-2.5f;
    c.extra_count=2;
    c.extra_waypoints[0]=(FlightWaypoint){4.5f,-.75f,1.25f};
    c.extra_waypoints[1]=(FlightWaypoint){-6,2.25f,1.5f};
    c.waypoint_actions[0]=FLIGHT_ACTION_NEXT;
    c.waypoint_actions[1]=c.waypoint_actions[2]=FLIGHT_ACTION_HOLD;
    c.horizontal_tracking_accel_m_s2=7;
    c.safety_tilt_limit_deg=55.5f;
    c.vision_climb_rate_m_s=2.25f;
    c.takeoff_accel_m_s2=.75f;
    c.vision_height_tolerance_m=.125f;
    c.vision_height_stable_speed_m_s=.25f;
    c.vision_height_stable_ms=1750;
    c.vision_height_align_speed_m_s=.45f;
    c.vision_height_align_accel_m_s2=.75f;
    c.cam_tx_m=0.11f;
    c.cam_ty_m=0.22f;
    c.cam_tz_m=0.33f;
    c.cam_roll_deg=1.25f;
    c.cam_pitch_deg=-2.5f;
    c.cam_yaw_deg=12.5f;
    c.rf_tx_m=-0.03f;
    c.rf_ty_m=0.04f;
    c.rf_tz_m=0.06f;
    c.vis_time_mode=1u;
    c.vis_latency_ms=55.0f;
    c.hit_tx_m=0.1f;
    c.hit_ty_m=0.2f;
    c.hit_tz_m=0.03f;
    c.vision_height_approach_speed_m_s=0.45f;
    c.vision_height_approach_accel_m_s2=0.75f;
    c.vision_height_gate_calibrated=1u;
    c.vision_height_gate_half_m=0.2f;
    c.vision_height_consist_frames=5u;
    c.vision_height_consist_span_m=0.08f;
    c.vision_height_pitch_rate_rad_s=0.7f;
    c.vision_height_min_dist_m=0.5f;
    c.vision_height_max_dist_m=15.0f;
    c.vision_height_blind_lock_m=0.65f;
    c.vision_height_loss_lock_ms=250u;
    c.vision_height_window_gap_ms=400u;

  } else if(argc!=1) return 2;
  if(!flight_config_valid(&c)) return 3;
  return fwrite(&c,sizeof(c),1,stdout)==1 ? 0 : 4;
}
