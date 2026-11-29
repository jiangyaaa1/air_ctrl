#include "flight_app.h"
#include "flight_config_generated.h"
#include "flight_config_validation.h"
#include "flight_build_id.h"
#include "mavlink_log.h"
#include "vision_uart_rx.h"
#include "main.h"
#include <math.h>
#include <string.h>

/* SWD writes this RAM config while the CPU runs. Odd seq means incomplete. */
volatile uint32_t g_flight_config_seq = 0;
/* The web bridge increments this only after a confirmed, disarmed landing. */
volatile uint32_t g_flight_resume_request = 0;
volatile uint32_t g_flight_build_id = FLIGHT_BUILD_ID;
volatile FlightConfig g_flight_config = FLIGHT_CONFIG_DEFAULTS;
volatile uint32_t g_flight_telemetry_seq = 0;
volatile FlightTelemetry g_flight_telemetry = { .abi_version = FLIGHT_TELEMETRY_ABI };
volatile FlightSafetyTelemetry g_flight_safety = { .version = 1u };
volatile uint32_t g_flight_safety_seq;

#define PHASE_FLYING 0u
#define PHASE_LANDING_TO_LOCK 1u
#define PHASE_REARM 2u
#define PHASE_WAIT_COMMAND 3u

/* The velocity feedforward may lead the measured along-track velocity by
   this much; the position setpoint has its own configurable lead limit. */
#define HORIZONTAL_SPEED_HEADROOM_M_S 1.0f
#define TAKEOFF_RANGE_FRESH_MS 1500u
#define TAKEOFF_CONFIRM_MS 500u
#define TAKEOFF_TIMEOUT_MS 20000u
#define TAKEOFF_CLEARANCE_M 0.20f
#define TAKEOFF_STABLE_CLEARANCE_M 0.80f
#define TAKEOFF_HEIGHT_TOLERANCE_M 0.20f
#define TAKEOFF_STABLE_VXY_M_S 0.35f
#define TAKEOFF_STABLE_VZ_M_S 0.20f

#define SAFETY_ESTIMATOR_MS 1500u
#define SAFETY_ATTITUDE_MS 500u
#define SAFETY_RANGE_MS 1500u
#define SAFETY_CONFIRM_MS 500u
#define SAFETY_ESTIMATE_BAD_MS 2000u
#define SAFETY_TILT_COS 0.8214f /* 25 degrees: tilted beams are not height truth. */
#define SAFETY_HEIGHT_ERROR_M 0.35f
#define SAFETY_HEIGHT_RECOVER_M 0.25f
#define SAFETY_HEIGHT_HARD_M 0.70f
#define TAKEOFF_HEIGHT_SETTLE_MS 2000u
#define SAFETY_HEIGHT_WAIT_MAX_MS 5000u

static int is_flythrough(uint32_t action)                                         //返回飞行通过||  飞行冲击跳过  ||  飞行冲击降落
{
  return action == FLIGHT_ACTION_FLY_THROUGH ||
         action == FLIGHT_ACTION_FLY_THROUGH_IMPACT_SKIP ||
         action == FLIGHT_ACTION_FLY_THROUGH_IMPACT_HOLD;
}

static void waypoint_xy_up(const FlightConfig *c, uint32_t index,
                           float *x, float *y, float *up)                         //
{
  if (index == 0u) {
    *x = c->target_x_m; *y = c->target_y_m; *up = c->target_up_m;
  } else {
    const FlightWaypoint *wp = &c->extra_waypoints[index - 1u];
    *x = wp->x_m; *y = wp->y_m; *up = wp->up_m;
  }
}

/* Speed through a waypoint is limited by the turn needed to pass within the
   configured XY arrival radius, and by the distance available to brake for
   the following waypoint. A reverse or zero-length horizontal leg stops. */
static float flythrough_speed(const FlightConfig *c, uint32_t index,
                              float accel, float speed_limit)
{
  float next_speed = 0.0f;
  for (int32_t i = (int32_t)c->extra_count - 1; i >= (int32_t)index; --i) {
    float px = 0.0f, py = 0.0f, ignored;
    float x, y, nx, ny;
    waypoint_xy_up(c, (uint32_t)i, &x, &y, &ignored);
    waypoint_xy_up(c, (uint32_t)i + 1u, &nx, &ny, &ignored);
    float out_x = nx - x, out_y = ny - y;
    float out_len = hypotf(out_x, out_y);
    float reachable = sqrtf(next_speed * next_speed + 2.0f * accel * out_len);
    if (!is_flythrough(c->waypoint_actions[i]) || out_len < 0.01f) {
      next_speed = 0.0f;
      continue;
    }
    if (i > 0)
      waypoint_xy_up(c, (uint32_t)i - 1u, &px, &py, &ignored);
    float in_x = x - px, in_y = y - py;
    float in_len = hypotf(in_x, in_y);
    if (in_len < 0.01f) {
      next_speed = 0.0f;
      continue;
    }
    float cosine = (in_x * out_x + in_y * out_y) / (in_len * out_len);
    cosine = fmaxf(-1.0f, fminf(1.0f, cosine));
    float corner_speed;
    if (cosine >= 0.9999f) corner_speed = speed_limit;
    else if (cosine <= -0.9999f) corner_speed = 0.0f;
    else {
      float tan_half = sqrtf((1.0f - cosine) / (1.0f + cosine));
      float radius = fminf(c->arrival_xy_m, c->horizontal_lead_m);
      corner_speed = sqrtf(accel * radius / tan_half);
    }
    next_speed = fminf(speed_limit,
                       fminf(corner_speed, reachable));
  }
  return next_speed;
}

static void advance_flythrough(FlightApp *a, const FlightConfig *c,
                               float accel, float speed_limit)
{
  while (a->waypoint_index < c->extra_count &&
         is_flythrough(c->waypoint_actions[a->waypoint_index])) {
    float x, y, up, px = 0.0f, py = 0.0f, ignored;
    waypoint_xy_up(c, a->waypoint_index, &x, &y, &up);
    if (a->waypoint_index > 0u)
      waypoint_xy_up(c, a->waypoint_index - 1u, &px, &py, &ignored);
    float dx = a->relative_x - x, dy = a->relative_y - y;
    float in_x = x - px, in_y = y - py;
    float in_len = hypotf(in_x, in_y);
    float xy_error = hypotf(dx, dy);
    float crossed = in_len > 0.01f ?
        (dx * in_x + dy * in_y) / in_len : -1.0f;
    float cross_track = in_len > 0.01f ?
        fabsf(dx * in_y - dy * in_x) / in_len : xy_error;
    float pass_speed = flythrough_speed(c, a->waypoint_index, accel,
                                        speed_limit);
    if (fabsf(a->relative_up - up) >= c->arrival_z_m ||
        (xy_error >= c->arrival_xy_m &&
         !(crossed >= 0.0f && cross_track < c->arrival_xy_m)) ||
        hypotf(a->vx, a->vy) > pass_speed + 0.3f)
      break;
    ++a->waypoint_index;
    /* Keep the previous output velocity through a turn. The trajectory's
       single slew limiter, below, must also govern waypoint transitions. */
    a->landed_at_ms = 0u;
  }
}

static void load_config(FlightApp *a)
{
  uint32_t before = g_flight_config_seq;
  FlightConfig next;
  if (before & 1u) return;
  __asm__ volatile ("" ::: "memory");
  next = g_flight_config;
  __asm__ volatile ("" ::: "memory");
  if (before != g_flight_config_seq || !flight_config_valid(&next))
    return;
  if (next.target_x_m != a->config.target_x_m ||
      next.target_y_m != a->config.target_y_m ||
      next.target_up_m != a->config.target_up_m ||
      next.extra_count != a->config.extra_count ||
      memcmp(next.extra_waypoints, a->config.extra_waypoints,
             sizeof(next.extra_waypoints)) != 0 ||
      memcmp(next.waypoint_actions, a->config.waypoint_actions,
             sizeof(next.waypoint_actions)) != 0) {
    a->landed_at_ms = 0;
    a->vision_route_complete = 0u;
    a->vision_control_active = 0u;
    if (a->origin_frozen) a->bench_route_changed = 1u;
  }
  a->config = next;
  a->config_valid = 1u;
  if (a->waypoint_index > a->config.extra_count)
    a->waypoint_index = a->config.extra_count;
  a->config_applied_seq = before;
}

static int fresh(uint32_t now, uint32_t last, uint32_t limit)
{ return last != 0u && (uint32_t)(now - last) <= limit; }

/* Accept a new relative XYZ after the mission gate. Current attitude only
   rotates FRD into PX4 local NED; no gyro/history target fusion is used. */
static int vision_raw_ready(FlightApp *a, uint32_t now)
{
  const VisionPose *v=vision_uart_rx_pose();
  if(!v->valid || !a->vision_gate_ns ||
     !fresh(now,v->rx_ms,VISION_POSE_FRESH_MS) ||
     v->timestamp_ns==a->vision_last_frame_ns) return 0;
  if(!a->bench_yaw_valid || !fresh(now,a->attitude_ms,SAFETY_ATTITUDE_MS)) {
    g_nav_fusion.status=NAV_NO_ATTITUDE;return 0;
  }
  int64_t clock=nav_now_ns(now);
  if(!nav_clock_valid(&g_nav_fusion.camera_clock,clock)) {
    g_nav_fusion.status=NAV_NO_SYNC;return 0;
  }
  int64_t image=(int64_t)v->timestamp_ns-g_nav_fusion.camera_clock.offset_ns;
  if(image<a->vision_gate_ns ||
     (a->approach.phase==APPROACH_DONE && image<=a->vision_gate_ns)) {
    g_nav_fusion.status=NAV_BEFORE_GATE;return 0;
  }
  if(image>clock || clock-image>NAV_IMAGE_MAX_AGE_NS) {
    g_nav_fusion.status=NAV_IMAGE_TIME;return 0;
  }
  if(!isfinite(v->x) || !isfinite(v->y) || !isfinite(v->z) ||
     hypotf(hypotf(v->x,v->y),v->z)>100.0f) return 0;
  a->vision_image_local_ns=image;
  g_nav_fusion.status=NAV_OK;
  return 1;
}
static void vision_accept_raw(FlightApp *a)
{
  const VisionPose *v=vision_uart_rx_pose();
  /* Freeze this frame's world waypoint once; duplicate transmissions must
     not repeatedly add the same relative displacement to a moving aircraft. */
  float cr=cosf(a->roll),sr=sinf(a->roll),cp=cosf(a->pitch),sp=sinf(a->pitch);
  float cy=cosf(a->bench_yaw),sy=sinf(a->bench_yaw);
  float north=cy*cp*v->x+(cy*sp*sr-sy*cr)*v->y+(cy*sp*cr+sy*sr)*v->z;
  float east=sy*cp*v->x+(sy*sp*sr+cy*cr)*v->y+(sy*sp*cr-cy*sr)*v->z;
  float down=-sp*v->x+cp*sr*v->y+cp*cr*v->z;
  float position[3]={a->x,a->y,a->z};
  float target[3]={a->x+north,a->y+east,a->z+down};
  float velocity[3]={a->vx,a->vy,a->vz};
  if(!vision_approach_target(&a->approach,position,target,velocity)) return;
  a->setpoint_x=a->approach.target[0]-a->home_x;
  a->setpoint_y=a->approach.target[1]-a->home_y;
  a->setpoint_up=a->home_z-a->approach.target[2];
  a->vision_raw_x=v->x;a->vision_raw_y=v->y;a->vision_raw_z=v->z;
  a->vision_error_x=v->image_error_x;a->vision_error_y=v->image_error_y;
  a->vision_depth=v->optical_depth;
  a->vision_updates=v->updates;
  a->vision_last_frame_ns=v->timestamp_ns;
  a->vision_track_valid=1u;
}
static void vision_hold(FlightApp *a)
{
  if(!a->vision_track_valid) return;
  a->vision_track_valid=0u;
  memset(a->approach.velocity,0,sizeof(a->approach.velocity));
  /* A protection pause can hold here; the stored tracking target and its raw
     observation remain unchanged and resume once the protection clears. */
  a->setpoint_x=a->relative_x;a->setpoint_y=a->relative_y;
  a->setpoint_up=a->relative_up;
  a->setpoint_vx=a->setpoint_vy=a->setpoint_vup=0;
  a->setpoint_ax=a->setpoint_ay=a->setpoint_aup=0;
  memset(&a->vision_command,0,sizeof(a->vision_command));
  a->vision_velocity_mode=0u;a->yaw_active=0u;
}

void flight_init(FlightApp *a)
{
  memset(a, 0, sizeof(*a));
  nav_init();
  mavlog_init(FLIGHT_BUILD_ID);
  a->resume_seen_seq = g_flight_resume_request;
  mav_parser_init(&a->parser);
  load_config(a);
}

void flight_receive_gap(FlightApp *a, uint32_t now)
{
  mavlog_gap(now);
  nav_reset_px4();
  mav_parser_init(&a->parser);
  a->rx_frame_started_ms = 0u;
  ++a->rx_gap_count;
  a->last_rx_gap_ms = now;
  a->heartbeat_ms = a->position_ms = a->range_ms = 0u;
  a->estimator_ms = a->landed_state_ms = 0u;
  a->range_valid = a->ground_range_valid = 0u;
  a->ground_confirmed = 0u;
  a->landed_since_ms = a->airborne_since_ms = 0u;
  a->ready_since_ms = a->stream_start_ms = 0u;
  a->safety_reference_valid = 0u;
  a->attitude_ms = 0u;
  /* A pre-gap disarmed observation cannot authorize an armed aircraft
     discovered after the gap. Require a new disarmed heartbeat. */
  a->ever_disarmed = 0u;
  a->resume_seen_seq = g_flight_resume_request;
  /* Ambiguous RX history cannot re-establish an active flight. Stop
     Offboard output and let the flight controller's loss policy act. */
  if (a->home_valid && a->armed) a->terminal = 1u;
}

void flight_receive(FlightApp *a, uint8_t byte, uint32_t now)
{
  MavMessage m;
  mavlog_byte(byte, now);
  ++a->rx_bytes;
  if (a->parser.state == 0u) a->rx_frame_started_ms = now;
  if (!mav_parse_byte(&a->parser, byte, &m)) return;
  /* A split or backlogged frame must not become newer as it is drained.
     This is a conservative receive timestamp, not a sensor sample clock. */
  now = a->rx_frame_started_ms;
  mavlog_parsed(&m, &a->parser, now);
  ++a->rx_frames;
  a->last_rx_msgid = m.msgid;
  if (m.msgid == 0 && m.len >= 9 && m.payload[5] == 12 && m.compid == 1) {
    if(a->target_sysid && (a->target_sysid!=m.sysid || a->target_compid!=m.compid))
      nav_reset_px4();
    ++a->rx_heartbeats;
    uint8_t was_armed = a->armed;
    uint8_t was_offboard = a->offboard;
    a->target_sysid = m.sysid; a->target_compid = m.compid;
    a->heartbeat_ms = now;
    a->armed = (m.payload[6] & 0x80u) != 0u;
    a->system_state = m.payload[7];
    uint32_t custom_mode = mav_get_u32(m.payload);
    a->offboard = ((custom_mode >> 16) & 0xFFu) == 6u;
    int land_mode = ((custom_mode >> 16) & 0xFFu) == 4u &&
                    ((custom_mode >> 24) & 0xFFu) == 6u;
    if (a->offboard) a->seen_offboard = 1;
    if (!a->armed) a->ever_disarmed = 1;
    if (was_armed && !a->armed &&
        !(a->mission_phase == PHASE_LANDING_TO_LOCK && a->ground_confirmed))
      a->terminal = 1;
    if (was_offboard && was_armed && !a->offboard &&
        !(a->mission_phase == PHASE_LANDING_TO_LOCK && land_mode))
      a->terminal = 1;
    if (a->mission_phase == PHASE_LANDING_TO_LOCK && a->armed &&
        !a->offboard && !land_mode)
      a->terminal = 1;
    if (a->mission_phase == PHASE_WAIT_COMMAND && a->armed)
      a->terminal = 1;
  } else if (m.msgid == 32 && m.len >= 28 && m.sysid == a->target_sysid &&
             m.compid == a->target_compid) {
    ++g_nav_diag.position_frames;
    float x = mav_get_float(m.payload + 4);
    float y = mav_get_float(m.payload + 8);
    float z = mav_get_float(m.payload + 12);
    float vx = mav_get_float(m.payload + 16);
    float vy = mav_get_float(m.payload + 20);
    float vz = mav_get_float(m.payload + 24);
    if (!isfinite(x) || !isfinite(y) || !isfinite(z) ||
        !isfinite(vx) || !isfinite(vy) || !isfinite(vz)) return;
    /* An EKF instance switch may change local Z by hundreds of metres while
       PX4 still tracks our old absolute NED target. Request Land immediately
       and stop streaming the invalid setpoint. */
    if (a->armed && a->origin_frozen && a->position_ms != 0u &&
        (uint32_t)(now - a->position_ms) <= 500u &&
        (hypotf(x - a->x, y - a->y) > 2.0f ||
         fabsf(z - a->z) > 2.0f)) {
      a->reset_abort = 1;
      a->landing = 1;
      a->terminal = 1;
    }
    /* The first waypoint is directly above home. A small, growing lateral
       departure at takeoff precedes the larger excursion seen in flight logs.
       Stop climbing and request Land before the general runaway limit. */
    if (a->config.takeoff_protection_enabled &&
        a->armed && a->offboard && a->origin_frozen &&
        a->origin_frozen_ms != 0u &&
        (uint32_t)(now - a->origin_frozen_ms) <= 6000u &&
        a->waypoint_index == 0u &&
        hypotf(a->config.target_x_m, a->config.target_y_m) < 0.01f &&
        !a->terminal && !a->landing && isfinite(vx) && isfinite(vy)) {
      float dx = x - a->home_x, dy = y - a->home_y;
      float distance = hypotf(dx, dy);
      if (distance > 0.08f && dx * vx + dy * vy > 0.20f * distance) {
        a->landing = 1;
        a->runaway_abort = 1;
        a->setpoint_x = a->setpoint_y = 0.0f;
        a->setpoint_up = fmaxf(0.0f, a->home_z - z);
        a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
        a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
      }
    }
    /* An uncommanded fast departure with a large target error is not a
       waypoint transition. Request PX4 Land immediately and stop climbing. */
    float runaway_speed = 2.0f * a->config.horizontal_speed_m_s;
    if(a->vision_control_active) runaway_speed=fmaxf(runaway_speed,
        2.0f*a->config.vision_pursuit_speed_m_s);
    if (a->armed && a->offboard && a->origin_frozen &&
        !a->terminal && !a->landing && isfinite(vx) && isfinite(vy) &&
        hypotf(x - a->home_x - a->setpoint_x,
               y - a->home_y - a->setpoint_y) > 0.20f &&
        hypotf(vx, vy) > fmaxf(1.0f, runaway_speed)) {
      a->landing = 1;
      a->runaway_abort = 1;
      a->setpoint_x = x - a->home_x;
      a->setpoint_y = y - a->home_y;
      a->setpoint_up = a->home_z - z;
      a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
      a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
    }
    const float measured_position[3]={x,y,z}, measured_velocity[3]={vx,vy,vz};
    nav_position(mav_get_u32(m.payload),measured_position,measured_velocity,nav_now_ns(HAL_GetTick()));
    ++a->rx_positions;
    a->x = x; a->y = y; a->z = z; a->position_ms = now;
    a->vx = vx; a->vy = vy; a->vz = vz;
  } else if (m.msgid == 77 && m.len >= 3 && m.sysid == a->target_sysid &&
             m.compid == a->target_compid) {
    uint16_t cmd = mav_get_u16(m.payload);
    if (cmd == 400u) {
      ++a->rx_arm_acks;
      a->last_arm_ack_result = m.payload[2];
      a->last_arm_ack_ms = now;
    } else if (cmd == 176u) {
      a->last_mode_ack_result = m.payload[2];
      a->last_mode_ack_ms = now;
    }
  } else if (m.msgid == 105 && m.len >= 62 &&
             m.sysid == a->target_sysid && m.compid == a->target_compid) {
    ++g_nav_diag.gyro_frames;
    if((mav_get_u16(m.payload+60)&0x38u)==0x38u) {
      const float gyro[3]={mav_get_float(m.payload+20),mav_get_float(m.payload+24),mav_get_float(m.payload+28)};
      nav_gyro(mav_get_u64(m.payload),gyro);
    }
    /* Acceleration no longer creates impact events or recovery latches. */
  } else if (m.msgid == 30 && m.len >= 28 &&
             m.sysid == a->target_sysid && m.compid == a->target_compid) {
    ++g_nav_diag.attitude_frames;
    float roll = mav_get_float(m.payload + 4);
    float pitch = mav_get_float(m.payload + 8);
    float yaw = mav_get_float(m.payload + 12);
    a->bench_yaw_valid = 0u;
    if (isfinite(roll) && isfinite(pitch) &&
        fabsf(roll) <= 3.142f && fabsf(pitch) <= 1.571f) {
      a->roll = roll; a->pitch = pitch; a->attitude_ms = now;
      if (isfinite(yaw) && fabsf(yaw) <= 3.142f) {
        a->bench_yaw = yaw;
        a->bench_yaw_valid = 1u;
        const float rpy[3]={roll,pitch,yaw};
        const float rates[3]={mav_get_float(m.payload+16),mav_get_float(m.payload+20),mav_get_float(m.payload+24)};
        nav_attitude(mav_get_u32(m.payload),rpy,rates,nav_now_ns(HAL_GetTick()));
      }
    }
  } else if(m.msgid==111 && m.len>=16) {
    if(!a->target_sysid || m.sysid!=a->target_sysid || m.compid!=a->target_compid) {
      ++g_nav_diag.px4_other_source;
      return;
    }
    int64_t tc1=(int64_t)mav_get_u64(m.payload), ts1=(int64_t)mav_get_u64(m.payload+8);
    if(tc1==0) ++g_nav_diag.px4_peer_requests;
    if(tc1>0) {
      int64_t received=nav_now_ns(HAL_GetTick());
      NavClock *clock=&g_nav_fusion.px4_clock;
      ++g_nav_diag.px4_replies;
      g_nav_diag.px4_reply_target_system=m.payload[16];
      g_nav_diag.px4_reply_target_component=m.payload[17];
      g_nav_diag.px4_reply_wire_len=a->parser.len;
      g_nav_diag.px4_reply_tc1_ns=tc1;g_nav_diag.px4_reply_ts1_ns=ts1;
      g_nav_diag.px4_reply_local_ns=received;
      int target_mismatch=(m.payload[16]!=0 && m.payload[16]!=245) ||
                          (m.payload[17]!=0 && m.payload[17]!=190);
      if(target_mismatch) ++g_nav_diag.px4_wrong_target;
      /* PX4 1.14--1.17 may send uninitialised TIMESYNC target extensions.
       * Match replies by the selected FCU system/component and the exact ts1
       * of our one outstanding request. Foreign/duplicate replies cannot
       * consume that request or change its clock. Keep RTT/jitter checks. */
      int matched=clock->pending_ns>0 && ts1==clock->pending_ns;
      g_nav_diag.px4_reply_echo_matched=(uint32_t)matched;
      if(!matched) { ++g_nav_diag.px4_unmatched_echo;return; }
      if(nav_sync_finish(clock,ts1,tc1,tc1,received)) {
        ++g_nav_diag.px4_accepted;
        if(target_mismatch) ++g_nav_diag.px4_compat_accepted;
      }
    }
  } else if (m.msgid == 230 && m.len >= 42 &&
             m.sysid == a->target_sysid && m.compid == a->target_compid) {
    a->estimator_flags = mav_get_u16(m.payload + 40);
    a->estimator_ms = now;
    ++a->rx_estimators;
  } else if (m.msgid == 132 && m.len >= 14 &&
             m.sysid == a->target_sysid && m.compid == a->target_compid) {
    /* Only a fresh, downward-facing range sensor can confirm clearance. */
    uint16_t minimum = mav_get_u16(m.payload + 4);
    uint16_t maximum = mav_get_u16(m.payload + 6);
    uint16_t current = mav_get_u16(m.payload + 8);
    if (m.payload[12] != 25u ||
        (a->range_sensor_locked && m.payload[11] != a->range_sensor_id)) return;
    if (minimum < maximum && current != 0u &&
        current >= minimum && current <= maximum) {
      a->range_m = (float)current * 0.01f;
      a->range_ms = now;
      a->range_valid = 1u;
      a->range_sensor_id = m.payload[11];
    } else {
      a->range_valid = 0u;
    }
  } else if (m.msgid == 245 && m.len >= 2 &&
             m.sysid == a->target_sysid && m.compid == a->target_compid) {
    a->landed_state = m.payload[1];
    a->landed_state_ms = now;
    if (a->landed_state == 1u) {
      if (a->landed_since_ms == 0u) a->landed_since_ms = now;
      if ((uint32_t)(now - a->landed_since_ms) >= 1000u)
        a->ground_confirmed = 1u;
    } else {
      a->landed_since_ms = 0u;
      a->ground_confirmed = 0u;
    }
  } else if (m.msgid == 253 && m.len >= 2 && m.sysid == a->target_sysid) {
    ++a->rx_statuses;
    uint8_t text_len = (uint8_t)(m.len - 1u);
    if (text_len > 50u) text_len = 50u;
    memcpy(a->last_status, m.payload + 1, text_len);
    a->last_status[text_len] = '\0';
    a->last_status_ms = now;
  }
}

static void send_msg(FlightApp *a, FlightSend send, uint8_t id,
                     uint8_t *payload, uint8_t len)
{
  uint8_t frame[80];
  uint16_t size = mav_pack_v1(frame, a->tx_seq++, 245, 190, id,
                              payload, len, (uint8_t)mav_crc_extra(id));
  send(frame, size);
}

static void command(FlightApp *a, FlightSend send, uint16_t cmd, float p1, float p2)
{
  uint8_t p[33] = {0};
  mav_put_float(p, p1); mav_put_float(p + 4, p2);
  if (cmd == 21u) {
    /* Land here: unspecified yaw/latitude/longitude/altitude, not zero. */
    for (unsigned offset = 12; offset <= 24; offset += 4)
      mav_put_float(p + offset, NAN);
  }
  mav_put_u16(p + 28, cmd);
  p[30] = a->target_sysid; p[31] = a->target_compid;
  send_msg(a, send, 76, p, sizeof(p));
}

static void navigation_service(FlightApp *a,uint32_t now,FlightSend send)
{
  int64_t clock=nav_now_ns(now);
  if(!a->target_sysid || !fresh(now,a->heartbeat_ms,1500u)) return;
  if(!a->nav_request_ms || (uint32_t)(now-a->nav_request_ms)>=200u) {
    uint8_t p[18]={0}, frame[30];
    nav_sync_begin(&g_nav_fusion.px4_clock,clock);
    mav_put_u64(p+8,(uint64_t)clock);
    p[16]=a->target_sysid;p[17]=a->target_compid;
    uint16_t n=mav_pack_v2(frame,a->tx_seq++,245,190,111,p,sizeof(p),34);
    send(frame,n);a->nav_request_ms=now;
    ++g_nav_diag.px4_requests;
  }
  /* Stagger subscriptions to leave room in UART8's bounded command queue. */
  if(!a->nav_stream_request_ms) a->nav_stream_request_ms=now;
  if((uint32_t)(now-a->nav_stream_request_ms)>=1000u) {
    if(a->nav_stream_kind==0u) command(a,send,511u,32.0f,33333.0f);
    else { command(a,send,511u,105.0f,20000.0f);a->imu_request_ms=now; }
    a->nav_stream_kind^=1u;a->nav_stream_request_ms=now;
  }
}


static void setpoint(FlightApp *a, uint32_t now, FlightSend send,
                     float relative_x, float relative_y, float relative_up)
{
  uint8_t p[53] = {0};
  int64_t clock=nav_now_ns(now);
  uint32_t px4_ms=nav_clock_valid(&g_nav_fusion.px4_clock,clock)?
    (uint32_t)((clock+g_nav_fusion.px4_clock.offset_ns)/1000000LL):now;
  mav_put_u32(p, px4_ms);
  /* PX4's local NED origin is unchanged; convert from the takeoff frame. */
  mav_put_float(p + 4, a->home_x + relative_x);
  mav_put_float(p + 8, a->home_y + relative_y);
  mav_put_float(p + 12, a->home_z - relative_up);
  /* Position plus trajectory velocity/acceleration feedforward in local NED.
     Holding states must not replay derivatives from the preceding motion. */
  if (a->armed && a->offboard && a->mission_phase == PHASE_FLYING &&
      !a->landing && !a->terminal && !a->safety_estimate_bad_since_ms) {
    mav_put_float(p + 16, a->setpoint_vx);
    mav_put_float(p + 20, a->setpoint_vy);
    mav_put_float(p + 24, -a->setpoint_vup);
    mav_put_float(p + 28, a->setpoint_ax);
    mav_put_float(p + 32, a->setpoint_ay);
    mav_put_float(p + 36, -a->setpoint_aup);
  }
  a->vision_velocity_mode=0u;a->yaw_active=0u;a->yaw_setpoint=0.0f;
  if(a->vision_control_active) {
    if(a->vision_track_valid && a->approach.phase!=APPROACH_DONE &&
       !a->landing && !a->terminal && !a->safety_estimate_bad_since_ms) {
      /* Local NED velocity following a stored world waypoint. Position is
         ignored so PX4 cannot add a second position error term to the speed. */
      memset(p+4,0,44);
      for(unsigned k=0;k<3;++k) mav_put_float(p+16+4*k,a->approach.velocity[k]);
      mav_put_u16(p+48,0x05C7u); /* velocity + explicitly zero yaw rate */
      a->vision_velocity_mode=1u;
    } else {
      memset(p+16,0,32);
      mav_put_u16(p+48,0x0DF8u);
    }
  } else {
    mav_put_u16(p+48,0x0C00u);
  }
  p[50] = a->target_sysid; p[51] = a->target_compid;
  p[52] = 1; /* MAV_FRAME_LOCAL_NED */
  if(a->safety_height_wait && !a->terminal && !a->landing) {
    /* Stop advancing while the independent height observations disagree.
       A position hold here would retain a stale local-Z target. */
    memset(p+4,0,44);
    mav_put_u16(p+48,0x05C7u); /* zero NED velocity and zero yaw rate */
    a->vision_velocity_mode=0u;
  }
  send_msg(a, send, 84, p, sizeof(p));
}

static void begin_takeoff(FlightApp *a, uint32_t now, float target_up)
{
  a->takeoff_pending = a->config.takeoff_confirmation_enabled &&
                       target_up - (a->home_z - a->z) >= TAKEOFF_CLEARANCE_M;
  a->takeoff_started_ms = now;
  a->airborne_since_ms = 0u;
  a->airborne_range_ms = 0u;
  a->takeoff_origin_z = a->z;
  /* Keep XY locked until near the takeoff target, capped at 0.8 m for
     higher waypoints. */
  a->takeoff_release_height_m = fminf(TAKEOFF_STABLE_CLEARANCE_M,
      fmaxf(TAKEOFF_CLEARANCE_M,
            target_up - (a->home_z - a->z) - a->config.arrival_z_m));
  a->takeoff_hold_x = a->x - a->home_x;
  a->takeoff_hold_y = a->y - a->home_y;
  a->ground_range_valid = a->range_valid &&
      fresh(now, a->range_ms, TAKEOFF_RANGE_FRESH_MS) &&
      a->range_m <= 0.50f;
  a->ground_range_m = a->range_m;
  a->setpoint_x = a->takeoff_hold_x;
  a->setpoint_y = a->takeoff_hold_y;
  a->setpoint_vx = a->setpoint_vy = 0.0f;
  a->setpoint_ax = a->setpoint_ay = 0.0f;
}

static void update_takeoff(FlightApp *a, uint32_t now)
{
  if (!a->takeoff_pending) return;
  float height = a->takeoff_origin_z - a->z;
  float clearance = a->range_m - a->ground_range_m;
  int confirmed = a->ground_range_valid && a->range_valid &&
      fresh(now, a->range_ms, TAKEOFF_RANGE_FRESH_MS) &&
      fresh(now, a->landed_state_ms, 1500u) &&
      a->landed_state == 2u &&
      clearance >= a->takeoff_release_height_m &&
      height >= a->takeoff_release_height_m &&
      fabsf(clearance - height) <= TAKEOFF_HEIGHT_TOLERANCE_M &&
      hypotf(a->vx, a->vy) <= TAKEOFF_STABLE_VXY_M_S &&
      fabsf(a->vz) <= TAKEOFF_STABLE_VZ_M_S;
  if (!confirmed) {
    a->airborne_since_ms = 0u;
    a->airborne_range_ms = 0u;
    return;
  }
  if (a->airborne_since_ms == 0u) {
    a->airborne_since_ms = now;
    a->airborne_range_ms = a->range_ms;
  }
  if ((uint32_t)(now - a->airborne_since_ms) >= TAKEOFF_CONFIRM_MS &&
      a->range_ms != a->airborne_range_ms) {
    a->takeoff_pending = 0u;
  }
}

static int safety_estimate_ok(const FlightApp *a, uint32_t now)
{
  /* PX4's ESTIMATOR_STATUS does not always set ATTITUDE bit 0. Attitude
     is checked separately, not inferred from that bit. AGL alone does not
     establish the local-Z state used by our absolute NED position target. */
  uint16_t f = a->estimator_flags;
  return fresh(now, a->estimator_ms, SAFETY_ESTIMATOR_MS) &&
      (f & 6u) == 6u && (f & 24u) && (f & 32u) && !(f & (128u | 2048u));
}

static int safety_range_ok(const FlightApp *a, uint32_t now)
{
  return a->range_valid && fresh(now, a->range_ms, SAFETY_RANGE_MS);
}

static int safety_attitude_ok(const FlightApp *a, uint32_t now)
{
  return fresh(now, a->attitude_ms, SAFETY_ATTITUDE_MS) &&
      cosf(a->roll) * cosf(a->pitch) >= SAFETY_TILT_COS;
}

static void safety_ground(FlightApp *a, uint32_t now)
{
  a->safety_wait = 0u;
  a->safety_height_wait=0u;
  a->safety_height_since_ms=a->safety_height_hard_since_ms=0u;
  a->safety_height_recover_since_ms=a->safety_height_samples=0u;
  a->safety_height_wait_since_ms=0u;
  /* Observation collection only: STM32 does not gate normal arm requests
     on estimator, attitude, range, landed-state or stationary checks. */
  if (!a->ready_since_ms) a->ready_since_ms = now;
  if (!safety_attitude_ok(a, now) || !safety_range_ok(a, now)) return;
  /* Capture before arming, never learn a new baseline while airborne. */
  a->safety_ground_range = a->range_m * cosf(a->roll) * cosf(a->pitch);
  a->safety_reference_z = a->z;
  a->safety_reference_valid = 1u;
  a->range_sensor_locked = 1u;
}

static void safety_stop(FlightApp *a, uint32_t reason, uint32_t now)
{
  if (a->safety_fault) return;
  a->safety_fault = reason; a->safety_fault_ms = now;
  a->terminal = a->landing = 1u;
  a->land_request_ms = 0u;
  a->resume_after_land = 0u;
  /* No position stream, rearm, resume or hot-config recovery after this.
     Let main flush the old DMA queue before sending Land on the NEXT tick. */
}

static void safety_monitor(FlightApp *a, uint32_t now)
{
  if (!safety_estimate_ok(a, now)) {
    if (!a->safety_estimate_bad_since_ms) a->safety_estimate_bad_since_ms = now;
    /* Healthy-flight logs also contain short validity-flag interruptions.
       Pause trajectory progression immediately, but do not turn one status
       update into an abrupt mode change. Range checks remain independent. */
    if (!fresh(now, a->estimator_ms, SAFETY_ESTIMATOR_MS) ||
        now - a->safety_estimate_bad_since_ms >= SAFETY_ESTIMATE_BAD_MS) {
      safety_stop(a, FLIGHT_FAULT_ESTIMATOR, now); return;
    }
  } else {
    a->safety_estimate_bad_since_ms = 0u;
  }
  if (!safety_attitude_ok(a, now)) {
    safety_stop(a, FLIGHT_FAULT_ATTITUDE_LOST, now); return;
  }
  if (!a->safety_reference_valid || !safety_range_ok(a, now)) {
    safety_stop(a, FLIGHT_FAULT_RANGE_LOST, now); return;
  }
  if (a->range_ms == a->safety_range_seen_ms) return;
  a->safety_range_seen_ms = a->range_ms;
  float distance = a->range_m * cosf(a->roll) * cosf(a->pitch);
  a->safety_range_up = distance - a->safety_ground_range;
  float local_up = a->safety_reference_z - a->z;
  a->safety_height_error = a->safety_range_up - local_up;
  /* Compare the two independent height measurements without treating the
     configured waypoint altitude as a reason to request Land. */
  float error=fabsf(a->safety_height_error);
  int inconsistent = error > SAFETY_HEIGHT_ERROR_M;
  if (inconsistent) {
    if (!a->safety_height_since_ms) a->safety_height_since_ms = now;
    ++a->safety_height_samples;
    if(!a->safety_height_wait) a->safety_height_wait_since_ms=now;
    a->safety_height_wait=1u;
    a->safety_height_recover_since_ms=0u;
  } else {
    /* The violation timer measures CONTINUOUS error above .35 m, not the
       whole pause. The uploaded flight landed at .256 m because the old
       timer kept running after the measurements were already recovering. */
    a->safety_height_since_ms=a->safety_height_samples=0u;
    if(a->safety_height_wait) {
      /* Hysteresis and distinct fresh range samples prevent a single good
         measurement from restarting climb or repeatedly resetting the timer. */
      if(error<=SAFETY_HEIGHT_RECOVER_M) {
        if(!a->safety_height_recover_since_ms) a->safety_height_recover_since_ms=now;
        if(now-a->safety_height_recover_since_ms>=SAFETY_CONFIRM_MS) {
          a->safety_height_wait=0u;
          a->safety_height_since_ms=a->safety_height_samples=0u;
          a->safety_height_recover_since_ms=0u;
          a->safety_height_wait_since_ms=0u;
        }
      } else a->safety_height_recover_since_ms=0u;
    }
  }
  if(error>SAFETY_HEIGHT_HARD_M) {
    if(!a->safety_height_hard_since_ms) a->safety_height_hard_since_ms=now;
  } else a->safety_height_hard_since_ms=0u;
  if(a->safety_height_wait) {
    a->safety_wait=10u;
    uint32_t timeout=a->takeoff_pending ? TAKEOFF_HEIGHT_SETTLE_MS : SAFETY_CONFIRM_MS;
    if((inconsistent && a->safety_height_samples>=2u &&
        now-a->safety_height_since_ms>=timeout) ||
       (a->safety_height_hard_since_ms &&
        now-a->safety_height_hard_since_ms>=SAFETY_CONFIRM_MS) ||
       (now-a->safety_height_wait_since_ms>=SAFETY_HEIGHT_WAIT_MAX_MS)) {
      safety_stop(a,FLIGHT_FAULT_HEIGHT_DISAGREEMENT,now);return;
    }
  } else if(a->safety_wait==10u) a->safety_wait=0u;
  if (a->safety_previous_range_ms) {
    uint32_t dt = a->range_ms - a->safety_previous_range_ms;
    if (dt >= 150u && dt <= SAFETY_RANGE_MS) {
      float dr = distance - a->safety_previous_range;
      float mean_vz = 0.5f * (a->vz + a->safety_previous_vz);
      int opposite = (dr > 0.10f && mean_vz > 0.30f) ||
                     (dr < -0.10f && mean_vz < -0.30f);
      if (opposite) {
        if (!a->safety_direction_since_ms) a->safety_direction_since_ms = now;
        ++a->safety_direction_samples;
        if (a->safety_direction_samples >= 2u &&
            now - a->safety_direction_since_ms >= SAFETY_CONFIRM_MS)
          safety_stop(a, FLIGHT_FAULT_VERTICAL_DIRECTION, now);
      } else {
        a->safety_direction_since_ms = a->safety_direction_samples = 0u;
      }
    }
  }
  /* Accumulate a trend over >=150 ms even if the sensor runs at 50 Hz. */
  if (!a->safety_previous_range_ms ||
      (uint32_t)(a->range_ms - a->safety_previous_range_ms) >= 150u) {
    a->safety_previous_range_ms = a->range_ms;
    a->safety_previous_range = distance;
    a->safety_previous_vz = a->vz;
  }
}

static void request_attitude(FlightApp *a, uint32_t now, FlightSend send)
{
  if (!a->attitude_request_ms || now - a->attitude_request_ms >= 2000u) {
    command(a, send, 511u, 30.0f, 20000.0f);
    a->attitude_request_ms = now;
  }
}

void flight_tick(FlightApp *a, uint32_t now, FlightSend send)
{
  uint8_t p[9] = {0};
  uint32_t elapsed;
  const FlightConfig *c;
  int link_ok, position_ok;
  load_config(a);
  navigation_service(a,now,send);
  /* The camera frame is recorded only after the whole route has completed.
   * Forget anything captured before that edge instead of replaying it. */
  if (a->vision_route_complete && !a->vision_gate_seen) {
    vision_uart_rx_forget();
    a->vision_gate_ns=nav_now_ns(now);
    a->vision_last_frame_ns=0;
    a->vision_track_valid=0;
    a->vision_gate_seen = 1u;
  } else if (!a->vision_route_complete) {
    a->vision_gate_seen = 0u;
    a->vision_gate_ns=0;
    a->vision_track_valid=0;
    a->yaw_active=0;
    a->vision_velocity_mode=0u;
    memset(&a->approach,0,sizeof(a->approach));
    memset(&a->vision_command,0,sizeof(a->vision_command));
  }
  /* The disarmed bench diagnostic needs attitude, even without local position. */
  if (!a->armed && a->target_sysid &&
      fresh(now, a->heartbeat_ms, 1500u))
    request_attitude(a, now, send);
  /* A rejected boot configuration leaves no runnable task. A later valid
     complete transaction can recover without acknowledging the bad one. */
  if (!a->config_valid) return;
  c = &a->config;
  /* Zero waits indefinitely for subsequent heartbeats. Still require the
     first heartbeat to identify PX4; position freshness is independent. */
  link_ok = a->heartbeat_ms != 0u &&
      (c->heartbeat_timeout_ms == 0u ||
       fresh(now, a->heartbeat_ms, c->heartbeat_timeout_ms));
  position_ok = fresh(now, a->position_ms, c->position_timeout_ms);
  if (!link_ok || !position_ok) {
    if (a->mission_phase == PHASE_WAIT_COMMAND)
      a->resume_seen_seq = g_flight_resume_request;
    if (!a->armed) {
      a->ready_since_ms = 0;
      a->stream_start_ms = 0;
      a->safety_wait = 9u; /* Waiting for heartbeat/local-position streams. */
    }
    if (a->home_valid && a->armed) a->terminal = 1;
    return;
  }
  if (a->terminal) {
    if ((a->reset_abort || a->safety_fault) && a->armed && a->offboard &&
        (!a->safety_fault || a->safety_land_requests < 3u) &&
        (a->land_request_ms == 0u ||
         (uint32_t)(now - a->land_request_ms) >= c->land_retry_ms)) {
      command(a, send, 21, 0, 0); /* Leave Offboard immediately on EKF reset. */
      a->land_request_ms = now;
      if (a->safety_fault) ++a->safety_land_requests;
    }
    return;
  }
  if (!a->ever_disarmed || !a->target_sysid) return;
  /* Request observations for in-flight monitoring; never write PX4 parameters.
     These streams do not gate normal arm requests. */
  if (!a->estimator_request_ms || now - a->estimator_request_ms >= 2000u) {
    command(a, send, 511u, 230.0f, 200000.0f);
    a->estimator_request_ms = now;
  }
  request_attitude(a, now, send);
  if (!a->armed) safety_ground(a, now);
  {
    if ((!a->range_valid || !fresh(now, a->range_ms, TAKEOFF_RANGE_FRESH_MS)) &&
        (a->range_request_ms == 0u ||
         (uint32_t)(now - a->range_request_ms) >= 2000u)) {
      command(a, send, 511u, 132.0f, 100000.0f);
      a->range_request_ms = now;
    }
    if (!fresh(now, a->landed_state_ms, 1500u) &&
        (a->landed_request_ms == 0u ||
         (uint32_t)(now - a->landed_request_ms) >= 2000u)) {
      command(a, send, 511u, 245.0f, 500000.0f);
      a->landed_request_ms = now;
    }
  }
  if (!a->home_valid) {
    if (a->armed) return; /* Never start from a boot into an armed flight. */
    a->home_x = a->x; a->home_y = a->y; a->home_z = a->z;
    a->setpoint_x = a->setpoint_y = a->setpoint_up = 0.0f;
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
    a->home_valid = 1;
  }
  if (a->mission_phase == PHASE_LANDING_TO_LOCK && !a->armed) {
    if (a->waypoint_index == c->extra_count && a->ground_confirmed &&
        fresh(now, a->landed_state_ms, 1500u) && a->landed_state == 1u &&
        a->disarm_request_ms != 0u)
      a->bench_route_complete_ms = now;
    /* A disarm without a confirmed touchdown may be a kill or a failsafe. */
    if (!a->ground_confirmed ||
        !fresh(now, a->landed_state_ms, 1500u) ||
        a->landed_state != 1u || !a->resume_after_land ||
        a->waypoint_index >= c->extra_count ||
        a->disarm_request_ms == 0u) {
      a->terminal = 1;
      return;
    }
    if (a->resume_after_land == 2u) {
      a->mission_phase = PHASE_WAIT_COMMAND;
      a->resume_seen_seq = g_flight_resume_request;
      a->landing = 0;
      a->state_request_ms = 0u;
      return;
    }
    ++a->waypoint_index;
    a->mission_phase = PHASE_REARM;
    a->landing = 0;
    a->stream_start_ms = now;
    a->ready_since_ms = now;
    a->mode_request_ms = 0u;
    a->arm_request_ms = 0u;
    a->landed_at_ms = 0u;
  }
  if (a->mission_phase == PHASE_WAIT_COMMAND) {
    if (a->armed || a->waypoint_index >= c->extra_count) {
      a->terminal = 1;
      return;
    }
    if (a->state_request_ms == 0u ||
        (!fresh(now, a->landed_state_ms, 1500u) &&
         (uint32_t)(now - a->state_request_ms) >= 2000u)) {
      command(a, send, 511u, 245.0f, 500000.0f);
      a->state_request_ms = now;
    }
    if (g_flight_resume_request == a->resume_seen_seq) return;
    a->resume_seen_seq = g_flight_resume_request;
    if (!a->ground_confirmed || a->landed_state != 1u ||
        !fresh(now, a->landed_state_ms, 1500u)) return;
    ++a->waypoint_index;
    a->mission_phase = PHASE_REARM;
    a->stream_start_ms = now;
    a->ready_since_ms = now;
    a->mode_request_ms = 0u;
    a->arm_request_ms = 0u;
    a->landed_at_ms = 0u;
  }
  if (a->mission_phase == PHASE_REARM && a->armed) {
    if (!a->offboard) { a->terminal = 1; return; }
    a->mission_phase = PHASE_FLYING;
    /* A restarted task must complete every waypoint again. */
    a->vision_route_complete = 0u;
    a->vision_control_active = 0u;
    a->origin_frozen_ms = now;
    float target_x, target_y, target_up;
    waypoint_xy_up(c, a->waypoint_index, &target_x, &target_y, &target_up);
    begin_takeoff(a, now, target_up);
  }
  if (a->mission_phase == PHASE_FLYING && !a->armed) {
    a->home_x = a->x; a->home_y = a->y; a->home_z = a->z;
    a->setpoint_x = a->setpoint_y = a->setpoint_up = 0.0f;
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
  } else if (a->mission_phase == PHASE_FLYING && !a->origin_frozen) {
    /* Capture the takeoff origin on the first valid armed position. */
    a->home_x = a->x; a->home_y = a->y; a->home_z = a->z;
    a->setpoint_x = a->setpoint_y = a->setpoint_up = 0.0f;
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
    a->origin_frozen = 1;
    a->origin_frozen_ms = now;
    begin_takeoff(a, now, c->target_up_m);
  } else if (a->mission_phase == PHASE_REARM && !a->armed) {
    /* Keep the original mission origin; prestream a hold at this landing site. */
    if (a->stream_start_ms == 0u) a->stream_start_ms = now;
    a->setpoint_x = a->x - a->home_x;
    a->setpoint_y = a->y - a->home_y;
    a->setpoint_up = a->home_z - a->z;
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
  }
  a->relative_x = a->x - a->home_x;
  a->relative_y = a->y - a->home_y;
  a->relative_up = a->home_z - a->z;
  if (a->armed && a->offboard && a->origin_frozen && !a->landing) {
    safety_monitor(a, now);
    if (a->terminal) return;
  }
  if (a->armed && a->offboard && a->mission_phase == PHASE_FLYING &&
      !a->landing) {
    update_takeoff(a, now);
    if (a->takeoff_pending &&
        (uint32_t)(now - a->takeoff_started_ms) >= TAKEOFF_TIMEOUT_MS) {
      safety_stop(a, FLIGHT_FAULT_TAKEOFF_TIMEOUT, now);
      return;
    }
  }
  elapsed = (uint32_t)(now - a->last_tx_ms);
  if (elapsed == 0u || elapsed < c->setpoint_period_ms) return;
  if (elapsed > 200u) elapsed = 200u;
  a->last_tx_ms = now;
  /* Companion heartbeat helps PX4 identify the active link. */
  if ((now / 1000u) != ((now - elapsed) / 1000u)) {
    p[4] = 18; /* MAV_TYPE_ONBOARD_CONTROLLER */
    p[5] = 8;  /* MAV_AUTOPILOT_INVALID */
    p[8] = 3;  /* MAVLink protocol version */
    send_msg(a, send, 0, p, sizeof(p));
  }
  if (a->mission_phase == PHASE_LANDING_TO_LOCK) {
    if (a->state_request_ms == 0u ||
        (!fresh(now, a->landed_state_ms, 1500u) &&
         (uint32_t)(now - a->state_request_ms) >= 2000u)) {
      command(a, send, 511u, 245.0f, 500000.0f);
      a->state_request_ms = now;
    }
    if (a->armed && a->offboard &&
        (a->land_request_ms == 0u ||
         (uint32_t)(now - a->land_request_ms) >= c->land_retry_ms)) {
      command(a, send, 21u, 0.0f, 0.0f);
      a->land_request_ms = now;
    }
    if (a->armed && a->ground_confirmed && a->landed_state == 1u &&
        fresh(now, a->landed_state_ms, 1500u) &&
        (a->disarm_request_ms == 0u ||
         (uint32_t)(now - a->disarm_request_ms) >= c->arm_retry_ms)) {
      command(a, send, 400u, 0.0f, 0.0f); /* Normal disarm, never force. */
      a->disarm_request_ms = now;
    }
    if (a->armed && a->offboard)
      setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    return;
  }
  if (a->mission_phase == PHASE_REARM && !a->armed) {
    setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    if (!a->offboard) {
      if ((uint32_t)(now - a->stream_start_ms) >= c->offboard_prestream_ms &&
          (a->mode_request_ms == 0u ||
           (uint32_t)(now - a->mode_request_ms) >= c->mode_retry_ms)) {
        command(a, send, 176u, 1.0f, 6.0f);
        a->mode_request_ms = now;
        ++a->mode_request_count;
      }
    } else if ((uint32_t)(now - a->stream_start_ms) >= c->offboard_prestream_ms &&
               (uint32_t)(now - a->ready_since_ms) >= c->arm_wait_ms &&
               (a->arm_request_ms == 0u ||
                (uint32_t)(now - a->arm_request_ms) >= c->arm_retry_ms)) {
      command(a, send, 400u, 1.0f, 0.0f);
      a->arm_request_ms = now;
      ++a->arm_request_count;
    }
    return;
  }
  if (!a->armed) {
    if (a->stream_start_ms == 0) a->stream_start_ms = now;
    setpoint(a, now, send, 0.0f, 0.0f, 0.0f);
    if (!a->offboard) {
      if ((uint32_t)(now - a->stream_start_ms) >= c->offboard_prestream_ms &&
          (a->mode_request_ms == 0 ||
           (uint32_t)(now - a->mode_request_ms) >= c->mode_retry_ms)) {
        command(a, send, 176, 1.0f, 6.0f); /* PX4 Offboard */
        a->mode_request_ms = now;
        ++a->mode_request_count;
      }
      return;
    }
    if (c->auto_arm &&
        (uint32_t)(now - a->stream_start_ms) >= c->offboard_prestream_ms &&
        (uint32_t)(now - a->ready_since_ms) >= c->arm_wait_ms &&
        (a->arm_request_ms == 0 ||
         (uint32_t)(now - a->arm_request_ms) >= c->arm_retry_ms)) {
      /* PX4 performs its normal preflight checks; param2=0 never forces arming. */
      command(a, send, 400, 1.0f, 0.0f);
      a->arm_request_ms = now;
      ++a->arm_request_count;
    }
    return;
  }
  if (!a->offboard) {
    a->terminal = 1;
    return;
  }
  if (a->landing) {
    if (a->land_request_ms == 0u ||
        (uint32_t)(now - a->land_request_ms) >= c->land_retry_ms) {
      command(a, send, 21, 0, 0); /* MAV_CMD_NAV_LAND */
      a->land_request_ms = now;
    }
    setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    return;
  }
  if (a->safety_estimate_bad_since_ms || a->safety_height_wait) {
    if(a->vision_control_active) vision_hold(a);
    if(a->safety_height_wait) {
      a->setpoint_vx=a->setpoint_vy=a->setpoint_vup=0.0f;
      a->setpoint_ax=a->setpoint_ay=a->setpoint_aup=0.0f;
    }
    setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    return; /* No new trajectory, waypoint transitions or resume on bad state. */
  }
  if (!a->takeoff_pending && (a->vision_control_active || a->vision_route_complete)) {
    if(!a->vision_control_active && vision_raw_ready(a,now)) {
      a->vision_control_active=1u;vision_accept_raw(a);
    }
    if(a->vision_control_active) {
      const VisionPose *v=vision_uart_rx_pose();
      /* Camera loss affects only acceptance of a replacement observation.
         The last computed world target has no camera-loss expiry. */
      if(a->approach.phase!=APPROACH_BRAKING &&
         v->updates!=a->vision_updates && vision_raw_ready(a,now)) vision_accept_raw(a);
      if(!v->valid) g_nav_fusion.status=NAV_TARGET_LOST;
      else if(nav_now_ns(now)-a->vision_image_local_ns>NAV_IMAGE_MAX_AGE_NS)
        g_nav_fusion.status=NAV_IMAGE_TIME;
      if(!a->vision_track_valid && a->approach.phase!=APPROACH_IDLE) {
        a->approach.velocity[0]=a->vx;a->approach.velocity[1]=a->vy;
        a->approach.velocity[2]=a->vz;a->vision_track_valid=1u;
      }
      float position[3]={a->x,a->y,a->z};
      uint32_t previous_phase=a->approach.phase;
      vision_approach_step(&a->approach,position,c->horizontal_speed_m_s,
          c->vision_pursuit_speed_m_s,
          fminf(c->horizontal_accel_m_s2,c->horizontal_tracking_accel_m_s2),
          c->climb_rate_m_s,fminf(c->climb_accel_m_s2,1.5f),(float)elapsed*.001f);
      /* Flying, braking and completed position hold share the last accepted
         world target. Completion must not substitute the stopping position. */
      a->setpoint_x=a->approach.target[0]-a->home_x;
      a->setpoint_y=a->approach.target[1]-a->home_y;
      a->setpoint_up=a->home_z-a->approach.target[2];
      a->setpoint_vx=a->approach.velocity[0];a->setpoint_vy=a->approach.velocity[1];
      a->setpoint_vup=-a->approach.velocity[2];
      a->vision_command.forward=hypotf(a->setpoint_vx,a->setpoint_vy);
      a->vision_command.down=a->approach.velocity[2];
      if(a->approach.phase==APPROACH_DONE && previous_phase!=APPROACH_DONE) {
        /* Do not replay a target captured during the previous braking phase.
           Hold the last calculated goal until a genuinely new image arrives. */
        a->vision_gate_ns=nav_now_ns(now);
      }
      setpoint(a,now,send,a->setpoint_x,a->setpoint_y,a->setpoint_up);
      return;
    }
  }
  {
    float target_x, target_y, target_up;
    float speed_limit = c->horizontal_speed_m_s;
    float horizontal_accel = fminf(c->horizontal_accel_m_s2,
                                  c->horizontal_tracking_accel_m_s2);
    if (!a->takeoff_pending && !a->vision_control_active)
      advance_flythrough(a, c, horizontal_accel, speed_limit);
    waypoint_xy_up(c,a->waypoint_index,&target_x,&target_y,&target_up);
    float dx = target_x - a->relative_x;
    float dy = target_y - a->relative_y;
    float du = target_up - a->setpoint_up;
    float dt = (float)elapsed / 1000.0f;
    float horizontal_distance = hypotf(dx, dy);
    float vertical_accel = (du > 0.0f || a->setpoint_vup > 0.0f) ?
                           c->climb_accel_m_s2 : 1.5f;
    float desired_vx = 0.0f, desired_vy = 0.0f, desired_vup = 0.0f;
    float dvx, dvy, horizontal_dv, max_horizontal_dv, vertical_dv;
    float direction_x = 0.0f, direction_y = 0.0f;
    float along_speed = 0.0f, braking_speed = 0.0f;
    float old_vx = a->setpoint_vx, old_vy = a->setpoint_vy;
    float old_vup = a->setpoint_vup;
    if (a->takeoff_pending) {
      a->setpoint_x = a->takeoff_hold_x;
      a->setpoint_y = a->takeoff_hold_y;
      a->setpoint_vx = a->setpoint_vy = 0.0f;
      a->setpoint_ax = a->setpoint_ay = 0.0f;
    } else if (horizontal_distance > 0.001f) {
      direction_x = dx / horizontal_distance;
      direction_y = dy / horizontal_distance;
      along_speed = fmaxf(0.0f,
          a->vx * direction_x + a->vy * direction_y);
      /* Brake against the aircraft's remaining distance, with a small stop
         margin. The envelope is conservative when measured speed is already
         above it and no longer advances when the aircraft lags behind. */
      float stop_margin = fminf(0.05f, 0.5f * c->arrival_xy_m);
      float braking_distance = fmaxf(0.0f,
          horizontal_distance - stop_margin);
      float pass_speed = 0.0f;
      if (is_flythrough(c->waypoint_actions[a->waypoint_index]))
        pass_speed = flythrough_speed(c, a->waypoint_index, horizontal_accel,
                                      speed_limit);
      braking_speed = sqrtf(pass_speed * pass_speed +
                            2.0f * horizontal_accel * braking_distance);
      float horizontal_speed = fminf(speed_limit,
                                    braking_speed);
      horizontal_speed = fminf(horizontal_speed,
          along_speed + HORIZONTAL_SPEED_HEADROOM_M_S);
      desired_vx = horizontal_speed * direction_x;
      desired_vy = horizontal_speed * direction_y;
      /* A position target no farther than this lead from the measured
         aircraft cannot finish a 5 m leg while the aircraft is 3 m away. */
      float lead = fminf(horizontal_distance,
                          c->horizontal_lead_m);
      a->setpoint_x = a->relative_x + lead * direction_x;
      a->setpoint_y = a->relative_y + lead * direction_y;
    } else {
      a->setpoint_x = target_x;
      a->setpoint_y = target_y;
    }
    if (fabsf(du) > 0.001f) {
      /* Reserve this discrete position step before the remaining braking
         distance: v*dt + v*v/(2*a) <= |du|. The continuous sqrt(2*a*d)
         envelope alone brakes too late for this semi-implicit integrator. */
      float step = vertical_accel * dt;
      float twice_ad = 2.0f * vertical_accel * fabsf(du);
      float stopping_speed = twice_ad / (sqrtf(step * step + twice_ad) + step);
      desired_vup = copysignf(fminf(c->climb_rate_m_s, stopping_speed), du);
    }
    if (horizontal_distance < c->arrival_xy_m &&
        hypotf(a->vx, a->vy) < 0.3f) {
      /* Settling is a desired stop, not a write around the slew limiter.
         An impact pass must keep its terminal velocity at the target. */
      desired_vx = desired_vy = 0.0f;
    }
    dvx = desired_vx - old_vx;
    dvy = desired_vy - old_vy;
    horizontal_dv = hypotf(dvx, dvy);
    max_horizontal_dv = horizontal_accel * dt;
    if (horizontal_dv > max_horizontal_dv && horizontal_dv > 0.0f) {
      a->setpoint_vx = old_vx + dvx * max_horizontal_dv / horizontal_dv;
      a->setpoint_vy = old_vy + dvy * max_horizontal_dv / horizontal_dv;
    } else {
      a->setpoint_vx = desired_vx;
      a->setpoint_vy = desired_vy;
    }
    /* No later velocity correction may bypass this limiter. Both endpoints
       are inside the speed disk when the previous output meets the cap,
       so their bounded interpolation also meets it. A lowered hot speed
       cap is approached with bounded braking rather than an instant jump. */
    vertical_dv = fminf(vertical_accel * dt,
                         fabsf(desired_vup - old_vup));
    a->setpoint_vup = old_vup + copysignf(vertical_dv,
                                           desired_vup - old_vup);
    a->setpoint_ax = (a->setpoint_vx - old_vx) / dt;
    a->setpoint_ay = (a->setpoint_vy - old_vy) / dt;
    if (fabsf(du) <= 0.001f && fabsf(old_vup) <= vertical_accel * dt) {
      /* Snap only after a bounded one-step stop is possible. Never discard
         a residual velocity greater than a*dt at the target. */
      a->setpoint_up = target_up;
      a->setpoint_vup = 0.0f;
    } else {
      a->setpoint_up += a->setpoint_vup * dt;
    }
    a->setpoint_aup = (a->setpoint_vup - old_vup) / dt;
    /* Let PX4 hold the first hover with a fixed horizontal position target;
       do not add companion-side horizontal correction feedforward. */
    if (!a->vision_control_active && a->waypoint_index == 0u &&
        !is_flythrough(c->waypoint_actions[0]) &&
        hypotf(target_x - a->takeoff_hold_x,
               target_y - a->takeoff_hold_y) < 0.001f) {
      a->setpoint_x = target_x;
      a->setpoint_y = target_y;
      a->setpoint_vx = a->setpoint_vy = 0.0f;
      a->setpoint_ax = a->setpoint_ay = 0.0f;
    }
    setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    if (!a->vision_control_active && !a->takeoff_pending &&
        fabsf(a->setpoint_up - target_up) < 0.001f &&
        hypotf(a->setpoint_x - target_x,
               a->setpoint_y - target_y) < 0.001f &&
        fabsf(a->relative_up - target_up) < c->arrival_z_m &&
        hypotf(a->relative_x - target_x,
               a->relative_y - target_y) < c->arrival_xy_m &&
        hypotf(a->vx, a->vy) < 0.3f) {
      if (a->landed_at_ms == 0) a->landed_at_ms = now;
      if ((uint32_t)(now - a->landed_at_ms) >= c->hover_ms) {
        a->landed_at_ms = 0;
        uint32_t action = c->waypoint_actions[a->waypoint_index];
        /* Reaching the last waypoint completes the route for the camera
         * record, whatever arrival action that waypoint configures. */
        if (a->waypoint_index == c->extra_count) {
          a->vision_route_complete = 1u;
          /* With a fresh relative frame the camera takes over the target
           * and the configured arrival action is not executed. */
          if (vision_raw_ready(a, now)) {
            a->vision_control_active = 1u;
            vision_accept_raw(a);
            /* The fixed-vector bench record also starts once the last
             * waypoint is reached, even though vision replaced its action. */
            if (!a->bench_route_complete_ms) a->bench_route_complete_ms = now;
          }
        }
        /* Camera control owns the target and leaves the configured action
         * untouched; otherwise the last waypoint's mode runs as before. */
        if (!a->vision_control_active) {
          if ((action == FLIGHT_ACTION_NEXT || is_flythrough(action)) &&
              a->waypoint_index < c->extra_count) {
            ++a->waypoint_index;
          } else if (action == FLIGHT_ACTION_HOLD) {
            if (a->waypoint_index == c->extra_count && !a->bench_route_complete_ms)
              a->bench_route_complete_ms = now;
          } else {
            command(a, send, 21, 0, 0);
            a->landing = 1; a->land_request_ms = now;
            a->mission_phase = PHASE_LANDING_TO_LOCK;
            a->resume_after_land = action == FLIGHT_ACTION_LAND_REARM ? 1u :
                                   action == FLIGHT_ACTION_LAND_WAIT ? 2u : 0u;
            a->ground_confirmed = 0u;
            a->landed_since_ms = 0u;
            a->disarm_request_ms = 0u;
            a->state_request_ms = 0u;
          }
        }
      }
    } else a->landed_at_ms = 0;
  }
}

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
  t.relative_up = a->home_valid ? a->home_z - a->z : 0.0f;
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
    .version = 1u, .fault = a->safety_fault, .fault_ms = a->safety_fault_ms,
    .waiting = a->safety_wait,
    .range_age_ms = a->range_ms ? now - a->range_ms : UINT32_MAX,
    .attitude_age_ms = a->attitude_ms ? now - a->attitude_ms : UINT32_MAX,
    .land_requests = a->safety_land_requests,
    .measured_up = a->safety_range_up, .height_error = a->safety_height_error,
    .roll = a->roll, .pitch = a->pitch,
    .vision_route_complete = a->vision_route_complete ? 1u : 0u,
    .vision_control = a->vision_control_active ? 1u : 0u,
    .vision_age_ms = UINT32_MAX
  };
  if (a->bench_route_complete_ms && !a->bench_route_changed &&
      a->bench_yaw_valid &&
      fresh(now, a->attitude_ms, SAFETY_ATTITUDE_MS) &&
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
   * arrival action has finished. Without fresh data the last waypoint's
   * configured mode keeps running unchanged. */
  const VisionPose *vision = vision_uart_rx_pose();
  if (a->vision_route_complete && vision->valid && vision->rx_ms != 0u) {
    uint32_t age = (uint32_t)(now - vision->rx_ms);
    safety.vision_age_ms = age;
    safety.vision_frd_x = vision->x;
    safety.vision_frd_y = vision->y;
    safety.vision_frd_z = vision->z;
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
      safety.vision_ned_d=a->approach.target[2]-a->z;
    }
  }
  int64_t clock=nav_now_ns(now);
  safety.nav_status=g_nav_fusion.status;
  safety.nav_px4_sync=nav_clock_valid(&g_nav_fusion.px4_clock,clock);
  safety.nav_camera_sync=nav_clock_valid(&g_nav_fusion.camera_clock,clock);
  safety.nav_px4_offset_ns=g_nav_fusion.px4_clock.offset_ns;
  safety.nav_camera_offset_ns=g_nav_fusion.camera_clock.offset_ns;
  safety.nav_image_px4_ns=0; /* No inertial/world reconstruction in image servo. */
  safety.nav_image_age_ms=a->vision_image_local_ns>0 ?
    (uint32_t)((clock-a->vision_image_local_ns)/1000000LL):UINT32_MAX;
  safety.nav_attitude_ms=g_nav_fusion.attitude_boot_ms;
  safety.nav_position_ms=g_nav_fusion.position_boot_ms;
  safety.nav_imu_time_usec=g_nav_fusion.imu_time_usec;
  memcpy(safety.nav_gyro,g_nav_fusion.gyro_rad_s,sizeof(safety.nav_gyro));
  safety.nav_yaw_target=a->yaw_setpoint;safety.nav_yaw_active=a->yaw_active;
  NavLogSnapshot *log=&safety.nav_log;
  log->version=5;log->snapshot_ms=now;log->local_now_ns=clock;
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
  ++g_flight_safety_seq;
  __asm__ volatile ("" ::: "memory");
  g_flight_safety = safety;
  __asm__ volatile ("" ::: "memory");
  ++g_flight_safety_seq;
}
