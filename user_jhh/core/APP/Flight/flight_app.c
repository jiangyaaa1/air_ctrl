/* 飞行应用入口：初始化与周期状态机，按原有顺序调用各模块。 */
#include "flight_internal.h"

void flight_init(FlightApp *a)
{
  memset(a, 0, sizeof(*a));
  nav_init();
  mavlog_init(FLIGHT_BUILD_ID);
  a->resume_seen_seq = g_flight_resume_request;
  mav_parser_init(&a->parser);
  flight_config_load(a);
}

void flight_tick(FlightApp *a, uint32_t now, FlightSend send)
{
  uint8_t p[9] = {0};
  uint32_t elapsed;
  const FlightConfig *c;
  int link_ok, position_ok;
  flight_config_load(a);
  flight_navigation_service(a,now,send);
  flight_height_update(a,now);
  /* The camera frame is recorded only after the whole route has completed.
   * Forget anything captured before that edge instead of replaying it. */
  if (a->vision_route_complete && !a->vision_gate_seen) {
    vision_uart_rx_forget();
    a->vision_gate_ns=nav_now_ns(now);
    a->vision_last_frame_ns=0;
    a->vision_seen_frame_ns=0;
    a->vision_track_valid=0;
    a->vision_gate_seen = 1u;
    if(a->height_ready && !a->landing) flight_height_align_begin(a);
  } else if (!a->vision_route_complete) {
    a->vision_gate_seen = 0u;
    a->vision_gate_ns=0;
    a->height_align_phase=0;
    a->height_align_stability=(VisionHeightStability){0};
    a->vision_track_valid=0;
    a->yaw_active=0;
    a->vision_velocity_mode=0u;
    memset(&a->approach,0,sizeof(a->approach));
    memset(&a->vision_command,0,sizeof(a->vision_command));
  }
  /* The disarmed bench diagnostic needs attitude, even without local position. */
  if (!a->armed && a->target_sysid &&
      flight_data_fresh(now, a->heartbeat_ms, 1500u))
    flight_request_attitude(a, now, send);
  /* A rejected boot configuration leaves no runnable task. A later valid
     complete transaction can recover without acknowledging the bad one. */
  if (!a->config_valid) return;
  c = &a->config;
  /* Zero waits indefinitely for subsequent heartbeats. Still require the
     first heartbeat to identify PX4; position freshness is independent. */
  link_ok = a->heartbeat_ms != 0u &&
      (c->heartbeat_timeout_ms == 0u ||
       flight_data_fresh(now, a->heartbeat_ms, c->heartbeat_timeout_ms));
  position_ok = flight_data_fresh(now, a->position_ms, c->position_timeout_ms);
  if (!link_ok || !position_ok) {
    a->height_align_stability=(VisionHeightStability){0};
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
      flight_send_command(a, send, 21, 0, 0); /* Leave Offboard immediately on EKF reset. */
      a->land_request_ms = now;
      if (a->safety_fault) ++a->safety_land_requests;
    }
    return;
  }
  if (!a->ever_disarmed || !a->target_sysid) return;
  /* Request observations for in-flight monitoring; never write PX4 parameters.
     These streams do not gate normal arm requests. */
  if (!a->estimator_request_ms || now - a->estimator_request_ms >= 2000u) {
    flight_send_command(a, send, 511u, 230.0f, 200000.0f);
    a->estimator_request_ms = now;
  }
  flight_request_attitude(a, now, send);
  if (!a->armed) flight_safety_ground(a, now);
  {
    if ((!a->range_valid || !flight_data_fresh(now, a->range_ms, TAKEOFF_RANGE_FRESH_MS)) &&
        (a->range_request_ms == 0u ||
         (uint32_t)(now - a->range_request_ms) >= 2000u)) {
      flight_send_command(a, send, 511u, 132.0f, 100000.0f);
      a->range_request_ms = now;
    }
    if (!flight_data_fresh(now, a->landed_state_ms, 1500u) &&
        (a->landed_request_ms == 0u ||
         (uint32_t)(now - a->landed_request_ms) >= 2000u)) {
      flight_send_command(a, send, 511u, 245.0f, 500000.0f);
      a->landed_request_ms = now;
    }
  }
  /* Qualified ground height is required before motion; stream requests above
     remain active. Never substitute raw local Z for missing ground AGL. */
  if((!a->height_ready || !a->safety_reference_valid) && !a->armed) { a->safety_wait=11u;return; }
  if(a->height_ready && a->safety_wait==11u) a->safety_wait=0u;
  if (!a->home_valid) {
    if (a->armed) return; /* Never start from a boot into an armed flight. */
    a->home_x = a->x; a->home_y = a->y; a->home_z = a->z;
    a->setpoint_x = a->setpoint_y = 0.0f;
    a->setpoint_up=flight_height_hold_up(a);
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
    a->home_valid = 1;
  }
  if (a->mission_phase == PHASE_LANDING_TO_LOCK && !a->armed) {
    if (a->waypoint_index == c->extra_count && a->ground_confirmed &&
        flight_data_fresh(now, a->landed_state_ms, 1500u) && a->landed_state == 1u &&
        a->disarm_request_ms != 0u)
      a->bench_route_complete_ms = now;
    /* A disarm without a confirmed touchdown may be a kill or a failsafe. */
    if (!a->ground_confirmed ||
        !flight_data_fresh(now, a->landed_state_ms, 1500u) ||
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
        (!flight_data_fresh(now, a->landed_state_ms, 1500u) &&
         (uint32_t)(now - a->state_request_ms) >= 2000u)) {
      flight_send_command(a, send, 511u, 245.0f, 500000.0f);
      a->state_request_ms = now;
    }
    if (g_flight_resume_request == a->resume_seen_seq) return;
    a->resume_seen_seq = g_flight_resume_request;
    if (!a->ground_confirmed || a->landed_state != 1u ||
        !flight_data_fresh(now, a->landed_state_ms, 1500u)) return;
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
    flight_route_waypoint(c, a->waypoint_index, &target_x, &target_y, &target_up);
    flight_takeoff_begin(a, now, target_up);
  }
  if (a->mission_phase == PHASE_FLYING && !a->armed) {
    a->home_x = a->x; a->home_y = a->y; a->home_z = a->z;
    a->setpoint_x = a->setpoint_y = 0.0f;
    a->setpoint_up=flight_height_hold_up(a);
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
  } else if (a->mission_phase == PHASE_FLYING && !a->origin_frozen) {
    /* Capture the takeoff origin on the first valid armed position. */
    a->home_x = a->x; a->home_y = a->y; a->home_z = a->z;
    a->setpoint_x = a->setpoint_y = 0.0f;
    a->setpoint_up=flight_height_hold_up(a);
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
    a->origin_frozen = 1;
    a->origin_frozen_ms = now;
    flight_takeoff_begin(a, now, c->target_up_m);
  } else if (a->mission_phase == PHASE_REARM && !a->armed) {
    /* Keep the original mission origin; prestream a hold at this landing site. */
    if (a->stream_start_ms == 0u) a->stream_start_ms = now;
    a->setpoint_x = a->x - a->home_x;
    a->setpoint_y = a->y - a->home_y;
    a->setpoint_up = flight_height_hold_up(a);
    a->setpoint_vx = a->setpoint_vy = a->setpoint_vup = 0.0f;
    a->setpoint_ax = a->setpoint_ay = a->setpoint_aup = 0.0f;
  }
  a->relative_x = a->x - a->home_x;
  a->relative_y = a->y - a->home_y;
  if(a->height_ready) a->relative_up = a->height_agl;
  if (a->armed && a->offboard && a->origin_frozen && !a->landing) {
    flight_safety_monitor(a, now);
    if (a->terminal) return;
  }
  if (a->armed && a->offboard && a->mission_phase == PHASE_FLYING &&
      !a->landing) {
    flight_takeoff_update(a, now);
    if (a->takeoff_pending &&
        (uint32_t)(now - a->takeoff_started_ms) >= TAKEOFF_TIMEOUT_MS) {
      flight_safety_stop(a, FLIGHT_FAULT_TAKEOFF_TIMEOUT, now);
      return;
    }
  }
  elapsed = (uint32_t)(now - a->last_tx_ms);
  a->control_period_ms=c->setpoint_period_ms;
  if(a->vision_control_active && a->armed && a->offboard && !a->landing &&
     !a->takeoff_pending && !a->takeoff_profile.active) {
    float position[3]={a->x,a->y,flight_height_down(a)};
    a->control_period_ms=vision_approach_period_ms(&a->approach,position,c->setpoint_period_ms);
  }
  if (elapsed == 0u || elapsed < a->control_period_ms) return;
  a->control_step_ms=elapsed;
  if (elapsed > 200u) elapsed = 200u;
  a->last_tx_ms = now;
  a->height_last_control_px4_ns=a->height_control_px4_ns;
  /* Companion heartbeat helps PX4 identify the active link. */
  if ((now / 1000u) != ((now - elapsed) / 1000u)) {
    p[4] = 18; /* MAV_TYPE_ONBOARD_CONTROLLER */
    p[5] = 8;  /* MAV_AUTOPILOT_INVALID */
    p[8] = 3;  /* MAVLink protocol version */
    flight_send_message(a, send, 0, p, sizeof(p));
  }
  if (a->mission_phase == PHASE_LANDING_TO_LOCK) {
    if (a->state_request_ms == 0u ||
        (!flight_data_fresh(now, a->landed_state_ms, 1500u) &&
         (uint32_t)(now - a->state_request_ms) >= 2000u)) {
      flight_send_command(a, send, 511u, 245.0f, 500000.0f);
      a->state_request_ms = now;
    }
    if (a->armed && a->offboard &&
        (a->land_request_ms == 0u ||
         (uint32_t)(now - a->land_request_ms) >= c->land_retry_ms)) {
      flight_send_command(a, send, 21u, 0.0f, 0.0f);
      a->land_request_ms = now;
    }
    if (a->armed && a->ground_confirmed && a->landed_state == 1u &&
        flight_data_fresh(now, a->landed_state_ms, 1500u) &&
        (a->disarm_request_ms == 0u ||
         (uint32_t)(now - a->disarm_request_ms) >= c->arm_retry_ms)) {
      flight_send_command(a, send, 400u, 0.0f, 0.0f); /* Normal disarm, never force. */
      a->disarm_request_ms = now;
    }
    if (a->armed && a->offboard)
      flight_send_setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    return;
  }
  if (a->mission_phase == PHASE_REARM && !a->armed) {
    flight_send_setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    if (!a->offboard) {
      if ((uint32_t)(now - a->stream_start_ms) >= c->offboard_prestream_ms &&
          (a->mode_request_ms == 0u ||
           (uint32_t)(now - a->mode_request_ms) >= c->mode_retry_ms)) {
        flight_send_command(a, send, 176u, 1.0f, 6.0f);
        a->mode_request_ms = now;
        ++a->mode_request_count;
      }
    } else if ((uint32_t)(now - a->stream_start_ms) >= c->offboard_prestream_ms &&
               (uint32_t)(now - a->ready_since_ms) >= c->arm_wait_ms &&
               (a->arm_request_ms == 0u ||
                (uint32_t)(now - a->arm_request_ms) >= c->arm_retry_ms)) {
      flight_send_command(a, send, 400u, 1.0f, 0.0f);
      a->arm_request_ms = now;
      ++a->arm_request_count;
    }
    return;
  }
  if (!a->armed) {
    if (a->stream_start_ms == 0) a->stream_start_ms = now;
    flight_send_setpoint(a, now, send, 0.0f, 0.0f, 0.0f);
    if (!a->offboard) {
      if ((uint32_t)(now - a->stream_start_ms) >= c->offboard_prestream_ms &&
          (a->mode_request_ms == 0 ||
           (uint32_t)(now - a->mode_request_ms) >= c->mode_retry_ms)) {
        flight_send_command(a, send, 176, 1.0f, 6.0f); /* PX4 Offboard */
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
      flight_send_command(a, send, 400, 1.0f, 0.0f);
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
      flight_send_command(a, send, 21, 0, 0); /* MAV_CMD_NAV_LAND */
      a->land_request_ms = now;
    }
    flight_send_setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    return;
  }
  if (a->safety_estimate_bad_since_ms || a->safety_height_wait || !a->height_ready) {
    a->height_align_stability=(VisionHeightStability){0};
    if(a->height_align_phase==1 || a->height_align_phase==2)
      a->approach.height_plan.initialized=0;
    if(a->vision_control_active) flight_vision_hold(a);
    if(a->takeoff_profile.active) a->takeoff_profile.flags|=TAKEOFF_PROFILE_PAUSED;
    if(a->safety_height_wait || !a->height_ready) {
      a->setpoint_vx=a->setpoint_vy=a->setpoint_vup=0.0f;
      a->setpoint_ax=a->setpoint_ay=a->setpoint_aup=0.0f;
    }
    flight_send_setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    return; /* No new trajectory, waypoint transitions or resume on bad state. */
  }
  if(a->vision_route_complete && a->vision_gate_seen &&
     !a->height_align_phase && !a->vision_control_active)
    flight_height_align_begin(a);
  if(!a->takeoff_pending && !a->takeoff_profile.active &&
     (a->height_align_phase==1 || a->height_align_phase==2)) {
    if(flight_vision_raw_ready(a,now)) flight_vision_accept_raw(a);
    flight_height_align_step(a,now,(float)elapsed*.001f);
    flight_send_setpoint(a,now,send,a->setpoint_x,a->setpoint_y,a->setpoint_up);
    return;
  }
  if (!a->takeoff_pending && !a->takeoff_profile.active && (a->vision_control_active || a->vision_route_complete)) {
    if(!a->vision_control_active && flight_vision_raw_ready(a,now)) {
      if(flight_vision_accept_raw(a)) a->vision_control_active=1u;
    }
    if(a->vision_control_active) {
      const VisionPose *v=vision_uart_rx_pose();
      flight_vision_height_goal(a,now);
      /* Camera loss affects only acceptance of a replacement observation.
         The last computed world target has no camera-loss expiry. */
      if(a->approach.phase!=APPROACH_BRAKING &&
         v->updates!=a->vision_updates && flight_vision_raw_ready(a,now)) flight_vision_accept_raw(a);
      /* A first post-braking image starts a fresh alignment window. Its
         unconfirmed target must not fall through to approach.target==0. */
      if(a->height_align_phase==1 || a->height_align_phase==2) {
        flight_height_align_step(a,now,(float)elapsed*.001f);
        flight_send_setpoint(a,now,send,a->setpoint_x,a->setpoint_y,a->setpoint_up);
        return;
      }
      if(!v->valid) g_nav_fusion.status=NAV_TARGET_LOST;
      else if(nav_now_ns(now)-a->vision_image_local_ns>NAV_IMAGE_MAX_AGE_NS)
        g_nav_fusion.status=NAV_IMAGE_TIME;
      if(!a->vision_track_valid && a->approach.phase!=APPROACH_IDLE) {
        a->approach.velocity[0]=a->vx;a->approach.velocity[1]=a->vy;
        a->approach.velocity[2]=-a->height_vup;a->vision_track_valid=1u;
      }
      float position[3]={a->x,a->y,flight_height_down(a)};
      float measured_velocity[3]={a->vx,a->vy,-a->height_vup};
      int64_t latest_height=a->ground_height.history[
          (a->ground_height.head+GROUND_HEIGHT_HISTORY-1u)%GROUND_HEIGHT_HISTORY].ns;
      float height_age=(float)(nav_now_ns(now)+g_nav_fusion.px4_clock.offset_ns-latest_height)*1e-9f;
      a->approach.height_plan.measurement_delay_s=fmaxf(0,height_age);
      uint32_t previous_phase=a->approach.phase;
      vision_approach_step(&a->approach,position,measured_velocity,c->horizontal_speed_m_s,
          c->vision_pursuit_speed_m_s,
          fminf(c->horizontal_accel_m_s2,c->horizontal_tracking_accel_m_s2),
          fminf(c->vision_climb_rate_m_s,c->vision_height_approach_speed_m_s),
          fminf(c->climb_accel_m_s2,c->vision_height_approach_accel_m_s2),(float)elapsed*.001f);
      /* Flying, braking and completed position hold share the last accepted
         world target. Completion must not substitute the stopping position. */
      a->setpoint_x=a->approach.target[0]-a->home_x;
      a->setpoint_y=a->approach.target[1]-a->home_y;
      a->setpoint_up=a->approach.phase!=APPROACH_DONE && a->approach.height_plan.initialized ?
          a->home_z-a->approach.height_plan.reference_down:a->home_z-a->approach.target[2];
      a->setpoint_vx=a->approach.velocity[0];a->setpoint_vy=a->approach.velocity[1];
      a->setpoint_vup=-a->approach.velocity[2];
      a->vision_command.forward=hypotf(a->setpoint_vx,a->setpoint_vy);
      a->vision_command.down=a->approach.velocity[2];
      if(a->approach.phase==APPROACH_DONE && previous_phase!=APPROACH_DONE) {
        /* Do not replay a target captured during the previous braking phase.
           Hold the last calculated goal until a genuinely new image arrives. */
        a->vision_gate_ns=nav_now_ns(now);
      }
      flight_send_setpoint(a,now,send,a->setpoint_x,a->setpoint_y,a->setpoint_up);
      return;
    }
  }
  {
    float target_x, target_y, target_up;
    float speed_limit = c->horizontal_speed_m_s;
    float horizontal_accel = fminf(c->horizontal_accel_m_s2,
                                  c->horizontal_tracking_accel_m_s2);
    if (!a->takeoff_pending && !a->takeoff_profile.active && !a->vision_control_active)
      flight_route_advance(a, c, horizontal_accel, speed_limit);
    flight_route_waypoint(c,a->waypoint_index,&target_x,&target_y,&target_up);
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
      if (flight_route_is_flythrough(c->waypoint_actions[a->waypoint_index]))
        pass_speed = flight_route_pass_speed(c, a->waypoint_index, horizontal_accel,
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
    int smooth_takeoff=a->takeoff_profile.active;
    if (!smooth_takeoff && fabsf(du) > 0.001f) {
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
    a->setpoint_ax = (a->setpoint_vx - old_vx) / dt;
    a->setpoint_ay = (a->setpoint_vy - old_vy) / dt;
    if(smooth_takeoff) {
      takeoff_profile_step(&a->takeoff_profile,a->height_agl,a->height_vup,target_up,
          c->climb_rate_m_s,c->takeoff_accel_m_s2,TAKEOFF_JERK_M_S3,dt);
      a->setpoint_up=a->takeoff_profile.height;
      a->setpoint_vup=a->takeoff_profile.velocity;
      a->setpoint_aup=a->takeoff_profile.accel;
    } else {
      vertical_dv = fminf(vertical_accel * dt,
                           fabsf(desired_vup - old_vup));
      a->setpoint_vup = old_vup + copysignf(vertical_dv,
                                             desired_vup - old_vup);
      if (fabsf(du) <= 0.001f && fabsf(old_vup) <= vertical_accel * dt) {
        /* Snap only after a bounded one-step stop is possible. Never discard
           a residual velocity greater than a*dt at the target. */
        a->setpoint_up = target_up;
        a->setpoint_vup = 0.0f;
      } else {
        a->setpoint_up += a->setpoint_vup * dt;
      }
      a->setpoint_aup = (a->setpoint_vup - old_vup) / dt;
    }
    /* Let PX4 hold the first hover with a fixed horizontal position target;
       do not add companion-side horizontal correction feedforward. */
    if (!a->vision_control_active && a->waypoint_index == 0u &&
        !flight_route_is_flythrough(c->waypoint_actions[0]) &&
        hypotf(target_x - a->takeoff_hold_x,
               target_y - a->takeoff_hold_y) < 0.001f) {
      a->setpoint_x = target_x;
      a->setpoint_y = target_y;
      a->setpoint_vx = a->setpoint_vy = 0.0f;
      a->setpoint_ax = a->setpoint_ay = 0.0f;
    }
    flight_send_setpoint(a, now, send, a->setpoint_x, a->setpoint_y, a->setpoint_up);
    if (!a->vision_control_active && !a->takeoff_pending && !a->takeoff_profile.active &&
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
          /* The next tick opens an exposure-time gate and starts stationary
             height alignment; no image may bypass that stage. */
        }
        /* Camera control owns the target and leaves the configured action
         * untouched; otherwise the last waypoint's mode runs as before. */
        if (!a->vision_control_active) {
          if ((action == FLIGHT_ACTION_NEXT || flight_route_is_flythrough(action)) &&
              a->waypoint_index < c->extra_count) {
            ++a->waypoint_index;
          } else if (action == FLIGHT_ACTION_HOLD) {
            if (a->waypoint_index == c->extra_count && !a->bench_route_complete_ms)
              a->bench_route_complete_ms = now;
          } else {
            flight_send_command(a, send, 21, 0, 0);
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

