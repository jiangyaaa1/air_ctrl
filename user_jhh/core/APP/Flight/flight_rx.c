/* PX4 数据接收模块：逐字节解码、状态更新与接收断流处理。 */
#include "flight_internal.h"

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
  memset(&a->ground_height,0,sizeof(a->ground_height));
  a->height_ready=a->range_pending=0;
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
       and stop streaming the invalid flight_send_setpoint. */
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
    /* Only a flight_data_fresh, downward-facing range sensor can confirm clearance. */
    uint16_t minimum = mav_get_u16(m.payload + 4);
    uint16_t maximum = mav_get_u16(m.payload + 6);
    uint16_t current = mav_get_u16(m.payload + 8);
    if (m.payload[12] != 25u ||
        (a->range_sensor_locked && m.payload[11] != a->range_sensor_id)) return;
    if (minimum < maximum && current != 0u &&
        !(m.len>=39u && m.payload[38]==1u) &&
        current >= minimum && current <= maximum) {
      a->range_m = (float)current * 0.01f;
      a->range_ms = now;
      a->range_valid = 1u;
      a->range_sensor_id = m.payload[11];
      a->range_boot_ms=mav_get_u32(m.payload);
      a->range_pending=1;
    } else {
      a->range_valid = 0u;
      a->range_pending=0;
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

