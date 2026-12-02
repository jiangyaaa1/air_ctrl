/* PX4 指令模块：MAVLink 打包、命令、订阅、对时与设定值发送。 */
#include "flight_internal.h"

void flight_send_message(FlightApp *a, FlightSend send, uint8_t id,
                     uint8_t *payload, uint8_t len)
{
  uint8_t frame[80];
  uint16_t size = mav_pack_v1(frame, a->tx_seq++, 245, 190, id,
                              payload, len, (uint8_t)mav_crc_extra(id));
  send(frame, size);
}

void flight_send_command(FlightApp *a, FlightSend send, uint16_t cmd, float p1, float p2)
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
  flight_send_message(a, send, 76, p, sizeof(p));
}

void flight_navigation_service(FlightApp *a,uint32_t now,FlightSend send)
{
  int64_t clock=nav_now_ns(now);
  if(!a->target_sysid || !flight_data_fresh(now,a->heartbeat_ms,1500u)) return;
  if(!a->nav_request_ms || (uint32_t)(now-a->nav_request_ms)>=200u) {
    uint8_t p[18]={0}, frame[30];
    nav_sync_begin(&g_nav_fusion.px4_clock,clock);
    mav_put_u64(p+8,(uint64_t)clock);
    p[16]=a->target_sysid;p[17]=a->target_compid;
    uint16_t n=mav_pack_v2(frame,a->tx_seq++,245,190,111,p,sizeof(p),34);
    send(frame,n);a->nav_request_ms=now;
    ++g_nav_diag.px4_requests;
  }
  /* Stagger subscriptions to leave room in UART8's bounded flight_send_command queue. */
  if(!a->nav_stream_request_ms) a->nav_stream_request_ms=now;
  if((uint32_t)(now-a->nav_stream_request_ms)>=1000u) {
    if(a->nav_stream_kind==0u) flight_send_command(a,send,511u,32.0f,33333.0f);
    else { flight_send_command(a,send,511u,105.0f,20000.0f);a->imu_request_ms=now; }
    a->nav_stream_kind^=1u;a->nav_stream_request_ms=now;
  }
}

void flight_send_setpoint(FlightApp *a, uint32_t now, FlightSend send,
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
  /* AGL is not local NED: translate physical height error at current PX4 Z. */
  mav_put_float(p + 12, a->height_ready ? a->z+a->height_agl-relative_up : a->z);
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
  if(a->height_align_phase==1 || a->height_align_phase==2) {
    /* Fixed final-waypoint XY position with bounded residual velocity FF;
       Z velocity comes from the measured-state height controller. Ignore Z
       position/acceleration so PX4 does not add a second height error term. */
    memset(p+28,0,20);
    mav_put_u16(p+48,0x0DC4u);
  } else if(a->vision_control_active) {
    if(a->vision_track_valid && a->approach.phase!=APPROACH_DONE &&
       !a->landing && !a->terminal && !a->safety_estimate_bad_since_ms) {
      /* Local NED velocity following a stored world waypoint. Position is
         ignored so PX4 cannot add a second position error term to the speed. */
      memset(p+4,0,44);
      for(unsigned k=0;k<3;++k) mav_put_float(p+16+4*k,a->approach.velocity[k]);
      flight_vision_yaw_command(a,now);
      mav_put_float(p+44,a->vision_command.yaw_rate);
      mav_put_u16(p+48,0x05C7u); /* NED velocity + independent image yaw rate */
      a->vision_velocity_mode=1u;
    } else {
      a->vision_command.yaw_rate=0.0f;
      memset(p+16,0,32);
      mav_put_u16(p+48,0x0DF8u);
    }
  } else {
    a->vision_command.yaw_rate=0.0f;
    mav_put_u16(p+48,0x0C00u);
  }
  p[50] = a->target_sysid; p[51] = a->target_compid;
  p[52] = 1; /* MAV_FRAME_LOCAL_NED */
  if((a->safety_height_wait || !a->height_ready) && !a->terminal && !a->landing) {
    /* Stop advancing while the independent height observations disagree.
       A position hold here would retain a stale local-Z target. */
    memset(p+4,0,44);
    mav_put_u16(p+48,0x05C7u); /* zero NED velocity and zero yaw rate */
    a->vision_velocity_mode=0u;
    a->vision_command.yaw_rate=0.0f;a->yaw_active=0u;
  }
  flight_send_message(a, send, 84, p, sizeof(p));
}

void flight_request_attitude(FlightApp *a, uint32_t now, FlightSend send)
{
  if (!a->attitude_request_ms || now - a->attitude_request_ms >= 2000u) {
    flight_send_command(a, send, 511u, 30.0f, 20000.0f);
    a->attitude_request_ms = now;
  }
}

