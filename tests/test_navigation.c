#include "hal_stub.h"
#include "flight_app.h"
#include "flight_config_validation.h"
#include "vision_uart_rx.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NS(ms) ((int64_t)(ms)*1000000LL)
#define PI 3.14159265358979323846f
static uint32_t tick;
static DMA_HandleTypeDef dma;
static unsigned camera_tx_count;
UART_HandleTypeDef huart2={.hdmarx=&dma};
uint32_t HAL_GetTick(void) { return tick; }
int HAL_UART_Transmit_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n)
{ (void)u;(void)p;(void)n;++camera_tx_count;return HAL_OK; }
int HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *u) { (void)u;return HAL_OK; }
int HAL_UART_AbortReceive(UART_HandleTypeDef *u) { (void)u;return HAL_OK; }
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n)
{ (void)u;(void)p;(void)n;return HAL_OK; }
void board_log_camera_rx(const volatile uint8_t *p,uint32_t n) { (void)p;(void)n; }
static void near_at(float a,float b,int line) { if(fabsf(a-b)>=.0002f) fprintf(stderr,"line %d: actual=%g expected=%g\n",line,(double)a,(double)b); assert(fabsf(a-b)<.0002f); }
#define near(a,b) near_at((a),(b),__LINE__)

static void sync_clock(NavClock *c,int64_t offset,int64_t base)
{
  for(int i=0;i<3;++i) {
    int64_t t1=base+NS(i*200);
    nav_sync_begin(c,t1);
    assert(nav_sync_finish(c,t1,t1+NS(2)+offset,t1+NS(2)+offset,t1+NS(4)));
  }
  assert(nav_clock_valid(c,base+NS(404)));
  assert(c->offset_ns==offset);
}
static void setup(void)
{
  nav_init();tick=10000;
  sync_clock(&g_nav_fusion.px4_clock,NS(5000),NS(10000));
  sync_clock(&g_nav_fusion.camera_clock,NS(100000),NS(10000));
  float t[3]={0,0,-.1f},f[3]={1,0,0};assert(nav_mount(t,f));
}
static void samples(float yaw0,float yaw1)
{
  float r[3]={0,0,yaw0},rates[3]={.1f,.2f,.3f},p[3]={1,2,-1},v[3]={10,0,0};
  nav_attitude(15600,r,rates,NS(10601));nav_position(15600,p,v,NS(10601));
  r[2]=yaw1;p[0]=1.2f;
  nav_attitude(15620,r,rates,NS(10621));nav_position(15620,p,v,NS(10621));
}
static void interpolation(void)
{
  setup();samples(0,PI/2);
  float frd[3]={sqrtf(2),-sqrtf(2),0};NavSolution o;
  assert(nav_fuse(NS(110610),frd,NS(10670),&o));
  near(o.relative_at_image[0],2);near(o.relative_at_image[1],0);
  near(o.position_at_image[0],1.1f);near(o.target_ned[0],3.1f);
  near(o.relative_now[0],1.9f);near(o.target_ned[1],2);near(o.rates[2],.3f);
  assert(o.image_px4_ns==NS(15610));
  assert(g_nav_fusion.attempt.status==NAV_OK && g_nav_fusion.attempt.sequence==1);
  assert(g_nav_fusion.attempt.attitude_before_ns==NS(15600));
  assert(g_nav_fusion.attempt.attitude_after_ns==NS(15620));
  assert(g_nav_fusion.attempt.position_before_ns==NS(15600));
  assert(g_nav_fusion.attempt.position_after_ns==NS(15620));
  /* No extrapolation, stale image, future image, and missing pose/position. */
  assert(!nav_fuse(NS(110630),frd,NS(10670),&o));
  assert(g_nav_fusion.status==NAV_NO_ATTITUDE);
  assert(g_nav_fusion.attempt.status==NAV_NO_ATTITUDE && g_nav_fusion.attempt.sequence==2);
  assert(g_nav_fusion.attempt.image_px4_ns==NS(15630));
  assert(g_nav_fusion.attempt.attitude_before_ns==NS(15620));
  assert(g_nav_fusion.attempt.attitude_after_ns==0);
  assert(!nav_fuse(NS(110610),frd,NS(11000),&o));
  assert(!nav_fuse(NS(110700),frd,NS(10670),&o));
  frd[0]=NAN;assert(!nav_fuse(NS(110610),frd,NS(10670),&o));frd[0]=1;
  g_nav_fusion.position_count=0;assert(!nav_fuse(NS(110610),frd,NS(10670),&o));
  assert(g_nav_fusion.status==NAV_NO_POSITION);
}
static void yaw_invariance(void)
{
  for(int deg=-180;deg<=180;deg+=10) {
    setup();float yaw=deg*PI/180;samples(yaw,yaw);
    float v[3]={2*cosf(yaw),-2*sinf(yaw),0};NavSolution o;
    assert(nav_fuse(NS(110610),v,NS(10670),&o));
    near(o.relative_at_image[0],2);near(o.relative_at_image[1],0);
  }
  setup();samples(179*PI/180,-179*PI/180);
  float frd[3]={-2,0,0};NavSolution o;
  assert(nav_fuse(NS(110610),frd,NS(10670),&o));near(o.relative_at_image[0],2);
  near(nav_yaw_step(179*PI/180,-179*PI/180,PI/180),PI);
}
static void tilted_frames(void)
{
  /* Independent Rz*Ry*Rx basis, including a nonzero camera lever arm already
   * contained in the FRD vector received from MaixCAM. */
  for(int roll=-30;roll<=30;roll+=15) for(int pitch=-30;pitch<=30;pitch+=15)
    for(int yaw=-180;yaw<=180;yaw+=45) {
      setup();float r=roll*PI/180,p=pitch*PI/180,y=yaw*PI/180;
      float cr=cosf(r),sr=sinf(r),cp=cosf(p),sp=sinf(p),cy=cosf(y),sy=sinf(y);
      float mat[3][3]={{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
                      {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},
                      {-sp,cp*sr,cp*cr}};
      float delta[3]={2,1,-.3f},frd[3]={0},rpy[3]={r,p,y},rates[3]={0},pos[3]={1,2,-1},v[3]={0};
      for(int j=0;j<3;++j) for(int k=0;k<3;++k) frd[j]+=mat[k][j]*delta[k];
      nav_attitude(15600,rpy,rates,NS(10601));nav_position(15600,pos,v,NS(10601));
      nav_attitude(15620,rpy,rates,NS(10621));nav_position(15620,pos,v,NS(10621));
      NavSolution out;assert(nav_fuse(NS(110610),frd,NS(10670),&out));
      for(int k=0;k<3;++k) near(out.relative_at_image[k],delta[k]);
    }
}
static void clock_guards(void)
{
  setup();NavClock *c=&g_nav_fusion.px4_clock;
  nav_sync_begin(c,NS(11000));
  assert(!nav_sync_finish(c,NS(11001),NS(16002),NS(16002),NS(11004)));
  assert(!nav_sync_finish(c,NS(11000),INT64_MAX,INT64_MAX,NS(11004)));
  assert(c->last_reject==NAV_SYNC_BAD_REPLY && c->last_rtt_ns==-1);
  assert(c->remote_rx_ns==INT64_MAX && c->reply_local_ns==NS(11004));
  assert(nav_sync_finish(c,NS(11000),NS(12002),NS(12002),NS(11004)));
  assert(c->samples==1 && !nav_clock_valid(c,NS(11004)));
  assert(g_nav_fusion.attitude_count==0);
  setup();assert(!nav_clock_valid(&g_nav_fusion.camera_clock,NS(14000)));
  nav_sync_begin(&g_nav_fusion.camera_clock,NS(15000));
  assert(g_nav_fusion.camera_clock.samples==0);
  assert(!nav_sync_finish(&g_nav_fusion.camera_clock,NS(15000),NS(115050),NS(115050),NS(15100)));
  assert(g_nav_fusion.camera_clock.last_reject==NAV_SYNC_RTT);
  assert(g_nav_fusion.camera_clock.last_rtt_ns==NS(100));
  nav_init();assert(nav_now_ns(UINT32_MAX-1)==NS(UINT32_MAX-1));
  assert(nav_now_ns(3)==NS((int64_t)UINT32_MAX+4));
  /* PX4 uint32 boot-ms rollover remains in its unwrapped TIMESYNC epoch. */
  setup();c=&g_nav_fusion.px4_clock;
  c->offset_ns=NS((int64_t)UINT32_MAX+1000)-NS(10600);
  float r[3]={0},rates[3]={0};nav_attitude(999,r,rates,NS(10600));
  assert(g_nav_fusion.attitude_count==1);
  assert(g_nav_fusion.attitudes[0].ns==NS((int64_t)UINT32_MAX+1000));
}
static void receive_mav_source(FlightApp *a,uint8_t id,const uint8_t *p,uint8_t len,
                               uint8_t sysid,uint8_t compid,int v2)
{
  uint8_t b[90];
  uint16_t n=v2?mav_pack_v2(b,0,sysid,compid,id,p,len,(uint8_t)mav_crc_extra(id)):
                mav_pack_v1(b,0,sysid,compid,id,p,len,(uint8_t)mav_crc_extra(id));
  for(unsigned i=0;i<n;++i) flight_receive(a,b[i],tick);
}
static void receive_mav(FlightApp *a,uint8_t id,const uint8_t *p,uint8_t len)
{ receive_mav_source(a,id,p,len,1,1,1); }
static uint16_t crc16(const char *s)
{
  uint16_t c=0xffff;
  while(*s) {c^=(uint16_t)(uint8_t)*s++<<8;for(int k=0;k<8;++k)c=c&0x8000?(uint16_t)((c<<1)^0x1021):(uint16_t)(c<<1);}
  return c;
}
static void camera_line(const char *body,int corrupt)
{
  char line[256];snprintf(line,sizeof(line),"%s*%04X\r\n",body,crc16(body)^corrupt);
  for(const char *p=line;*p;++p) {
    uint32_t i=g_vision_uart_rx.received_bytes;
    g_vision_uart_rx.data[i%VISION_UART_RX_SIZE]=(uint8_t)*p;
    ++g_vision_uart_rx.received_bytes;
  }
  vision_uart_rx_service();
}
static void parser_integration(void)
{
  FlightApp a;flight_init(&a);tick=10000;vision_uart_rx_init();setup();
  a.target_sysid=a.target_compid=1;
  tick=10601;uint8_t p[64]={0};mav_put_u32(p,15600);mav_put_float(p+24,.5f);
  receive_mav(&a,30,p,28);assert(g_nav_fusion.attitude_boot_ms==15600);
  near(g_nav_fusion.attitudes[0].rates[2],.5f);
  memset(p,0,sizeof(p));mav_put_u32(p,15600);mav_put_float(p+4,1);
  receive_mav(&a,32,p,28);assert(g_nav_fusion.position_boot_ms==15600);
  memset(p,0,sizeof(p));mav_put_u64(p,15600000);mav_put_float(p+20,1);mav_put_float(p+24,2);
  mav_put_float(p+28,3);mav_put_u16(p+60,0x38);
  receive_mav(&a,105,p,62);assert(g_nav_fusion.imu_time_usec==15600000);near(g_nav_fusion.gyro_rad_s[2],3);
  camera_line("XYZ,1,110600000000,1,FRD,2.0,0.0,0.0",0);
  uint32_t received=vision_uart_rx_pose()->rx_ms;
  assert(vision_uart_rx_pose()->valid && vision_uart_rx_pose()->updates==1);
  tick=10650;camera_line("XYZ,2,110600000000,1,FRD,2.0,0.0,0.0",0);
  assert(vision_uart_rx_pose()->updates==1 && vision_uart_rx_pose()->rx_ms==received);
  camera_line("XYZ,3,110590000000,1,FRD,2.0,0.0,0.0",0);
  assert(vision_uart_rx_pose()->updates==1);
  camera_line("XYZ,4,110640000000,1,FRD,2.0,0.0,0.0",1);
  assert(g_vision_uart_stats.crc_errors==1);
  camera_line("XYZ,5,110650000000,0,FRD,nan,nan,nan",0);
  assert(!vision_uart_rx_pose()->valid);
  tick=10700;
  nav_sync_begin(&g_nav_fusion.camera_clock,NS(10690));
  camera_line("SYNC,10690000000,110695000000,110695000000,0,0,-0.1,1,0,0",0);
  assert(g_nav_fusion.camera_clock.offset_ns==NS(100000));
  assert(g_nav_fusion.camera_clock.samples==4 && g_nav_fusion.mount_valid);
  near(g_nav_fusion.camera_translation[2],-.1f);
  nav_sync_begin(&g_nav_fusion.px4_clock,NS(10690));
  memset(p,0,sizeof(p));mav_put_u64(p,NS(15695));mav_put_u64(p+8,NS(10690));
  p[16]=244;p[17]=190;receive_mav(&a,111,p,18);
  assert(g_nav_fusion.px4_clock.samples==4);
  assert(g_nav_diag.px4_wrong_target==1 && g_nav_diag.px4_accepted==1);
  assert(g_nav_diag.px4_compat_accepted==1);
  p[16]=245;receive_mav(&a,111,p,18);
  assert(g_nav_fusion.px4_clock.samples==4);
  assert(g_nav_diag.px4_replies==2 && g_nav_diag.px4_accepted==1);
  assert(g_nav_diag.px4_unmatched_echo==1);
}
static MavMessage sent_target;
static unsigned sent_count, sent_lands;
static void capture(const uint8_t *b,uint16_t len)
{
  MavParser parser;MavMessage m;mav_parser_init(&parser);
  ++sent_count;
  for(unsigned i=0;i<len;++i)
    if(mav_parse_byte(&parser,b[i],&m)) {
      if(m.msgid==84) sent_target=m;
      if(m.msgid==76 && mav_get_u16(m.payload+28)==21u) ++sent_lands;
    }
}
static void refresh_flight(FlightApp *a)
{
  a->heartbeat_ms=a->position_ms=a->attitude_ms=a->estimator_ms=a->range_ms=tick;
}
static void camera_waypoint_fixture(FlightApp *a)
{
  flight_init(a);tick=10000;vision_uart_rx_init();setup();tick=10650;
  a->target_sysid=a->target_compid=1;
  a->armed=a->offboard=a->ever_disarmed=a->home_valid=a->origin_frozen=1;
  a->home_x=10;a->home_y=20;a->home_z=3;
  a->x=11.2f;a->y=22;a->z=2;
  a->setpoint_x=1.2f;a->setpoint_y=2;a->setpoint_up=1;
  refresh_flight(a);a->bench_yaw_valid=1;a->safety_reference_z=a->home_z;
  a->estimator_flags=46;a->range_valid=a->safety_reference_valid=1;a->range_m=1;
  a->vision_route_complete=a->vision_gate_seen=1;a->vision_gate_ns=NS(10600);
  a->nav_request_ms=a->nav_stream_request_ms=a->estimator_request_ms=a->attitude_request_ms=tick;
  a->landed_request_ms=tick;a->last_tx_ms=tick-50;
  g_nav_fusion.attitude_count=g_nav_fusion.position_count=0;
  g_nav_fusion.px4_clock.samples=0;
}
static void position_packet(float x,float y,float z)
{
  assert(sent_target.msgid==84 && sent_target.payload[52]==1);
  assert(mav_get_u16(sent_target.payload+48)==0x0df8);
  near(mav_get_float(sent_target.payload+4),x);
  near(mav_get_float(sent_target.payload+8),y);
  near(mav_get_float(sent_target.payload+12),z);
}
static void goal_packet(FlightApp *a,float x,float y,float z)
{
  assert(sent_target.msgid==84 && sent_target.payload[52]==1);
  assert(mav_get_u16(sent_target.payload+48)==0x05c7);
  near(a->approach.target[0],x);near(a->approach.target[1],y);near(a->approach.target[2],z);
  for(unsigned k=0;k<3;++k)
    near(mav_get_float(sent_target.payload+16+4*k),a->approach.velocity[k]);
  near(mav_get_float(sent_target.payload+44),0);
}
static void flight_pipeline(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  /* Legacy XYZ works without image-error fields, PX4 sync or pose history. */
  camera_line("XYZ,1,110610000000,1,FRD,2.0,0.3,0.2",0);
  flight_tick(&a,tick,capture);
  assert(!a.terminal && a.vision_control_active && a.vision_track_valid);
  goal_packet(&a,13.2f,22.3f,2.2f);
  near(a.vision_raw_x,2);near(a.vision_raw_y,.3f);near(a.vision_raw_z,.2f);
  /* Holding/duplicating the same image never adds it again after movement. */
  tick+=50;refresh_flight(&a);a.x+=.1f;
  camera_line("XYZ,2,110610000000,1,FRD,2.0,0.3,0.2",0);
  flight_tick(&a,tick,capture);goal_packet(&a,13.2f,22.3f,2.2f);
  /* A new frame reanchors at the current aircraft position. */
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,3,110720000000,1,FRD,1.9,0.3,0.2,0.8,-0.8,1.9",0);
  flight_tick(&a,tick,capture);goal_packet(&a,13.2f,22.3f,2.2f);
  /* Loss keeps the stored world goal and acceleration progression. */
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,4,110770000000,0,FRD,nan,nan,nan",0);
  flight_tick(&a,tick,capture);assert(a.vision_track_valid);
  goal_packet(&a,13.2f,22.3f,2.2f);near(a.vision_raw_x,1.9f);
  assert(hypotf(a.approach.velocity[0],a.approach.velocity[1])>.1f);
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,5,110820000000,1,FRD,1.5,-0.2,-0.1",0);
  flight_tick(&a,tick,capture);assert(a.vision_track_valid);
  goal_packet(&a,a.x+1.5f,a.y-.2f,a.z-.1f);
  tick+=400;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.vision_track_valid);goal_packet(&a,a.x+1.5f,a.y-.2f,a.z-.1f);
  /* Pre-gate frames and unknown attitude cannot start a position target. */
  camera_waypoint_fixture(&a);a.vision_gate_ns=NS(10620);
  camera_line("XYZ,1,110610000000,1,FRD,2,0,0",0);
  flight_tick(&a,tick,capture);assert(!a.vision_control_active);
  camera_waypoint_fixture(&a);a.bench_yaw_valid=0;
  camera_line("XYZ,1,110610000000,1,FRD,2,0,0",0);
  flight_tick(&a,tick,capture);assert(!a.vision_control_active);
  /* At east heading, forward is east and right is south. */
  camera_waypoint_fixture(&a);a.bench_yaw=PI/2;
  camera_line("XYZ,1,110610000000,1,FRD,2.0,0.3,0.2",0);
  flight_tick(&a,tick,capture);goal_packet(&a,a.x-.3f,a.y+2,a.z+.2f);
  /* Nonlevel attitude uses the full FRD basis, not just a Z sign flip. */
  camera_waypoint_fixture(&a);a.roll=PI/18;a.pitch=-PI/12;a.bench_yaw=PI/2;
  camera_line("XYZ,1,110610000000,1,FRD,2.0,0.3,0.2",0);
  flight_tick(&a,tick,capture);
  float cr=cosf(a.roll),sr=sinf(a.roll),cp=cosf(a.pitch),sp=sinf(a.pitch);
  goal_packet(&a,a.x-cr*.3f+sr*.2f,
                  a.y+cp*2+sp*sr*.3f+sp*cr*.2f,
                  a.z-sp*2+cp*sr*.3f+cp*cr*.2f);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.setpoint_frame==1);
  assert(g_flight_safety.nav_log.image_track_valid);
  near(g_flight_safety.vision_ned_n,a.setpoint_x-a.relative_x);
  float saved_goal[3];memcpy(saved_goal,a.approach.target,sizeof(saved_goal));
  /* A protection pause can stop motion without replacing the tracking goal. */
  tick+=50;refresh_flight(&a);a.estimator_flags=0;
  flight_tick(&a,tick,capture);
  assert(a.safety_estimate_bad_since_ms && !a.vision_track_valid);
  position_packet(a.x,a.y,a.z);
  for(unsigned k=0;k<3;++k) near(a.approach.target[k],saved_goal[k]);
  tick+=50;refresh_flight(&a);a.estimator_flags=46;
  camera_line("XYZ,100,100000000000,0,FRD,nan,nan,nan",0);
  flight_tick(&a,tick,capture);
  assert(a.vision_track_valid && !a.safety_estimate_bad_since_ms);
  goal_packet(&a,saved_goal[0],saved_goal[1],saved_goal[2]);
  puts("PASS: relative XYZ waypoints, rotated FRD, duplicate freeze, loss/expiry persistence and estimator hold and mission gate");
}
static void persistent_target(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  camera_line("XYZ,1,110610000000,1,FRD,10,0,0",0);
  flight_tick(&a,tick,capture);
  float goal=a.approach.target[0],previous=a.approach.velocity[0];
  for(unsigned i=0;i<40;++i) {
    tick+=50;refresh_flight(&a);
    camera_line("XYZ,2,110620000000,0,FRD,nan,nan,nan",0);
    flight_tick(&a,tick,capture);
    assert(a.vision_track_valid && !a.terminal);
    goal_packet(&a,goal,a.y,a.z);
    assert(a.approach.velocity[0]+.0001f>=previous);
    previous=a.approach.velocity[0];
  }
  near(a.approach.velocity[0],1.0f); /* never falls back to .18 */
  tick+=120000;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(!nav_clock_valid(&g_nav_fusion.camera_clock,NS(tick)));
  goal_packet(&a,goal,a.y,a.z);near(a.approach.velocity[0],1);
  /* Pure stale-data acceptance cannot move the latched target. */
  camera_line("XYZ,3,110610000000,1,FRD,50,0,0",0);
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  goal_packet(&a,goal,a.y,a.z);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.version==5);
  assert(g_flight_safety.nav_log.approach_phase==APPROACH_FLYING);
  assert(abs(g_flight_safety.nav_log.target_n_mm-(int)(goal*1000))<=1);
  assert(g_flight_safety.nav_log.command_ned_mm_s[0]==1000);
  puts("PASS: invalid/stale observations and 120-second camera loss retain target and 1 m/s cruise");
}
static void camera_target_at(unsigned sequence,uint32_t image_ms,float x)
{
  char line[140];
  snprintf(line,sizeof(line),"XYZ,%u,%llu,1,FRD,%.4f,0,0",sequence,
      (unsigned long long)NS(100000u+image_ms),(double)x);
  camera_line(line,0);
}
static void repeat_approach_regression(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  camera_target_at(1,tick-10,2);flight_tick(&a,tick,capture);
  float first=a.approach.target[0];
  a.x=first+.05f;
  a.approach.velocity[0]=1;a.approach.velocity[1]=a.approach.velocity[2]=0;
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_BRAKING);
  unsigned seq=2;
  for(unsigned i=0;i<30 && a.approach.phase==APPROACH_BRAKING;++i) {
    tick+=50;refresh_flight(&a);
    camera_target_at(seq++,tick-10,3); /* valid packets during braking are ignored */
    flight_tick(&a,tick,capture);near(a.approach.target[0],first);
  }
  assert(a.approach.phase==APPROACH_DONE);
  uint32_t done=tick;
  near((float)(a.vision_gate_ns/1000000LL),(float)done);
  position_packet(first,a.y,a.z);
  float hold_x=a.setpoint_x,hold_y=a.setpoint_y,hold_up=a.setpoint_up;
  near(hold_x,first-a.home_x);
  assert(fabsf(a.home_x+hold_x-a.x)>.04f); /* overshoot must not become the goal */
  /* Replaying the unconsumed valid braking frame cannot restart the pass. */
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_DONE);position_packet(first,a.y,a.z);
  camera_target_at(seq++,done-1,4); /* even a recent unconsumed image before DONE */
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_DONE);
  camera_target_at(seq++,done,4); /* same millisecond as completion is not newer */
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_DONE);
  camera_line("XYZ,500,100000000000,0,FRD,nan,nan,nan",0);
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_DONE);
  near(a.setpoint_x,hold_x);near(a.setpoint_y,hold_y);near(a.setpoint_up,hold_up);
  a.x+=.1f; /* aircraft drifts while no fresh target arrives */
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_DONE);
  position_packet(first,a.y,a.z);near(a.approach.target[0],first);
  flight_publish_telemetry(&a,tick,0);
  near(g_flight_telemetry.setpoint_x,first-a.home_x);
  assert(abs(g_flight_safety.nav_log.target_n_mm-(int)(first*1000))<=1);
  /* Reproduce the log's phase=3 + valid target at about 1.52m: now it moves. */
  tick+=50;refresh_flight(&a);camera_target_at(seq++,tick-10,1.522f);
  flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_FLYING && a.vision_track_valid);
  float second=a.x+1.522f;
  goal_packet(&a,second,a.y,a.z);assert(mav_get_float(sent_target.payload+16)>0);
  /* The same image, with a larger sender sequence, cannot move the new goal. */
  uint32_t accepted_image=tick-10;
  tick+=50;refresh_flight(&a);camera_target_at(seq++,accepted_image,8);
  flight_tick(&a,tick,capture);goal_packet(&a,second,a.y,a.z);
  camera_line("XYZ,501,100000000001,0,FRD,nan,nan,nan",0);
  tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_FLYING);goal_packet(&a,second,a.y,a.z);
  tick+=400;refresh_flight(&a);flight_tick(&a,tick,capture);
  assert(a.approach.phase==APPROACH_FLYING);goal_packet(&a,second,a.y,a.z);
  assert(a.approach.velocity[0]>0);
  float saved_raw=a.vision_raw_x;
  /* A new frame on the crossing tick may be rejected by the braking state.
     Neither its raw coordinates nor its world goal may replace accepted data. */
  a.x=second+.05f;
  tick+=50;refresh_flight(&a);camera_target_at(seq++,tick-10,5);
  flight_tick(&a,tick,capture);
  near(a.approach.target[0],second);near(a.vision_raw_x,saved_raw);
  assert(a.approach.phase==APPROACH_BRAKING);
  puts("PASS: brake completes, no-new/old/duplicate images keep last calculated goal, post-brake valid image starts second approach, loss preserves second goal");
}
static void removed_impact_and_ramps(void)
{
  FlightConfig saved=g_flight_config;
  g_flight_config.target_x_m=5;g_flight_config.target_up_m=1;
  g_flight_config.extra_count=1;g_flight_config.extra_waypoints[0].x_m=7;
  g_flight_config.extra_waypoints[0].up_m=1;
  g_flight_config.waypoint_actions[0]=FLIGHT_ACTION_FLY_THROUGH_IMPACT_SKIP;
  FlightApp a;camera_waypoint_fixture(&a);
  a.vision_route_complete=a.vision_gate_seen=0;
  a.x=a.home_x;a.y=a.home_y;a.z=a.home_z-1;
  a.setpoint_x=a.setpoint_y=0;a.setpoint_up=1;
  uint8_t imu[62]={0};mav_put_u16(imu+60,7);
  mav_put_float(imu+16,-9.81f);receive_mav(&a,105,imu,sizeof(imu));
  tick+=50;refresh_flight(&a);
  mav_put_float(imu+8,150);receive_mav(&a,105,imu,sizeof(imu));
  flight_tick(&a,tick,capture);
  assert(a.waypoint_index==0 && !a.terminal && !a.landing);
  /* Immediately use horizontal acceleration 1, not departure acceleration .1
     or a one-second release factor. */
  near(a.setpoint_vx,.1f);near(a.setpoint_ax,1);
  flight_publish_telemetry(&a,tick,0);
  assert(!g_flight_telemetry.impact_skip_count && !g_flight_telemetry.impact_hold_active);
  assert(g_flight_telemetry.imu_age_ms==UINT32_MAX);
  g_flight_config=saved;
  puts("PASS: IMU cannot trigger impact actions; no departure/cruise/release timers");
}

static void formatting(void)
{
  char a[21],b[22];nav_format_u64(a,UINT64_MAX);nav_format_i64(b,INT64_MIN);
  assert(!strcmp(a,"18446744073709551615"));assert(!strcmp(b,"-9223372036854775808"));
  nav_format_u64(a,0);assert(!strcmp(a,"0"));
}
static void camera_readiness(void)
{
  nav_init();tick=5000;vision_uart_rx_init();camera_tx_count=0;
  vision_uart_rx_service();assert(camera_tx_count==0);
  camera_line("READY,1000000000",1);assert(camera_tx_count==0);
  camera_line("READY,1000000000",0);
  assert(camera_tx_count==1 && g_vision_uart_stats.camera_ready);
  assert(g_vision_uart_stats.camera_sessions==1);
  tick=5010;
  camera_line("SYNC,5000000000,105005000000,105005000000,0,0,-1.0e-1,1.0e0,0,0",0);
  assert(g_nav_fusion.camera_clock.samples==1 && g_nav_fusion.mount_valid);
  assert(g_vision_uart_stats.sync_accepted==1);
  near(g_nav_fusion.camera_translation[2],-.1f);
  camera_line("XYZ,1,105005000000,1,FRD,1.25e1,-2.5e-1,0.0",0);
  near(vision_uart_rx_pose()->x,12.5f);near(vision_uart_rx_pose()->y,-.25f);
  tick=5100;camera_line("READY,1000000000",0);
  assert(g_nav_fusion.camera_clock.samples==1 && vision_uart_rx_pose()->valid);
  camera_line("READY,2000000000",0);
  assert(g_vision_uart_stats.camera_sessions==2);
  assert(!g_nav_fusion.camera_clock.samples && !vision_uart_rx_pose()->valid);
  assert(camera_tx_count==2);
  tick=5200;camera_line("READY,2000000000",1);
  tick=6701;vision_uart_rx_service();
  assert(!g_vision_uart_stats.camera_ready && camera_tx_count==2);
  tick=6800;camera_line("XYZ,2,500000000,0,FRD,nan,nan,nan",0);
  assert(g_vision_uart_stats.camera_ready && camera_tx_count==3);
}
static const char *csv_field(const char *columns,const char *row,const char *wanted)
{
  size_t wanted_length=strlen(wanted);
  while(*columns) {
    const char *next=strchr(columns,',');assert(next);
    if((size_t)(next-columns)==wanted_length && !strncmp(columns,wanted,wanted_length)) return row;
    columns=next+1;row=strchr(row,',');assert(row);++row;
  }
  assert(!"CSV column missing");return NULL;
}
static void diagnostic_logging(void)
{
  FlightApp a;flight_init(&a);tick=10000;vision_uart_rx_init();setup();samples(0,0);
  float frd[3]={2,0,0};NavSolution solution;
  assert(nav_fuse(NS(110610),frd,NS(10670),&solution));
  tick=10700;
  g_nav_diag.px4_requests=12;g_nav_diag.px4_replies=11;g_nav_diag.px4_accepted=10;
  g_nav_diag.px4_compat_accepted=9;g_nav_diag.px4_reply_target_system=17;
  g_nav_diag.px4_reply_target_component=42;g_nav_diag.px4_reply_wire_len=18;
  g_nav_diag.px4_reply_echo_matched=1;g_nav_diag.px4_reply_ts1_ns=9007199254740993LL;
  g_vision_uart_stats.sync_requests=20;g_vision_uart_stats.sync_replies=19;
  g_vision_uart_stats.sync_accepted=18;
  flight_publish_telemetry(&a,tick,0x40000004u);
  NavLogSnapshot snapshot=g_flight_safety.nav_log;
  assert(!(g_flight_safety_seq&1u) && snapshot.version==5 && snapshot.snapshot_ms==tick);
  assert(snapshot.local_now_ns==NS(10700));
  assert(snapshot.diag.px4_requests==12 && snapshot.camera_accepted==18);
  assert(snapshot.attempt.image_px4_ns==NS(15610));
  assert(snapshot.latest_attitude_ns==NS(15620) && snapshot.latest_position_ns==NS(15620));
  assert(snapshot.px4.request_ns==NS(10400) && snapshot.px4.echo_ns==NS(10400));
  assert(snapshot.px4.reply_local_ns==NS(10404) && snapshot.px4.last_rtt_ns==NS(4));
  char row[2048];const char *columns=nav_log_columns();
  int len=nav_log_csv(row,sizeof(row),&snapshot);assert(len>0);
  const char *value=csv_field(columns,row,"maxicam_px4_sync_requests");
  assert(!strncmp(value,"12,",3));
  value=csv_field(columns,row,"maxicam_attempt_position_after_px4_ns");
  assert(!strncmp(value,"15620000000,",12));
  value=csv_field(columns,row,"maxicam_px4_sync_compat_accepted");
  assert(!strncmp(value,"9,",2));
  value=csv_field(columns,row,"maxicam_px4_sync_reply_target_system");
  assert(!strncmp(value,"17,",3));
  value=csv_field(columns,row,"maxicam_px4_sync_reply_ts1_ns");
  assert(!strncmp(value,"9007199254740993,",17));
  snapshot.px4.last_offset_ns=INT64_MIN;snapshot.camera.last_offset_ns=INT64_MAX;
  snapshot.attempt.camera_image_ns=9007199254740993ULL;
  len=nav_log_csv(row,sizeof(row),&snapshot);assert(len>0);
  assert(strstr(row,"-9223372036854775808,") && strstr(row,"9223372036854775807,"));
  assert(strstr(row,"9007199254740993,"));
  unsigned header_count=0,row_count=0;
  for(const char *p=columns;*p;++p) header_count+=*p==',';
  for(const char *p=row;*p;++p) row_count+=*p==',';
  assert(header_count==96 && row_count==header_count);
  char small[18];memset(small,'Z',sizeof(small));
  assert(nav_log_csv(small+1,16,&snapshot)==-1 && small[0]=='Z' && small[17]=='Z');
  assert(nav_log_csv(small,0,&snapshot)==-1);
  memset(&snapshot,0xff,sizeof(snapshot));
  snapshot.px4.last_offset_ns=INT64_MIN;snapshot.camera.last_offset_ns=INT64_MIN;
  assert(nav_log_csv(row,sizeof(row),&snapshot)>0);
}
static void px4_reply_guards(void)
{
  FlightApp a;flight_init(&a);tick=10000;a.target_sysid=a.target_compid=1;
  uint8_t p[18]={0};mav_put_u64(p,NS(15002));mav_put_u64(p+8,NS(10000));
  p[16]=17;p[17]=42;
  receive_mav(&a,111,p,18);
  assert(g_nav_diag.px4_unmatched_echo==1 && g_nav_diag.px4_accepted==0);
  nav_sync_begin(&g_nav_fusion.px4_clock,NS(tick));
  receive_mav_source(&a,111,p,18,2,1,1);
  receive_mav_source(&a,111,p,18,1,197,1);
  assert(g_nav_diag.px4_other_source==2 && g_nav_fusion.px4_clock.pending_ns==NS(10000));
  mav_put_u64(p+8,NS(9999));receive_mav(&a,111,p,18);
  assert(g_nav_diag.px4_unmatched_echo==2 && !g_nav_fusion.px4_clock.samples);
  assert(g_nav_fusion.px4_clock.pending_ns==NS(10000));
  mav_put_u64(p+8,NS(10000));tick=10004;receive_mav(&a,111,p,18);
  assert(g_nav_diag.px4_accepted==1 && g_nav_diag.px4_compat_accepted==1);
  assert(g_nav_fusion.px4_clock.offset_ns==NS(5000));
  receive_mav(&a,111,p,18);
  assert(g_nav_diag.px4_unmatched_echo==3 && g_nav_diag.px4_accepted==1);
  tick=10200;nav_sync_begin(&g_nav_fusion.px4_clock,NS(tick));
  receive_mav(&a,111,p,18); /* prior reply must not consume a new request */
  assert(g_nav_diag.px4_unmatched_echo==4 && g_nav_fusion.px4_clock.pending_ns==NS(10200));
  mav_put_u64(p,NS(15202));mav_put_u64(p+8,NS(10200));tick=10204;
  receive_mav(&a,111,p,18);assert(g_nav_diag.px4_accepted==2);
  tick=10400;nav_sync_begin(&g_nav_fusion.px4_clock,NS(tick));
  mav_put_u64(p,NS(15402));mav_put_u64(p+8,NS(10400));tick=10404;
  receive_mav_source(&a,111,p,16,1,1,0); /* MAVLink 1, no extensions */
  assert(g_nav_diag.px4_accepted==3 && nav_clock_valid(&g_nav_fusion.px4_clock,NS(tick)));
  tick=10600;nav_sync_begin(&g_nav_fusion.px4_clock,NS(tick));
  mav_put_u64(p,NS(15602));mav_put_u64(p+8,NS(10600));tick=10604;
  receive_mav(&a,111,p,17); /* trimmed component byte, bad system extension */
  assert(g_nav_diag.px4_accepted==4 && g_nav_diag.px4_reply_wire_len==17);
  tick=10800;nav_sync_begin(&g_nav_fusion.px4_clock,NS(tick));
  mav_put_u64(p,NS(15802));mav_put_u64(p+8,NS(10800));tick=10804;
  uint8_t frame[40];uint16_t n=mav_pack_v2(frame,0,1,1,111,p,18,34);
  frame[n-1]^=1;
  for(unsigned i=0;i<n;++i) flight_receive(&a,frame[i],tick);
  assert(g_nav_diag.px4_accepted==4 && g_nav_fusion.px4_clock.pending_ns==NS(10800));
  receive_mav(&a,111,p,16); /* MAVLink 2 with all extensions omitted */
  assert(g_nav_diag.px4_accepted==5 && g_nav_diag.px4_reply_wire_len==16);
  tick=11000;nav_sync_begin(&g_nav_fusion.px4_clock,NS(tick));
  mav_put_u64(p,NS(16030));mav_put_u64(p+8,NS(11000));tick=11060;
  receive_mav(&a,111,p,18); /* correlated packet, RTT still too large */
  assert(g_nav_diag.px4_accepted==5 && g_nav_fusion.px4_clock.last_reject==NAV_SYNC_RTT);
  tick=11200;nav_sync_begin(&g_nav_fusion.px4_clock,NS(tick));
  mav_put_u64(p,NS(16202));mav_put_u64(p+8,NS(11200));p[16]=245;p[17]=23;tick=11204;
  receive_mav(&a,111,p,18); /* only component extension is uninitialised */
  assert(g_nav_diag.px4_accepted==6 && g_nav_diag.px4_reply_echo_matched==1);
}
static void discard_send(const uint8_t *p,uint16_t n) { (void)p;(void)n; }
static void heartbeat_fixture(FlightApp *a)
{
  tick=10000;flight_init(a);vision_uart_rx_init();
  a->target_sysid=a->target_compid=1;
  a->armed=a->offboard=a->ever_disarmed=a->home_valid=a->origin_frozen=1;
  a->z=-1;a->setpoint_up=1;
  a->heartbeat_ms=tick-2000;
  a->position_ms=a->attitude_ms=a->estimator_ms=a->range_ms=tick;
  a->estimator_flags=46;a->range_valid=a->safety_reference_valid=1;
  a->range_m=1;a->last_tx_ms=tick-50;
}
static void heartbeat_timeout_regression(void)
{
  FlightConfig saved=g_flight_config,c=saved;
  c.target_x_m=c.target_y_m=0;c.target_up_m=1;c.extra_count=0;
  c.waypoint_actions[0]=FLIGHT_ACTION_HOLD;
  const uint32_t accepted[]={0,500,1500,10000};
  for(unsigned i=0;i<sizeof(accepted)/sizeof(accepted[0]);++i) {
    c.heartbeat_timeout_ms=accepted[i];assert(flight_config_valid(&c));
  }
  const uint32_t rejected[]={1,499,10001,UINT32_MAX};
  for(unsigned i=0;i<sizeof(rejected)/sizeof(rejected[0]);++i) {
    c.heartbeat_timeout_ms=rejected[i];assert(!flight_config_valid(&c));
  }
  c.heartbeat_timeout_ms=1500;g_flight_config=c;
  FlightApp a;heartbeat_fixture(&a);
  flight_tick(&a,tick,discard_send);assert(a.terminal);
  a.heartbeat_ms=tick;flight_tick(&a,tick,discard_send);assert(a.terminal);

  c.heartbeat_timeout_ms=0;g_flight_config=c;heartbeat_fixture(&a);
  for(unsigned i=0;i<2;++i) {
    if(i) tick+=600000;
    a.position_ms=a.attitude_ms=a.estimator_ms=a.range_ms=tick;
    sent_target=(MavMessage){0};flight_tick(&a,tick,capture);
    assert(!a.terminal && !a.landing && !a.safety_fault);
    assert(sent_target.msgid==84); /* Waiting must keep Offboard alive. */
  }
  a.heartbeat_ms=tick;tick+=50;
  a.position_ms=a.attitude_ms=a.estimator_ms=a.range_ms=tick;
  flight_tick(&a,tick,capture);assert(!a.terminal);

  heartbeat_fixture(&a);a.position_ms=tick-1000;
  flight_tick(&a,tick,discard_send);assert(a.terminal);
  heartbeat_fixture(&a);a.heartbeat_ms=0;a.armed=a.home_valid=0;
  sent_target=(MavMessage){0};flight_tick(&a,tick,capture);
  assert(!a.terminal && a.safety_wait==9 && sent_target.msgid!=84);
  g_flight_config=saved;
  puts("PASS: heartbeat timeout, zero waits with continuous setpoints, first-heartbeat and position guards");
}
static void px4_compat_regression(void)
{
  /* Reproduce the uploaded log's 445 replies / 439 address mismatches.
   * Addresses of rejected wire packets were not saved: nonmatching values
   * below are simulated. Six normal-address reply times follow the CSV. */
  const unsigned normal[]={0,79,122,240,262,306};
  FlightApp a;flight_init(&a);tick=6000;a.target_sysid=a.target_compid=1;
  NavClock old={0};unsigned old_accepted=0;uint32_t old_max_samples=0;
  for(unsigned i=0;i<445;++i) {
    tick=6493u+i*200u;a.heartbeat_ms=tick;
    flight_tick(&a,tick,discard_send);
    int64_t request=NS(tick);assert(g_nav_fusion.px4_clock.pending_ns==request);
    nav_sync_begin(&old,request);
    int addressed=0;for(unsigned j=0;j<sizeof(normal)/sizeof(normal[0]);++j) addressed|=i==normal[j];
    int64_t drift=(int64_t)i*260000LL;
    int64_t remote=request+2500000LL-5190946000LL-drift;
    uint8_t p[28]={0};mav_put_u64(p,(uint64_t)remote);mav_put_u64(p+8,(uint64_t)request);
    p[16]=addressed?245:17;p[17]=addressed?190:42;
    tick+=5;
    if(addressed && nav_sync_finish(&old,request,remote,remote,NS(tick))) ++old_accepted;
    if(old.samples>old_max_samples) old_max_samples=old.samples;
    receive_mav(&a,111,p,18);
    if(i>=2) assert(nav_clock_valid(&g_nav_fusion.px4_clock,NS(tick)));
    memset(p,0,sizeof(p));mav_put_u32(p,(uint32_t)(remote/1000000LL));
    receive_mav(&a,30,p,28);
    mav_put_float(p+4,1);mav_put_float(p+8,2);mav_put_float(p+12,-1);
    receive_mav(&a,32,p,28);
  }
  assert(old_accepted==6 && old_max_samples==1);
  assert(g_nav_diag.px4_requests==445 && g_nav_diag.px4_replies==445);
  assert(g_nav_diag.px4_accepted==445 && g_nav_diag.px4_compat_accepted==439);
  assert(g_nav_diag.px4_wrong_target==439 && !g_nav_diag.px4_unmatched_echo);
  assert(g_nav_fusion.attitude_count && g_nav_fusion.position_count);
  sync_clock(&g_nav_fusion.camera_clock,NS(100000),NS(tick-404u));
  float t[3]={0,0,0},f[3]={1,0,0};assert(nav_mount(t,f));
  int64_t latest=g_nav_fusion.attitudes[(g_nav_fusion.attitude_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE].ns;
  uint64_t image=(uint64_t)(latest-g_nav_fusion.px4_clock.offset_ns+NS(100000));
  float frd[3]={2,0,0};NavSolution solution;
  assert(nav_fuse(image,frd,NS(tick),&solution));
  near(solution.target_ned[0],3);near(solution.target_ned[1],2);near(solution.target_ned[2],-1);
  tick+=195;a.heartbeat_ms=tick;flight_tick(&a,tick,discard_send);
  assert(g_nav_diag.px4_requests==446 && g_nav_diag.px4_replies==445);
  puts("PASS: simulated 439/445 address-mismatch regression; old accepts 6, fixed accepts 445 and fuses coordinates");
}
/* Regression for UNSYNC_00001 (4).CSV: the saved takeoff baseline must
 * remain frozen while moderate range/local-Z disagreement is confirmed. */
static void height_fixture(FlightApp *a,int taking_off)
{
  camera_waypoint_fixture(a);
  a->vision_route_complete=a->vision_gate_seen=0;
  a->takeoff_pending=taking_off;a->takeoff_started_ms=tick;
  a->safety_ground_range=.02f;a->ground_range_valid=0;
  a->safety_reference_z=a->home_z;
}
static void height_step(FlightApp *a,uint32_t dt,float range_up,float local_up)
{
  tick+=dt;refresh_flight(a);a->range_m=.02f+range_up;
  a->z=a->home_z-local_up;flight_tick(a,tick,capture);
}
static void zero_velocity_packet(void)
{
  assert(sent_target.msgid==84 && sent_target.payload[52]==1);
  assert(mav_get_u16(sent_target.payload+48)==0x05c7);
  for(unsigned k=16;k<=44;k+=4) near(mav_get_float(sent_target.payload+k),0);
}
static void takeoff_height_regression(void)
{
  FlightApp a;height_fixture(&a,1);
  sent_lands=0;
  float ref=a.safety_reference_z,base=a.safety_ground_range;
  for(unsigned i=0;i<8;++i) {
    height_step(&a,100,.814f,.443f); /* logged 37.1 cm discrepancy */
    assert(!a.terminal && !a.landing && a.safety_height_wait);
    assert(a.safety_wait==10);zero_velocity_packet();
    near(a.safety_reference_z,ref);near(a.safety_ground_range,base);
  }
  /* A single good sample cannot resume. Recovery needs stable fresh data. */
  height_step(&a,100,.6f,.5f);assert(a.safety_height_wait);
  tick+=300; a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=tick;
  flight_tick(&a,tick,capture);assert(a.safety_height_wait);zero_velocity_packet();
  height_step(&a,200,.6f,.5f);
  assert(!a.safety_height_wait && !a.terminal && a.safety_wait==0 && sent_lands==0);
  near(a.safety_reference_z,ref);near(a.safety_ground_range,base);
  /* Moderate takeoff inconsistency still terminates after two seconds. */
  height_fixture(&a,1);
  for(unsigned i=0;i<21;++i) height_step(&a,100,.814f,.443f);
  assert(a.terminal && a.landing && a.safety_fault==FLIGHT_FAULT_HEIGHT_DISAGREEMENT);
  tick+=10;refresh_flight(&a);flight_tick(&a,tick,capture);assert(sent_lands==1);
  /* Larger errors and post-takeoff errors retain the 500 ms confirmation. */
  height_fixture(&a,1);
  for(unsigned i=0;i<6;++i) height_step(&a,100,1.3f,.5f);
  assert(a.safety_fault==FLIGHT_FAULT_HEIGHT_DISAGREEMENT);
  height_fixture(&a,0);
  for(unsigned i=0;i<6;++i) height_step(&a,100,.814f,.443f);
  assert(a.safety_fault==FLIGHT_FAULT_HEIGHT_DISAGREEMENT);
  /* Continuous-violation timer resets below .35; the separate total wait
     deadline still stops persistent boundary chatter within five seconds. */
  height_fixture(&a,1);
  for(unsigned i=0;i<21;++i) height_step(&a,100,i%2 ? .83f:.87f,.5f);
  assert(!a.safety_fault && a.safety_height_wait);
  for(unsigned i=21;i<51;++i) height_step(&a,100,i%2 ? .83f:.87f,.5f);
  assert(a.safety_fault==FLIGHT_FAULT_HEIGHT_DISAGREEMENT);
  /* Range/attitude loss and contradictory vertical motion are independent. */
  height_fixture(&a,1);height_step(&a,100,.814f,.443f);
  tick+=1600;a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=tick;
  flight_tick(&a,tick,capture);assert(a.safety_fault==FLIGHT_FAULT_RANGE_LOST);
  height_fixture(&a,1);height_step(&a,100,.814f,.443f);
  tick+=600;a.heartbeat_ms=a.position_ms=a.range_ms=a.estimator_ms=tick;
  flight_tick(&a,tick,capture);assert(a.safety_fault==FLIGHT_FAULT_ATTITUDE_LOST);
  height_fixture(&a,1);a.vz=.5f;
  for(unsigned i=0;i<5;++i) height_step(&a,200,.5f+.15f*i,.5f+.15f*i);
  assert(a.safety_fault==FLIGHT_FAULT_VERTICAL_DIRECTION);
  puts("PASS: logged 37.1cm takeoff discrepancy pauses; recovery, deadlines, hard/inflight faults and independent protections");
}
static void recovering_height_timer_regression(void)
{
  FlightApp a;height_fixture(&a,1);sent_lands=0;
  float ref=a.safety_reference_z,base=a.safety_ground_range;
  /* Logged pre-LAND error trend in UNSYNC_00002.CSV: .361 -> .370 ->
     .358 -> .362 -> .357 -> .332 -> .310 -> .283 -> .256 m. */
  const float errors[]={.361f,.370f,.358f,.362f,.357f,.332f,.310f,.283f,.256f};
  for(unsigned i=0;i<sizeof(errors)/sizeof(errors[0]);++i) {
    height_step(&a,200,.5f+errors[i],.5f);
    assert(!a.terminal && a.safety_height_wait);zero_velocity_packet();
  }
  /* Pass the OLD two-second deadline while still in the recovery band. */
  height_step(&a,300,.756f,.5f);
  assert(!a.terminal && !a.landing && !sent_lands);
  assert(a.safety_height_since_ms==0 && a.safety_height_samples==0);
  height_step(&a,200,.756f,.5f);assert(!a.terminal);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.height_over_limit_ms==0);
  assert(g_flight_safety.nav_log.height_wait_ms==2100);
  for(unsigned i=0;i<6;++i) height_step(&a,100,.7f,.5f);
  assert(!a.safety_height_wait && !a.terminal && !sent_lands);
  near(a.safety_reference_z,ref);near(a.safety_ground_range,base);
  /* Two individually short excursions cannot sum into one long violation. */
  height_fixture(&a,1);
  for(unsigned i=0;i<12;++i) height_step(&a,100,.87f,.5f);
  height_step(&a,100,.8f,.5f);
  assert(!a.safety_height_since_ms && a.safety_height_wait);
  for(unsigned i=0;i<12;++i) height_step(&a,100,.87f,.5f);
  assert(!a.terminal && a.safety_height_wait);
  /* Boundary chatter eventually hits the independent bounded wait timer. */
  height_fixture(&a,1);height_step(&a,100,.87f,.5f);
  for(unsigned i=0;i<50;++i) height_step(&a,100,.8f,.5f);
  assert(a.safety_fault==FLIGHT_FAULT_HEIGHT_DISAGREEMENT);
  puts("PASS: recovering .256m error no longer lands at old 2s deadline; stable resume, continuous-error reset and bounded total pause");
}
int main(void)
{
  interpolation();yaw_invariance();tilted_frames();clock_guards();parser_integration();flight_pipeline();persistent_target();repeat_approach_regression();removed_impact_and_ramps();formatting();camera_readiness();diagnostic_logging();px4_reply_guards();px4_compat_regression();heartbeat_timeout_regression();takeoff_height_regression();recovering_height_timer_regression();
  puts("PASS: timestamp alignment, translation compensation, 37 yaw angles, yaw wrap, clock restart/expiry/rollover, MAVLink and camera parsers");
}
