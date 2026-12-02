#include "hal_stub.h"
#include "flight_app.h"
#include "flight_internal.h"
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
static int fixture_ground_range;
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
/* Packet/state tests supply qualified range-height observations explicitly.
   Separate ingestion tests below exercise actual DISTANCE_SENSOR timing. */
static void refresh_with_height(FlightApp *a,float height)
{
  a->heartbeat_ms=a->position_ms=a->attitude_ms=a->estimator_ms=a->range_ms=tick;
  if(!nav_clock_valid(&g_nav_fusion.px4_clock,NS(tick)))
    g_nav_fusion.px4_clock.last_good_ns=NS(tick);
  float q[4]={1,0,0,0},p[3]={a->x,a->y,a->z},v[3]={a->vx,a->vy,a->vz};
  if(!a->ground_height.count)
    assert(ground_height_observe(&a->ground_height,NS(tick+4950),height,q,40));
  int64_t latest=a->ground_height.history[(a->ground_height.head+GROUND_HEIGHT_HISTORY-1u)%GROUND_HEIGHT_HISTORY].ns;
  if(latest!=NS(tick+5000)) {
    if(!ground_height_observe(&a->ground_height,NS(tick+5000),height,q,40)) {
      fprintf(stderr,"fixture height reject tick %u height %g status %u\n",tick,(double)height,a->ground_height.status);
      assert(0);
    }
  }
  if(!a->vision_route_complete) nav_position(tick+5000,p,v,NS(tick));
  else nav_position(tick+4950,p,v,NS(tick));
  a->height_agl=height;a->height_vup=0;a->height_ready=1;
}
static void refresh_flight(FlightApp *a)
{
  refresh_with_height(a,fixture_ground_range ? a->range_m*cosf(a->roll)*cosf(a->pitch):a->home_z-a->z);
}
static void camera_waypoint_fixture(FlightApp *a)
{
  fixture_ground_range=0;
  flight_init(a);tick=10000;vision_uart_rx_init();setup();tick=10650;
  a->target_sysid=a->target_compid=1;
  a->armed=a->offboard=a->ever_disarmed=a->home_valid=a->origin_frozen=1;
  a->home_x=10;a->home_y=20;a->home_z=3;
  a->x=11.2f;a->y=22;a->z=2;
  a->setpoint_x=1.2f;a->setpoint_y=2;a->setpoint_up=1;
  refresh_flight(a);a->bench_yaw_valid=1;a->safety_reference_z=a->home_z;
  a->estimator_flags=46;a->range_valid=a->safety_reference_valid=1;a->range_m=1;
  a->vision_route_complete=a->vision_gate_seen=1;a->vision_gate_ns=NS(10600);
  a->height_align_phase=3; /* Legacy approach tests start AFTER alignment. */
  a->nav_request_ms=a->nav_stream_request_ms=a->estimator_request_ms=a->attitude_request_ms=tick;
  a->landed_request_ms=tick;a->last_tx_ms=tick-50;
  g_nav_fusion.attitude_count=g_nav_fusion.position_count=0;

}
/* Most integration cases model a stationary camera exposure, then exercise
 * packet/state-machine behavior. Explicit delay tests below supply different
 * image/current poses without this helper. */
static void camera_confirmation_warmup(FlightApp *a)
{
  const VisionPose *image=vision_uart_rx_pose();
  VisionPose original=*image;
  if(image->valid && image->timestamp_ns>a->vision_seen_frame_ns &&
     a->vision_gate_seen && a->height_ready && !a->landing && a->estimator_flags==46 && flight_vision_raw_ready(a,tick)) {
    for(unsigned k=0;k<3;++k) {
      if(k) {
        char line[200];snprintf(line,sizeof(line),
          "XYZ,%u,%llu,1,%s,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g",
          original.sequence+k,(unsigned long long)(original.timestamp_ns+k),
          original.coordinate_frame==VISION_FRAME_OPENCV ? "CV":"FRD",
          (double)original.x,(double)original.y,(double)original.z,
          (double)original.image_error_x,(double)original.image_error_y,
          (double)(original.optical_depth>0 ? original.optical_depth:1));
        if(!original.aim_valid) {
          char *comma=line;
          for(unsigned field=0;field<8 && comma;++field) {
            comma=strchr(comma,',');
            if(comma && field<7) ++comma;
          }
          if(comma) *comma=0;
        }
        camera_line(line,0);
      }
      if(k<2 && flight_vision_raw_ready(a,tick)) flight_vision_accept_raw(a);
    }
  }
}
static void camera_tick_mode(FlightApp *a,int burst)
{
  if(!g_nav_fusion.position_count) {
    float p[3]={a->x,a->y,a->z},v[3]={a->vx,a->vy,a->vz};
    int64_t ns=a->ground_height.history[(a->ground_height.head+GROUND_HEIGHT_HISTORY-a->ground_height.count)%GROUND_HEIGHT_HISTORY].ns;
    nav_position((uint32_t)(ns/1000000LL),p,v,NS(tick));
  }
  const VisionPose *image=vision_uart_rx_pose();
  uint32_t image_ms=(uint32_t)(((int64_t)image->timestamp_ns-
                              g_nav_fusion.camera_clock.offset_ns)/1000000LL);
  if(image->valid && image_ms<=tick && tick-image_ms<=300u) {
    g_nav_fusion.px4_clock.last_good_ns=NS(tick);
    float r[3]={a->roll,a->pitch,a->bench_yaw},rate[3]={0};
    float p[3]={a->x,a->y,a->z},v[3]={a->vx,a->vy,a->vz};
    nav_attitude(image_ms+5000,r,rate,NS(tick));
    nav_position(image_ms+5000,p,v,NS(tick));
  }
  float current_p[3]={a->x,a->y,a->z},current_v[3]={a->vx,a->vy,a->vz};
  nav_position(tick+5000,current_p,current_v,NS(tick));
  float rpy[3]={a->roll,a->pitch,a->bench_yaw},rate[3]={0};
  nav_attitude(tick+5000,rpy,rate,NS(tick));
  /* Legacy coordinate/wire regressions use a three-exposure burst of the
     same stationary scene. The new guard integration tests use burst=0 and
     model separate 50ms exposures through flight_tick exclusively. */
  if(burst) camera_confirmation_warmup(a);
  flight_tick(a,tick,capture);
}
static void camera_tick(FlightApp *a) { camera_tick_mode(a,1); }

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
  near(mav_get_float(sent_target.payload+44),a->vision_command.yaw_rate);
}
static void flight_pipeline(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  /* Legacy XYZ still works; capture-time PX4 history is now required. */
  camera_line("XYZ,1,110610000000,1,FRD,2.0,0.3,0.2",0);
  camera_tick(&a);
  assert(!a.terminal && a.vision_control_active && a.vision_track_valid);
  goal_packet(&a,13.2f,22.3f,2.2f);
  near(a.vision_raw_x,2);near(a.vision_raw_y,.3f);near(a.vision_raw_z,.2f);
  /* Holding/duplicating the same image never adds it again after movement. */
  tick+=50;refresh_flight(&a);a.x+=.1f;
  camera_line("XYZ,2,110610000000,1,FRD,2.0,0.3,0.2",0);
  camera_tick(&a);goal_packet(&a,13.2f,22.3f,2.2f);
  /* A new frame reanchors at its exposure-time aircraft position. */
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,3,110720000000,1,FRD,1.9,0.3,0.2,0.8,-0.8,1.9",0);
  camera_tick(&a);goal_packet(&a,13.2f,22.3f,2.2f);
  /* Loss keeps the stored world goal and acceleration progression. */
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,4,110770000000,0,FRD,nan,nan,nan",0);
  camera_tick(&a);assert(a.vision_track_valid);
  goal_packet(&a,13.2f,22.3f,2.2f);near(a.vision_raw_x,1.9f);
  assert(hypotf(a.approach.velocity[0],a.approach.velocity[1])>.1f);
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,5,110820000000,1,FRD,1.5,-0.2,-0.1",0);
  camera_tick(&a);assert(a.vision_track_valid);
  near(a.approach.target[2],1.9f); /* latest valid jump replaces immediately */
  float reacquired_z=a.approach.target[2];
  goal_packet(&a,a.x+1.5f,a.y-.2f,reacquired_z);
  tick+=400;refresh_flight(&a);camera_tick(&a);
  assert(a.vision_track_valid);goal_packet(&a,a.x+1.5f,a.y-.2f,reacquired_z);
  /* Pre-gate frames and unknown attitude cannot start a position target. */
  camera_waypoint_fixture(&a);a.vision_gate_ns=NS(10620);
  camera_line("XYZ,1,110610000000,1,FRD,2,0,0",0);
  camera_tick(&a);assert(!a.vision_control_active);
  camera_waypoint_fixture(&a);a.bench_yaw_valid=0;
  camera_line("XYZ,1,110610000000,1,FRD,2,0,0",0);
  camera_tick(&a);assert(!a.vision_control_active);
  /* At east heading, forward is east and right is south. */
  camera_waypoint_fixture(&a);a.bench_yaw=PI/2;
  camera_line("XYZ,1,110610000000,1,FRD,2.0,0.3,0.2",0);
  camera_tick(&a);goal_packet(&a,a.x-.3f,a.y+2,a.z+.2f);
  /* Nonlevel attitude uses the full FRD basis, not just a Z sign flip. */
  camera_waypoint_fixture(&a);a.roll=PI/18;a.pitch=-PI/12;a.bench_yaw=PI/2;
  camera_line("XYZ,1,110610000000,1,FRD,2.0,0.3,0.2",0);
  camera_tick(&a);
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
  camera_tick(&a);
  assert(a.safety_estimate_bad_since_ms && !a.vision_track_valid);
  assert(!a.approach.height_plan.initialized);
  position_packet(a.x,a.y,a.z);
  for(unsigned k=0;k<3;++k) near(a.approach.target[k],saved_goal[k]);
  tick+=50;refresh_flight(&a);a.estimator_flags=46;
  camera_line("XYZ,100,100000000000,0,FRD,nan,nan,nan",0);
  camera_tick(&a);
  assert(a.vision_track_valid && !a.safety_estimate_bad_since_ms);
  assert(a.approach.height_plan.initialized);
  goal_packet(&a,saved_goal[0],saved_goal[1],saved_goal[2]);
  puts("PASS: relative XYZ waypoints, rotated FRD, duplicate freeze, loss/expiry persistence and estimator hold and mission gate");
}
static void capture_time_height_regression(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  /* Camera exposure is level at z=2; now the aircraft moved up 10cm and
     pitched down 10deg. Latest-pose conversion would lower a 4m target. */
  float r[3]={0},rate[3]={0},pos[3]={a.x,a.y,2},vel[3]={0};
  nav_attitude(15600,r,rate,NS(10601));nav_position(15600,pos,vel,NS(10601));
  nav_attitude(15620,r,rate,NS(10621));nav_position(15620,pos,vel,NS(10621));
  a.pitch=-PI/18;a.z=1.9f;
  camera_line("XYZ,1,110610000000,1,FRD,4,0,-0.1",0);
  camera_confirmation_warmup(&a);flight_tick(&a,tick,capture);
  assert(a.vision_control_active && a.approach.height.samples==1);
  goal_packet(&a,15.2f,22,1.9f); /* exposure position + rotated FRD, once */
  assert(g_nav_fusion.fused==3);
  uint32_t count=a.approach.height.samples;float trust=a.approach.height.confidence;
  float saved[3];memcpy(saved,a.approach.target,sizeof(saved));
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,2,110650000000,0,FRD,nan,nan,nan",0);
  flight_tick(&a,tick,capture);
  assert(a.approach.height.samples==count && a.approach.height.confidence==trust);
  for(unsigned k=0;k<3;++k) near(a.approach.target[k],saved[k]);
  /* Reacquisition closer to the same target, with a 10cm height correction. */
  tick+=50;refresh_flight(&a);a.pitch=0;a.x=14.2f;
  camera_line("XYZ,3,110710000000,1,FRD,1,0,-0.1",0);
  camera_tick(&a);
  assert(a.approach.height.samples==count+3 && a.approach.height.confidence>trust);
  near(a.approach.target[2],1.8f); /* latest accepted endpoint, no blending */
  saved[2]=a.approach.target[2];trust=a.approach.height.confidence;
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,4,110710000000,1,FRD,1,0,-0.8",0);
  camera_tick(&a);near(a.approach.target[2],saved[2]);
  assert(a.approach.height.confidence==trust);
  /* Missing synchronized history must not silently use current attitude. */
  camera_waypoint_fixture(&a);g_nav_fusion.position_count=0;
  camera_line("XYZ,1,110610000000,1,FRD,4,0,-0.1",0);
  flight_tick(&a,tick,capture);
  assert(!a.vision_control_active && !a.vision_track_valid);
  assert(!a.height_ready); /* measured velocity history is absent too */
  puts("PASS: actual flight path uses exposure-time height, closer reacquisition updates trust, loss/duplicates preserve estimate, missing history cannot activate");
}
static void ground_range_packet(FlightApp *a,uint32_t sample_ms,uint16_t cm)
{
  uint8_t p[39]={0};mav_put_u32(p,sample_ms);
  mav_put_u16(p+4,2);mav_put_u16(p+6,1000);mav_put_u16(p+8,cm);
  p[11]=1;p[12]=25;p[38]=100;
  receive_mav(a,132,p,sizeof(p));
}
static void target_height_pose_invariance(void)
{
  /* One stationary world target, at two ranges and changing attitude.
     Independent Euler matrix synthesizes the camera's body-FRD vector;
     target AGL must remain 1.3m, including at a nonzero yaw/roll/pitch. */
  for(int roll=-20;roll<=20;roll+=20) for(int pitch=-25;pitch<=25;pitch+=25)
    for(int yaw=-90;yaw<=90;yaw+=90) for(int distance=2;distance<=4;distance+=2) {
      FlightApp a;camera_waypoint_fixture(&a);
      a.roll=roll*PI/180;a.pitch=pitch*PI/180;a.bench_yaw=yaw*PI/180;
      float cr=cosf(a.roll),sr=sinf(a.roll),cp=cosf(a.pitch),sp=sinf(a.pitch);
      float cy=cosf(a.bench_yaw),sy=sinf(a.bench_yaw);
      float mat[3][3]={{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
        {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}};
      float world[3]={(float)distance,.2f,-.3f},frd[3]={0};
      for(unsigned j=0;j<3;++j) for(unsigned k=0;k<3;++k) frd[j]+=mat[k][j]*world[k];
      char line[180];snprintf(line,sizeof(line),"XYZ,1,110610000000,1,FRD,%.8f,%.8f,%.8f",
          (double)frd[0],(double)frd[1],(double)frd[2]);
      camera_line(line,0);camera_tick(&a);
      assert(a.vision_control_active && !a.terminal);
      near(a.target_height_agl,1.3f);near(a.vision_vertical_delta_down,-.3f);
      near(a.approach.target[0],a.x+distance);near(a.approach.target[1],a.y+.2f);
      near(a.vision_image_height_agl,1);
      float norm=0;for(unsigned k=0;k<4;++k) norm+=a.vision_image_q[k]*a.vision_image_q[k];
      near(norm,1);
    }
  puts("PASS: fixed target height invariant over 54 body attitudes/ranges, full image-time rotation and no duplicate camera translation");
}
static void common_ground_height_regression(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  memset(&a.ground_height,0,sizeof(a.ground_height));
  g_nav_fusion.attitude_count=g_nav_fusion.position_count=0;
  float rpy[3]={0},rate[3]={0},p[3]={a.x,a.y,a.z},v[3]={0};
  tick=10850;a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=tick;
  g_nav_fusion.px4_clock.last_good_ns=NS(tick);
  ground_range_packet(&a,15800,100);flight_tick(&a,tick,capture);
  assert(a.range_pending && !a.ground_height.count && !a.height_ready);
  assert(a.ground_height.status==GROUND_HEIGHT_NO_ATTITUDE);
  tick=10900;a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=tick;
  g_nav_fusion.px4_clock.last_good_ns=NS(tick);
  nav_attitude(15800,rpy,rate,NS(tick));nav_position(15800,p,v,NS(tick));
  flight_tick(&a,tick,capture); /* delayed attitude unlocks queued range */
  assert(a.ground_height.accepted==1 && !a.height_ready && !a.terminal);
  /* Range was sampled at 30deg, delivered 100ms later at 60deg. */
  tick=11000;a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=tick;
  rpy[1]=PI/6;nav_attitude(15900,rpy,rate,NS(tick));nav_position(15900,p,v,NS(tick));
  rpy[1]=PI/4;nav_attitude(15950,rpy,rate,NS(tick));
  a.pitch=rpy[1]=PI/3;nav_attitude(16000,rpy,rate,NS(tick));nav_position(16000,p,v,NS(tick));
  ground_range_packet(&a,15900,115);flight_tick(&a,tick,capture);
  assert(a.height_ready && a.ground_height.accepted==2 && !a.terminal);
  assert(fabsf(a.height_agl-1)<.01f); /* current-attitude compensation would be 0.575m */
  near(a.ground_height.raw_up,1.15f*cosf(PI/6));
  assert(fabsf(a.safety_height_error)<.01f);

  /* Exposure at 45deg, receive at 60deg. World target is 20cm above the
     body; rotate its vector BACK to FRD to model the camera packet. */
  float image_height,image_v;
  assert(flight_height_at(&a,NS(15950),&image_height,&image_v,NULL));
  float cp=cosf(PI/4),sp=sinf(PI/4);char line[180];
  snprintf(line,sizeof(line),"XYZ,1,110950000000,1,FRD,%.8f,0,%.8f",
      (double)(2*cp+.2f*sp),(double)(2*sp-.2f*cp));
  tick=11050;a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=tick;
  a.z+=.2f;p[2]=a.z;
  nav_attitude(16050,rpy,rate,NS(tick));nav_position(16050,p,v,NS(tick));
  camera_line(line,0);camera_confirmation_warmup(&a);flight_tick(&a,tick,capture);
  assert(a.vision_control_active && a.vision_track_valid && !a.terminal);
  near(a.target_height_agl,image_height+.2f);
  near(a.approach.target[2],a.home_z-a.target_height_agl);
  assert(fabsf(a.height_agl-(a.home_z-a.z))>.15f);
  /* Completed target holds translate the AGL error back to current NED Z. */
  a.approach.phase=APPROACH_DONE;tick+=50;
  a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=tick;
  flight_tick(&a,tick,capture);
  position_packet(a.home_x+a.setpoint_x,a.home_y+a.setpoint_y,
      a.z+a.height_agl-a.target_height_agl);
  flight_publish_telemetry(&a,tick,0);
  near(g_flight_telemetry.relative_up,a.height_agl);
  assert(g_flight_safety.version==2 && g_flight_safety.height_ready);
  assert(g_flight_safety.nav_log.height_frame==1);
  /* No replacement observation: retain target, pause after prediction bound. */
  float saved=a.target_height_agl;tick=11200;
  a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=a.range_ms=tick;
  flight_tick(&a,tick,capture);
  assert(!a.height_ready && a.safety_wait==11 && !a.terminal);
  assert(mav_get_u16(sent_target.payload+48)==0x05c7);
  near(a.target_height_agl,saved);
  for(unsigned k=16;k<=44;k+=4) near(mav_get_float(sent_target.payload+k),0);
  tick+=1600;a.heartbeat_ms=a.position_ms=a.attitude_ms=a.estimator_ms=a.range_ms=tick;
  flight_tick(&a,tick,capture);assert(a.safety_fault==FLIGHT_FAULT_RANGE_LOST);
  uint8_t bad[39]={0};mav_put_u32(bad,17000);mav_put_u16(bad+4,2);
  mav_put_u16(bad+6,1000);mav_put_u16(bad+8,100);bad[11]=1;bad[12]=25;bad[38]=1;
  receive_mav(&a,132,bad,sizeof(bad));assert(!a.range_valid && !a.range_pending);
  near(a.vision_vertical_delta_down,-.2f);
  puts("PASS: sample-time range and exposure-time target compensation, PX4 Z drift isolation, NED conversion and stale-height pause/timeout");
}
static void persistent_target(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  camera_line("XYZ,1,110610000000,1,FRD,10,0,0",0);
  camera_tick(&a);
  float goal=a.approach.target[0],previous=a.approach.velocity[0];
  for(unsigned i=0;i<40;++i) {
    tick+=50;refresh_flight(&a);
    camera_line("XYZ,2,110620000000,0,FRD,nan,nan,nan",0);
    camera_tick(&a);
    assert(a.vision_track_valid && !a.terminal);
    goal_packet(&a,goal,a.y,a.z);
    assert(a.approach.velocity[0]+.0001f>=previous);
    previous=a.approach.velocity[0];
  }
  near(a.approach.velocity[0],1.0f); /* never falls back to .18 */
  tick+=120000;refresh_flight(&a);camera_tick(&a);
  assert(!nav_clock_valid(&g_nav_fusion.camera_clock,NS(tick)));
  goal_packet(&a,goal,a.y,a.z);near(a.approach.velocity[0],1);
  /* Pure stale-data acceptance cannot move the latched target. */
  camera_line("XYZ,3,110610000000,1,FRD,50,0,0",0);
  tick+=50;refresh_flight(&a);camera_tick(&a);
  goal_packet(&a,goal,a.y,a.z);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.version==13);
  assert(g_flight_safety.nav_log.approach_phase==APPROACH_FLYING);
  assert(abs(g_flight_safety.nav_log.target_n_mm-(int)(goal*1000))<=1);
  assert(g_flight_safety.nav_log.command_ned_mm_s[0]==1000);
  puts("PASS: invalid/stale observations and 120-second camera loss retain target and 1 m/s cruise");
}
static void independent_yaw_lateral_regression(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  /* Large image error steers yaw, while straight-ahead XYZ still uses the
     existing 1 m/s forward plan (no image-error forward stop is introduced). */
  for(unsigned i=0;i<30;++i) {
    char line[150];
    snprintf(line,sizeof(line),"XYZ,%u,%llu,1,FRD,5,0,0,0.8,0,5",i+1,
        (unsigned long long)NS(100000u+tick-40u));
    g_nav_fusion.camera_clock.last_good_ns=NS(tick);
    camera_line(line,0);camera_tick(&a);
    goal_packet(&a,a.x+5,a.y,a.z);
    assert(a.yaw_active && mav_get_float(sent_target.payload+44)>0);
    assert(mav_get_float(sent_target.payload+44)<=.785399f);
    if(i!=29) { tick+=50;refresh_flight(&a); }
  }
  near(a.approach.velocity[0],1);near(a.vision_raw_y,0);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.yaw_rate_mrad_s>0);
  /* Opposite image error changes yaw without changing the XYZ world goal. */
  float target[3];memcpy(target,a.approach.target,sizeof(target));
  for(unsigned i=0;i<25;++i) {
    tick+=50;refresh_flight(&a);char line[150];
    snprintf(line,sizeof(line),"XYZ,%u,%llu,1,FRD,5,0,0,-0.8,0,5",i+31,
        (unsigned long long)NS(100000u+tick-40u));
    g_nav_fusion.camera_clock.last_good_ns=NS(tick);
    camera_line(line,0);camera_tick(&a);
  }
  assert(a.yaw_active && mav_get_float(sent_target.payload+44)<0);
  for(unsigned k=0;k<3;++k) near(a.approach.target[k],target[k]);
  /* A fresh centered image does not cancel lateral drift correction. */
  a.vy=-.4f;
  for(unsigned i=0;i<30;++i) {
    tick+=50;refresh_flight(&a);char line[150];
    snprintf(line,sizeof(line),"XYZ,%u,%llu,1,FRD,5,0.4,0,0,0,5",i+56,
        (unsigned long long)NS(100000u+tick-40u));
    g_nav_fusion.camera_clock.last_good_ns=NS(tick);
    camera_line(line,0);camera_tick(&a);
  }
  near(mav_get_float(sent_target.payload+44),0);
  assert(a.approach.velocity[1]>.7f && a.yaw_active);
  near(a.approach.reference[0],1);near(a.approach.reference[1],0);
  near(a.vision_raw_y,.4f);goal_packet(&a,a.x+5,a.y+.4f,a.z);
  /* Expired or invalid images stop image yaw only, preserving the target. */
  char line[150];tick+=50;refresh_flight(&a);
  snprintf(line,sizeof(line),"XYZ,86,%llu,1,FRD,5,0.4,0,0.4,0,5",
      (unsigned long long)NS(100000u+tick-40u));
  camera_line(line,0);camera_tick(&a);
  assert(a.yaw_active && mav_get_float(sent_target.payload+44)>0);
  tick+=400;refresh_flight(&a);camera_tick(&a);
  assert(!a.yaw_active);near(mav_get_float(sent_target.payload+44),0);
  goal_packet(&a,a.x+5,a.y+.4f,a.z);
  tick+=50;refresh_flight(&a);
  snprintf(line,sizeof(line),"XYZ,87,%llu,1,FRD,5,0.4,0,0.4,0,5",
      (unsigned long long)NS(100000u+tick-40u));
  camera_line(line,0);camera_tick(&a);
  assert(a.yaw_active && mav_get_float(sent_target.payload+44)>0);
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,90,100000000000,0,FRD,nan,nan,nan",0);
  camera_tick(&a);assert(!a.yaw_active);
  goal_packet(&a,a.x+5,a.y+.4f,a.z);
  /* Legacy XYZ without image fields must never be interpreted as a valid aim. */
  camera_waypoint_fixture(&a);
  camera_line("XYZ,1,110610000000,1,FRD,5,0.4,0",0);
  camera_tick(&a);assert(!a.yaw_active);
  near(mav_get_float(sent_target.payload+44),0);
  /* Existing protection holds still override yaw along with translation. */
  camera_waypoint_fixture(&a);
  camera_line("XYZ,1,110610000000,1,FRD,5,0,0,0.4,0,5",0);
  camera_tick(&a);assert(a.yaw_active);
  tick+=50;refresh_flight(&a);a.estimator_flags=0;
  camera_tick(&a);position_packet(a.x,a.y,a.z);
  assert(!a.yaw_active);near(a.vision_command.yaw_rate,0);
  /* Existing target-plane braking likewise does not continue image yaw. */
  camera_waypoint_fixture(&a);
  camera_line("XYZ,1,110610000000,1,FRD,5,0,0,0.4,0,5",0);
  camera_tick(&a);assert(a.yaw_active);
  tick+=50;refresh_flight(&a);a.x+=5.1f;
  camera_tick(&a);
  assert(a.approach.phase==APPROACH_BRAKING || a.approach.phase==APPROACH_DONE);
  assert(!a.yaw_active);near(mav_get_float(sent_target.payload+44),0);
  puts("PASS: independent image yaw on MAVLink wire, unchanged forward plan, side feedback while centered, raw/world target separation and existing protection override");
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
  camera_target_at(1,tick-10,2);camera_tick(&a);
  float first=a.approach.target[0];
  a.x=first+.05f;
  a.approach.velocity[0]=1;a.approach.velocity[1]=a.approach.velocity[2]=0;
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_BRAKING);
  unsigned seq=2;
  for(unsigned i=0;i<30 && a.approach.phase==APPROACH_BRAKING;++i) {
    tick+=50;refresh_flight(&a);
    camera_target_at(seq++,tick-10,3); /* valid packets during braking are ignored */
    camera_tick(&a);near(a.approach.target[0],first);
  }
  assert(a.approach.phase==APPROACH_DONE);
  uint32_t done=tick;
  near((float)(a.vision_gate_ns/1000000LL),(float)done);
  position_packet(first,a.y,a.z);
  float hold_x=a.setpoint_x,hold_y=a.setpoint_y,hold_up=a.setpoint_up;
  near(hold_x,first-a.home_x);
  assert(fabsf(a.home_x+hold_x-a.x)>.04f); /* overshoot must not become the goal */
  /* Replaying the unconsumed valid braking frame cannot restart the pass. */
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_DONE);position_packet(first,a.y,a.z);
  camera_target_at(seq++,done-1,4); /* even a recent unconsumed image before DONE */
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_DONE);
  camera_target_at(seq++,done,4); /* same millisecond as completion is not newer */
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_DONE);
  camera_line("XYZ,500,100000000000,0,FRD,nan,nan,nan",0);
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_DONE);
  near(a.setpoint_x,hold_x);near(a.setpoint_y,hold_y);near(a.setpoint_up,hold_up);
  a.x+=.1f; /* aircraft drifts while no fresh target arrives */
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_DONE);
  position_packet(first,a.y,a.z);near(a.approach.target[0],first);
  flight_publish_telemetry(&a,tick,0);
  near(g_flight_telemetry.setpoint_x,first-a.home_x);
  assert(abs(g_flight_safety.nav_log.target_n_mm-(int)(first*1000))<=1);
  /* Reproduce the log's phase=3 + valid target at about 1.52m: now it moves. */
  tick+=50;refresh_flight(&a);camera_target_at(seq++,tick-10,1.522f);
  camera_tick(&a);
  uint32_t accepted_image=tick-10;
  assert(a.height_align_phase==2); /* every round establishes its own base */
  for(unsigned i=0;i<8;++i) { tick+=50;refresh_flight(&a);camera_tick(&a); }
  assert(a.approach.phase==APPROACH_FLYING && a.vision_track_valid);
  float second=a.x+1.522f;
  goal_packet(&a,second,a.y,a.z);assert(mav_get_float(sent_target.payload+16)>0);
  /* The same image, with a larger sender sequence, cannot move the new goal. */
  tick+=50;refresh_flight(&a);camera_target_at(seq++,accepted_image,8);
  camera_tick(&a);goal_packet(&a,second,a.y,a.z);
  camera_line("XYZ,501,100000000001,0,FRD,nan,nan,nan",0);
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_FLYING);goal_packet(&a,second,a.y,a.z);
  tick+=400;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.phase==APPROACH_FLYING);goal_packet(&a,second,a.y,a.z);
  assert(a.approach.velocity[0]>0);
  float saved_raw=a.vision_raw_x;
  /* A new frame on the crossing tick may be rejected by the braking state.
     Neither its raw coordinates nor its world goal may replace accepted data. */
  a.x=second+.05f;
  tick+=50;refresh_flight(&a);camera_target_at(seq++,tick-10,5);
  camera_tick(&a);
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
  a.approach.height_plan.reference_down=-.969f;
  a.approach.height_plan.required_accel_min=-2.5f;
  a.approach.height_plan.required_accel_max=1.75f;
  a.approach.height_plan.command_accel=-.75f;
  a.approach.height_plan.required_jerk=250;
  a.approach.height_plan.predicted_arrival_error=-.085f;
  a.control_period_ms=20;a.control_step_ms=21;
  a.height_agl=1;
  a.takeoff_profile=(TakeoffProfile){.height=1.125f,.velocity=.1f,.accel=.2f,
      .active=1,.flags=TAKEOFF_PROFILE_BRAKE};
  flight_publish_telemetry(&a,tick,0x40000004u);
  NavLogSnapshot snapshot=g_flight_safety.nav_log;
  assert(!(g_flight_safety_seq&1u) && snapshot.version==13 && snapshot.snapshot_ms==tick);
  assert(snapshot.local_now_ns==NS(10700));
  assert(snapshot.diag.px4_requests==12 && snapshot.camera_accepted==18);
  assert(snapshot.attempt.image_px4_ns==NS(15610));
  assert(snapshot.latest_attitude_ns==NS(15620) && snapshot.latest_position_ns==NS(15620));
  assert(snapshot.px4.request_ns==NS(10400) && snapshot.px4.echo_ns==NS(10400));
  assert(snapshot.px4.reply_local_ns==NS(10404) && snapshot.px4.last_rtt_ns==NS(4));
  char row[4096];const char *columns=nav_log_columns();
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
  value=csv_field(columns,row,"maxicam_height_path_d_mm");
  assert(!strncmp(value,"-969,",5));
  value=csv_field(columns,row,"maxicam_height_accel_min_mm_s2");
  assert(!strncmp(value,"-2500,",6));
  value=csv_field(columns,row,"maxicam_height_accel_max_mm_s2");
  assert(!strncmp(value,"1750,",5));
  value=csv_field(columns,row,"maxicam_height_command_d_mm_s2");
  assert(!strncmp(value,"-750,",5));
  value=csv_field(columns,row,"takeoff_profile_active");assert(!strncmp(value,"1,",2));
  value=csv_field(columns,row,"takeoff_reference_lead_mm");assert(!strncmp(value,"125,",4));
  value=csv_field(columns,row,"takeoff_reference_aup_mm_s2");assert(!strncmp(value,"200,",4));
  value=csv_field(columns,row,"control_period_ms");assert(!strncmp(value,"20,",3));
  value=csv_field(columns,row,"control_step_ms");assert(!strncmp(value,"21,",3));
  value=csv_field(columns,row,"maxicam_height_required_mm_s3");assert(!strncmp(value,"250000,",7));
  value=csv_field(columns,row,"maxicam_height_predicted_arrival_error_mm");assert(!strncmp(value,"-85,",4));
  snapshot.px4.last_offset_ns=INT64_MIN;snapshot.camera.last_offset_ns=INT64_MAX;
  snapshot.attempt.camera_image_ns=9007199254740993ULL;
  len=nav_log_csv(row,sizeof(row),&snapshot);assert(len>0);
  assert(strstr(row,"-9223372036854775808,") && strstr(row,"9223372036854775807,"));
  assert(strstr(row,"9007199254740993,"));
  unsigned header_count=0,row_count=0;
  for(const char *p=columns;*p;++p) header_count+=*p==',';
  for(const char *p=row;*p;++p) row_count+=*p==',';
  assert(header_count==176 && row_count==header_count);
  char small[18];memset(small,'Z',sizeof(small));
  assert(nav_log_csv(small+1,16,&snapshot)==-1 && small[0]=='Z' && small[17]=='Z');
  assert(nav_log_csv(small,0,&snapshot)==-1);
  memset(&snapshot,0xff,sizeof(snapshot));
  snapshot.px4.last_offset_ns=INT64_MIN;snapshot.camera.last_offset_ns=INT64_MIN;
  assert(nav_log_csv(row,sizeof(row),&snapshot)>0);
  a.approach.height_plan.reference_velocity=-1e20f;
  a.approach.height_plan.required_accel_max=1e20f;
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.height_reference_d_mm_s < -2000000000);
  assert(g_flight_safety.nav_log.height_accel_max_mm_s2 > 2000000000);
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
  fixture_ground_range=0;
  tick=10000;flight_init(a);vision_uart_rx_init();setup();tick=10650;
  a->target_sysid=a->target_compid=1;
  a->armed=a->offboard=a->ever_disarmed=a->home_valid=a->origin_frozen=1;
  a->z=-1;a->setpoint_up=1;
  a->heartbeat_ms=tick-2000;
  a->position_ms=a->attitude_ms=a->estimator_ms=a->range_ms=tick;
  a->estimator_flags=46;a->range_valid=a->safety_reference_valid=1;
  a->range_m=1;a->last_tx_ms=tick-50;
  refresh_flight(a);a->heartbeat_ms=tick-2000;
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
    refresh_flight(&a);a.heartbeat_ms=tick-2000;
    sent_target=(MavMessage){0};flight_tick(&a,tick,capture);
    assert(!a.terminal && !a.landing && !a.safety_fault);
    assert(sent_target.msgid==84); /* Waiting must keep Offboard alive. */
  }
  a.heartbeat_ms=tick;tick+=50;
  refresh_flight(&a);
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
  fixture_ground_range=1;
  a->vision_route_complete=a->vision_gate_seen=0;
  a->takeoff_pending=taking_off;a->takeoff_started_ms=tick;
  a->safety_ground_range=.02f;a->ground_range_valid=0;
  a->safety_reference_z=a->home_z;
}
static void height_step(FlightApp *a,uint32_t dt,float range_up,float local_up)
{
  tick+=dt;a->range_m=.02f+range_up;
  a->z=a->home_z-local_up;refresh_with_height(a,a->range_m);
  flight_tick(a,tick,capture);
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
static void configurable_tilt_regression(void)
{
  FlightConfig saved=g_flight_config;
  const float cases[][4]={
    {25,0,24.9f,0}, {25,0,25.1f,1}, {40,0,30,0}, {40,0,41,1},
    {40,30,30,1}, /* each axis below 40deg, combined tilt exceeds it */
    {40,-30,0,0}, {25,-30,0,1}, {80,0,70,0}
  };
  for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);++i) {
    g_flight_config.safety_tilt_limit_deg=cases[i][0];
    FlightApp a;height_fixture(&a,0);
    a.roll=cases[i][1]*PI/180;a.pitch=cases[i][2]*PI/180;
    a.range_m=1.02f/(cosf(a.roll)*cosf(a.pitch));
    a.z=a.home_z-1;
    tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
    assert(a.safety_fault==(cases[i][3] ? FLIGHT_FAULT_ATTITUDE_LOST : 0));
  }
  /* Raising the angle limit does not disable stale-attitude protection. */
  g_flight_config.safety_tilt_limit_deg=80;
  FlightApp a;height_fixture(&a,0);
  tick+=600;a.heartbeat_ms=a.position_ms=a.range_ms=a.estimator_ms=tick;
  flight_tick(&a,tick,capture);
  assert(a.safety_fault==FLIGHT_FAULT_ATTITUDE_LOST);
  g_flight_config=saved;
  puts("PASS: Web-configurable degree threshold, combined tilt, both signs and independent attitude timeout");
}
static void separate_vertical_speed_regression(void)
{
  FlightConfig saved=g_flight_config;
  float vision_commands[3]={0};
  /* Same camera approach, varying only one stage's limit at a time. */
  const float limits[][2]={{.2f,.8f},{1.5f,.8f},{1.5f,.2f}};
  for(unsigned i=0;i<3;++i) {
    g_flight_config.climb_rate_m_s=limits[i][0];
    g_flight_config.vision_climb_rate_m_s=limits[i][1];
    FlightApp a;camera_waypoint_fixture(&a);
    camera_line("XYZ,1,110610000000,1,FRD,1,0,-1",0);
    camera_tick(&a);
    for(unsigned j=0;j<12;++j) {
      assert(a.vision_control_active && a.approach.phase==APPROACH_FLYING);
      assert(fabsf(a.approach.velocity[2])<=limits[i][1]+.00001f);
      tick+=50;refresh_flight(&a);camera_tick(&a);
    }
    vision_commands[i]=a.approach.velocity[2];
  }
  near(vision_commands[0],vision_commands[1]); /* cruise limit has no effect */
  assert(fabsf(vision_commands[0])>.05f && fabsf(vision_commands[0])<=.30001f && fabsf(vision_commands[2])<=.20001f);
  /* Ordinary waypoint climb uses ONLY the ordinary limit, even if the
     camera limit is much higher. This path also covers initial takeoff. */
  g_flight_config.climb_rate_m_s=.2f;
  g_flight_config.vision_climb_rate_m_s=2;
  g_flight_config.target_up_m=3;
  FlightApp a;camera_waypoint_fixture(&a);
  a.vision_route_complete=a.vision_gate_seen=0;
  for(unsigned i=0;i<12;++i) {
    tick+=50;refresh_flight(&a);flight_tick(&a,tick,capture);
    assert(!a.vision_control_active);
    assert(fabsf(a.setpoint_vup)<=.20001f);
  }
  assert(a.setpoint_vup>.19f);
  g_flight_config=saved;
  puts("PASS: independent camera/waypoint vertical speed limits in actual flight state machine");
}
static void smooth_takeoff_integration(void)
{
  FlightConfig saved=g_flight_config;float baseline[60];
  for(unsigned mode=0;mode<2;++mode) {
    /* Shared approach acceleration 40/100 and the confirmation switch must
       not change the independently bounded initial takeoff trajectory. */
    g_flight_config.climb_accel_m_s2=mode?100:40;
    g_flight_config.takeoff_confirmation_enabled=mode;
    g_flight_config.target_up_m=1;g_flight_config.hover_ms=500;
    FlightApp a;camera_waypoint_fixture(&a);
    a.ground_height=(GroundHeight){0};a.vision_route_complete=a.vision_gate_seen=0;
    a.armed=a.origin_frozen=0;a.z=a.home_z-.02f;a.range_m=.02f;
    a.safety_ground_range=.02f;a.safety_reference_z=a.z;
    refresh_with_height(&a,.02f);flight_tick(&a,tick,capture);
    tick+=50;a.armed=1;a.landed_state=1;a.landed_state_ms=tick;
    refresh_with_height(&a,.02f);flight_tick(&a,tick,capture);
    assert(a.takeoff_profile.active);
    assert(a.setpoint_vup<.002f && fabsf(a.setpoint_aup)<=.05001f);
    assert(fabsf(mav_get_float(sent_target.payload+36))<=.05001f);
    float raw_origin=a.z,h=.02f,v=0,old_a=a.setpoint_aup;
    unsigned i;
    for(i=0;i<400 && (a.takeoff_profile.active || a.takeoff_pending);++i) {
      tick+=50;a.z=raw_origin-(h-.02f);a.vz=-v;a.range_m=h;
      a.landed_state=h>.1f?2:1;a.landed_state_ms=tick;
      refresh_with_height(&a,h);flight_tick(&a,tick,capture);
      assert(!a.terminal && !a.landing && !a.vision_control_active);
      assert(a.setpoint_up<=1.00001f);
      assert(fabsf(a.setpoint_aup)<=.50001f);
      assert(fabsf(a.setpoint_aup-old_a)<=.05001f);old_a=a.setpoint_aup;
      if(a.takeoff_profile.active) assert(!a.vision_route_complete);
      if(i<60) {
        if(i==29) assert(a.setpoint_up>.17f && a.setpoint_vup>.15f);
        if(!mode) baseline[i]=a.setpoint_up;else near(a.setpoint_up,baseline[i]);
      } else {
        float command=a.setpoint_vup+1.5f*(a.setpoint_up-h)+.15f*a.setpoint_aup;
        command=fmaxf(-.6f,fminf(.6f,command));
        float f=1-expf(-.05f/.15f),old_v=v;v+=(command-v)*f;
        h+=command*.05f+(old_v-command)*.15f*f;
      }
    }
    assert(i<400 && !a.takeoff_profile.active && !a.takeoff_pending);
    assert(fabsf(h-1)<.03f);near(a.setpoint_up,1);
    flight_publish_telemetry(&a,tick,0);
    assert(!g_flight_safety.nav_log.takeoff_profile_active);
  }
  g_flight_config=saved;
  puts("PASS: actual arm transition uses independent smooth takeoff, wire acceleration bounded, grounded reference progresses without lead cap, confirmation switch and clean handoff");
}
static void adaptive_period_integration(void)
{
  const float distances[]={6,4,2,.5f};
  const uint32_t periods[]={50,35,20,20};
  for(unsigned k=0;k<4;++k) {
    FlightApp a;camera_waypoint_fixture(&a);
    float p[3]={a.x,a.y,2},goal[3]={a.x+distances[k],a.y,2},v[3]={0};
    assert(vision_approach_target(&a.approach,p,goal,v));
    a.vision_control_active=a.vision_track_valid=1;
    a.last_tx_ms=tick;uint32_t start=tick,count=0;
    for(unsigned i=1;i<=200;++i) {
      tick=start+i;refresh_flight(&a);
      uint32_t before=a.last_tx_ms;
      flight_tick(&a,tick,capture);
      assert(!a.terminal && a.control_period_ms==periods[k]);
      if(a.last_tx_ms!=before) {
        ++count;
        assert(a.last_tx_ms-before==periods[k]);
        assert(a.control_step_ms==periods[k]);
        assert(mav_get_u16(sent_target.payload+48)==0x05c7);
      }
    }
    assert(count==200/periods[k]);
    /* No new camera frames: the saved target still drives the faster loop. */
    near(a.approach.target[0],goal[0]);
    a.approach.phase=APPROACH_DONE;
    tick++;refresh_flight(&a);flight_tick(&a,tick,capture);
    assert(a.control_period_ms==a.config.setpoint_period_ms);
  }
  puts("PASS: real flight scheduler shortens 50/35/20ms with distance, continues without new images and restores ordinary period");
}
static void measured_height_motion_regression(void)
{
  FlightApp a;camera_waypoint_fixture(&a);
  g_nav_fusion.position_count=g_nav_fusion.position_head=0;
  a.ground_height=(GroundHeight){0};
  float q[4]={1,0,0,0},p[3]={0},v[3]={0};
  assert(ground_height_observe(&a.ground_height,NS(15600),.6f,q,2));
  const unsigned times[]={15600,15620,15650,15680,15700};
  const float velocities[]={0,.4f,1,.4f,0};
  for(unsigned i=0;i<5;++i) {
    v[2]=-velocities[i];nav_position(times[i],p,v,NS(10700));
  }
  float up,vup;int64_t anchor;
  assert(flight_height_at(&a,NS(15650),&up,&vup,&anchor));
  near(up,.625f);near(vup,1);assert(anchor==NS(15600));
  assert(flight_height_at(&a,NS(15700),&up,&vup,&anchor));
  near(up,.65f);near(vup,0); /* integrate each pair, not last velocity * age */
  assert(flight_height_at(&a,NS(15630),&up,&vup,&anchor));
  near(up,.609f);near(vup,.6f); /* partial segments at the exposure time */
  assert(!flight_height_at(&a,NS(15599),&up,&vup,NULL));
  assert(!flight_height_at(&a,NS(15761),&up,&vup,NULL)); /* missing speed tail */
  /* A later range resets the anchor without changing a past exposure. */
  assert(ground_height_observe(&a.ground_height,NS(15700),.66f,q,2));
  assert(flight_height_at(&a,NS(15700),&up,&vup,&anchor));
  near(up,.66f);assert(anchor==NS(15700));
  assert(flight_height_at(&a,NS(15650),&up,&vup,&anchor));near(up,.625f);
  /* Missing intermediate speed samples cannot be bridged as valid data. */
  g_nav_fusion.position_count=g_nav_fusion.position_head=0;
  nav_position(15600,p,v,NS(10800));nav_position(15800,p,v,NS(10800));
  float delta;assert(!nav_vertical_motion(NS(15600),NS(15800),&delta,&vup));
  /* History wrap preserves chronological integration and rejects evicted time. */
  for(unsigned i=0;i<200;++i) {
    g_nav_fusion.px4_clock.last_good_ns=NS(10800+i*20);
    v[2]=-.2f;nav_position(15820+i*20,p,v,NS(10820+i*20));
  }
  assert(nav_vertical_motion(NS(19600),NS(19800),&delta,&vup));
  near(delta,.04f);near(vup,.2f);
  assert(!nav_vertical_motion(NS(15600),NS(15800),&delta,&vup));
  puts("PASS: measured NED vz trapezoids, partial exposure segments, current-time separation, range resets, velocity gaps and ring wrap");
}

static void stationary_height_alignment_regression(void)
{
  FlightConfig saved=g_flight_config;
  g_flight_config.target_x_m=1.2f;g_flight_config.target_y_m=2;
  g_flight_config.target_up_m=1;g_flight_config.extra_count=0;
  g_flight_config.waypoint_actions[0]=FLIGHT_ACTION_HOLD;
  g_flight_config.vision_climb_rate_m_s=.8f;g_flight_config.climb_accel_m_s2=2;
  FlightApp a;camera_waypoint_fixture(&a);
  a.height_align_phase=0;a.vision_gate_seen=0;
  a.vx=.2f;a.setpoint_vx=.2f;
  camera_line("XYZ,1,110610000000,1,FRD,2,0,-.2",0);
  camera_tick(&a); /* opening the gate discards the pre-completion frame */
  assert(a.height_align_phase==1 && !a.vision_control_active);
  near(a.setpoint_x,1.2f);near(a.setpoint_y,2);near(a.setpoint_up,1);
  assert(a.setpoint_vx<.2f && a.setpoint_vx>=.1499f);
  assert(mav_get_u16(sent_target.payload+48)==0x0dc4);
  near(mav_get_float(sent_target.payload+4),a.home_x+1.2f);
  near(mav_get_float(sent_target.payload+8),a.home_y+2);
  tick+=50;a.vx=0;refresh_flight(&a);
  camera_line("XYZ,2,110690000000,1,FRD,2,0,.399",0);camera_tick(&a);
  assert(a.height_align_phase==2 && !a.vision_control_active);
  near(a.target_height_agl,.601f);
  float old_reference=a.setpoint_up,old_command=a.setpoint_vup;
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,3,110740000000,1,FRD,2,0,-.006",0);camera_tick(&a);
  near(a.target_height_agl,1.006f); /* UNSYNC_00016 endpoint regression */
  near(a.approach.height.down,a.home_z-1.006f);
  assert(a.approach.height.samples==2 && a.approach.height.gain==1);
  assert(fabsf(a.setpoint_up-old_reference)<=.8f*.05f+.0001f);
  assert(fabsf(a.setpoint_vup-old_command)<=2*.05f+.0001f);
  near(a.setpoint_x,1.2f);near(a.setpoint_y,2);
  /* Reference/height at the endpoint is insufficient while actual vz=1.26. */
  for(unsigned i=0;i<10;++i) {
    tick+=50;a.vz=-1.26f;refresh_flight(&a);camera_tick(&a);
    assert(a.height_align_phase==2 && !a.vision_control_active);
    assert(!a.height_align_stability.active);
  }
  camera_line("XYZ,4,111250000000,0,FRD,nan,nan,nan",0);
  a.vz=0;
  for(unsigned i=0;i<6;++i) {
    tick+=50;refresh_flight(&a);camera_tick(&a);
    assert(a.height_align_phase==2 && !a.vision_control_active);
  }
  /* Invalid feedback breaks the stable window and cannot release motion. */
  tick+=50;refresh_flight(&a);a.estimator_flags=0;camera_tick(&a);
  assert(!a.height_align_stability.active && a.height_align_phase==2);
  a.estimator_flags=46;
  for(unsigned i=0;i<6;++i) {
    tick+=50;refresh_flight(&a);camera_tick(&a);
    assert(a.height_align_phase==2 && !a.vision_control_active);
  }
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.height_align_phase==3 && a.vision_control_active);
  assert(a.approach.phase==APPROACH_FLYING);
  float goal[3];memcpy(goal,a.approach.target,sizeof(goal));
  near(a.target_height_agl,1.006f);
  tick+=50;refresh_flight(&a);camera_tick(&a);
  assert(a.approach.velocity[0]>0);goal_packet(&a,goal[0],goal[1],goal[2]);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.height_align_phase==3);
  assert(g_flight_safety.nav_log.height_visual_agl_mm>=1005);
  assert(g_flight_safety.nav_log.height_image_px4_ns/1000000LL==15740);
  assert(g_flight_safety.nav_log.height_control_px4_ns==NS(tick+5000));
  assert(g_flight_safety.nav_log.height_feedback_px4_ns==NS(tick+5000));
  g_flight_config=saved;
  puts("PASS: final XY hold, bounded residual braking, pre-gate discard, .601->1.006m three-frame confirmation, 1.26m/s inhibits release, bad feedback resets and 300ms stability releases last goal without an image");
}

static void alignment_parameter_update_regression(void)
{
  FlightConfig saved=g_flight_config;uint32_t seq=g_flight_config_seq;
  FlightApp a;camera_waypoint_fixture(&a);flight_height_align_begin(&a);
  a.height_align_phase=2;a.approach.height.samples=1;a.target_height_agl=1.08f;
  a.approach.height.down=a.home_z-a.target_height_agl;
  a.height_align_stability=(VisionHeightStability){.since_ms=tick-200,.last_ms=tick,.active=1};
  float reference=a.approach.height_plan.reference_down;
  g_flight_config.vision_height_tolerance_m=.1f;
  g_flight_config.vision_height_stable_speed_m_s=.2f;
  g_flight_config.vision_height_stable_ms=750;
  g_flight_config_seq=seq+2;
  flight_config_load(&a);
  near(a.config.vision_height_tolerance_m,.1f);
  near(a.config.vision_height_stable_speed_m_s,.2f);
  assert(!a.height_align_stability.active && a.height_align_phase==2 && a.vision_route_complete);
  near(a.approach.height_plan.reference_down,reference);
  /* Changed values reach the real alignment stage, not just the Web form. */
  for(unsigned i=0;i<6;++i) {
    flight_height_align_step(&a,tick,.05f);tick+=50;
    assert(a.height_align_phase==2);
  }
  /* A duration-only update also restarts the window without resetting the
     route/reference. The old fixed 300ms must not release this stage. */
  reference=a.approach.height_plan.reference_down;
  g_flight_config.vision_height_stable_ms=500;g_flight_config_seq+=2;
  flight_config_load(&a);
  assert(!a.height_align_stability.active && a.height_align_phase==2);
  near(a.approach.height_plan.reference_down,reference);
  for(unsigned i=0;i<10;++i) {
    flight_height_align_step(&a,tick,.05f);
    assert(a.height_align_phase==2);
    if(i==8) {
      flight_publish_telemetry(&a,tick,0);
      assert(g_flight_safety.nav_log.height_align_stable_ms==400);
    }
    tick+=50;
  }
  flight_height_align_step(&a,tick,.05f);
  assert(a.height_align_phase==3 && a.vision_control_active);
  g_flight_config=saved;g_flight_config_seq=seq;
  puts("PASS: duration/threshold updates restart the configurable stability window, preserve route/reference and update completion/logging");
}

static void alignment_vertical_limits_regression(void)
{
  FlightConfig saved=g_flight_config;
  const float limits[][2]={{.15f,.3f},{.5f,.3f},{.5f,1.2f}};
  float approach_commands[3];
  for(unsigned sign=0;sign<2;++sign) for(unsigned k=0;k<3;++k) {
    g_flight_config.vision_climb_rate_m_s=6;g_flight_config.climb_accel_m_s2=40;
    g_flight_config.vision_height_align_speed_m_s=limits[k][0];
    g_flight_config.vision_height_align_accel_m_s2=limits[k][1];
    FlightApp a;camera_waypoint_fixture(&a);flight_height_align_begin(&a);
    a.height_agl=3;a.z=a.home_z-3;a.approach.height_plan.initialized=0;
    a.height_align_phase=2;a.approach.height.samples=1;
    a.target_height_agl=sign ? .2f:8;
    a.approach.target[0]=a.x+5;a.approach.target[1]=a.y;
    a.approach.target[2]=a.home_z-a.target_height_agl;
    a.approach.height.down=a.approach.target[2];
    for(unsigned i=0;i<80;++i) {
      float old=a.setpoint_vup;
      flight_height_align_step(&a,tick,.05f);
      assert(a.height_align_phase==2);
      assert(fabsf(a.setpoint_vup)<=limits[k][0]+.00001f);
      assert(fabsf(a.setpoint_vup-old)<=limits[k][1]*.05f+.00001f);
      flight_send_setpoint(&a,tick,capture,a.setpoint_x,a.setpoint_y,a.setpoint_up);
      assert(mav_get_u16(sent_target.payload+48)==0x0dc4);
      near(mav_get_float(sent_target.payload+24),-a.setpoint_vup);
      float response=1-expf(-.05f/.15f),old_velocity=a.height_vup;
      a.height_vup+=(a.setpoint_vup-a.height_vup)*response;
      a.height_agl+=a.setpoint_vup*.05f+(old_velocity-a.setpoint_vup)*.15f*response;
      a.z=a.home_z-a.height_agl;
      tick+=50;
    }
    assert(sign ? a.setpoint_vup<0:a.setpoint_vup>0);
    /* A lower hot speed cap must brake continuously from the old output. */
    a.config.vision_height_align_speed_m_s=.1f;
    a.config.vision_height_align_accel_m_s2=.2f;
    for(unsigned i=0;i<100;++i) {
      float old=a.setpoint_vup;
      flight_height_align_step(&a,tick,.05f);tick+=50;
      assert(fabsf(a.setpoint_vup-old)<=.01001f);
      float response=1-expf(-.05f/.15f),old_velocity=a.height_vup;
      a.height_vup+=(a.setpoint_vup-a.height_vup)*response;
      a.height_agl+=a.setpoint_vup*.05f+(old_velocity-a.setpoint_vup)*.15f*response;
      a.z=a.home_z-a.height_agl;
    }
    assert(fabsf(a.setpoint_vup)<=.10001f);
    /* Subsequent approach keeps using its own existing speed/acceleration,
       with identical outputs regardless of the stationary alignment limits. */
    if(!sign) {
      VisionApproach next={0};
      float p[3]={0},v[3]={0},goal[3]={5,0,-2};
      assert(vision_approach_target(&next,p,goal,v));
      for(unsigned i=0;i<20;++i)
        vision_approach_step(&next,p,v,6,6,60,a.config.vision_climb_rate_m_s,
            a.config.climb_accel_m_s2,.05f);
      approach_commands[k]=next.velocity[2];
    }
  }
  near(approach_commands[0],approach_commands[1]);
  near(approach_commands[0],approach_commands[2]);
  assert(fabsf(approach_commands[0])>.5f);
  g_flight_config=saved;
  puts("PASS: stationary vertical speed/acceleration bounds on MAVLink wire, both directions, bounded hot braking and independent subsequent approach");
}

static void guard_frame(FlightApp *a,unsigned sequence,const char *frame,float x,float y,float z)
{
  tick+=50;refresh_flight(a);char line[200];
  snprintf(line,sizeof(line),"XYZ,%u,%llu,1,%s,%.8g,%.8g,%.8g",sequence,
      (unsigned long long)NS(100000u+tick-10),frame,(double)x,(double)y,(double)z);
  camera_line(line,0);camera_tick_mode(a,0);
}
static void height_guard_integration(void)
{
  FlightConfig saved=g_flight_config;
  g_flight_config.vision_height_gate_calibrated=1;
  FlightApp a;camera_waypoint_fixture(&a);flight_height_align_begin(&a);
  /* Full flight_tick path, separate 50ms frames, no confirmation helper. */
  guard_frame(&a,1,"FRD",4,0,.45f);
  assert(a.height_align_phase==1 && !a.approach.height.samples);
  for(unsigned i=2;i<=3;++i) {
    guard_frame(&a,i,"FRD",4,0,0);
    assert(!a.approach.height.samples && a.height_align_phase==1);
  }
  guard_frame(&a,4,"FRD",4,0,0);
  assert(a.approach.height.samples==1 && a.height_align_phase==2);
  near(a.target_height_agl,1);
  for(unsigned i=0;i<8;++i) { tick+=50;refresh_flight(&a);camera_tick_mode(&a,0); }
  assert(a.height_align_phase==3 && a.vision_control_active);
  assert(a.approach.height.base_valid && a.approach.height.phase==HEIGHT_APPROACH);
  near(a.home_z-a.approach.height.base_down,1);
  float goal=a.approach.target[2],x=a.approach.target[0];
  guard_frame(&a,5,"FRD",4,0,.4f);
  assert(a.approach.height.reject_reason==REJECT_GATE_OUTLIER);
  near(a.approach.target[2],goal);near(a.approach.target[0],x);
  /* A 20cm anomaly inside the baseline band still fails consistency. */
  guard_frame(&a,6,"FRD",4,0,.2f);
  assert(a.approach.height.reject_reason==REJECT_INCONSISTENT_FRAME);
  near(a.target_height_agl,1);
  /* Enter blind zone using the last accepted world coordinate. */
  a.x=x-.65f;guard_frame(&a,7,"FRD",.65f,0,.1f);
  assert(a.approach.height.phase==TERMINAL_LOCK);
  assert(a.approach.height.reject_reason==REJECT_TERMINAL_LOCK);
  for(unsigned i=8;i<=11;++i) guard_frame(&a,i,"FRD",.65f,0,-.1f);
  near(a.approach.target[2],goal);near(a.target_height_agl,1);
  a.x=x-2;guard_frame(&a,12,"FRD",2,0,0); /* reappearance cannot unlock */
  assert(a.approach.height.phase==TERMINAL_LOCK);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.vision_height_phase==TERMINAL_LOCK);
  assert(g_flight_safety.nav_log.vision_gate_enabled);
  assert(g_flight_safety.nav_log.vision_reject_counts[REJECT_GATE_OUTLIER]==1);
  assert(g_flight_safety.nav_log.vision_pair_dt_us==10000);
  /* The first actual post-DONE frame is still unconfirmed. It must hold
     current XY immediately, rather than falling through to a zero target. */
  a.approach.phase=APPROACH_DONE;a.vision_gate_ns=nav_now_ns(tick);
  a.setpoint_vx=a.setpoint_vy=a.setpoint_vup=0;
  guard_frame(&a,13,"FRD",2,0,0);
  assert(a.height_align_phase==1 && !a.approach.height.samples);
  near(a.setpoint_x,a.x-a.home_x);near(a.setpoint_y,a.y-a.home_y);
  assert(mav_get_u16(sent_target.payload+48)==0x0dc4);
  guard_frame(&a,14,"FRD",2,0,0);guard_frame(&a,15,"FRD",2,0,0);
  assert(a.height_align_phase==2 && a.approach.height.samples==1);
  for(unsigned i=0;i<8;++i) { tick+=50;refresh_flight(&a);camera_tick_mode(&a,0); }
  assert(a.height_align_phase==3 && a.approach.height.base_valid);
  assert(a.approach.height.phase==HEIGHT_APPROACH);

  /* Same physical point through CV/raw and compensated FRD inputs. */
  for(unsigned mode=0;mode<2;++mode) {
    camera_waypoint_fixture(&a);flight_height_align_begin(&a);
    for(unsigned i=0;i<3;++i) guard_frame(&a,i+1,mode?"CV":"FRD",mode?0:4,mode?.05f:0,mode?4:0);
    assert(a.approach.height.samples==1);
    near(a.target_height_agl,1);near(a.approach.target[0],a.x+4);
    assert(a.vision_coordinate_frame==(mode?VISION_FRAME_OPENCV:VISION_FRAME_FRD));
  }
  /* Receive-latency mode operates without a camera clock estimate and must
     subtract latency once; exposure-timestamp mode does not subtract it. */
  g_flight_config.vis_time_mode=1;g_flight_config.vis_latency_ms=40;
  camera_waypoint_fixture(&a);flight_height_align_begin(&a);
  g_nav_fusion.camera_clock.samples=0;
  float rpy[3]={0},rates[3]={0};
  nav_attitude(tick+5000,rpy,rates,NS(tick));
  for(unsigned i=0;i<3;++i) guard_frame(&a,i+1,"FRD",4,0,0);
  assert(a.approach.height.samples==1 && a.vision_time_mode==1);
  assert(a.vision_image_local_ns==NS(tick-40));near(a.target_height_agl,1);
  g_flight_config=saved;
  /* Wait for an actual bracketing sample inside the 20ms delivery tail;
     reject beyond it. This exercises the production acceptance function. */
  camera_waypoint_fixture(&a);flight_height_align_begin(&a);
  float pos[3]={a.x,a.y,a.z},vel[3]={0};
  nav_attitude(15600,rpy,rates,NS(tick));nav_position(15600,pos,vel,NS(tick));
  nav_attitude(15620,rpy,rates,NS(tick));nav_position(15620,pos,vel,NS(tick));
  camera_line("XYZ,1,110630000000,1,FRD,4,0,0",0);
  assert(flight_vision_raw_ready(&a,tick));assert(!flight_vision_accept_raw(&a));
  assert(!a.vision_seen_frame_ns && !a.approach.height.rejected);
  nav_attitude(15640,rpy,rates,NS(tick));nav_position(15640,pos,vel,NS(tick));
  assert(flight_vision_raw_ready(&a,tick));assert(flight_vision_accept_raw(&a));
  assert(a.approach.height.window_count==1);
  assert(!a.approach.height.samples && a.height_align_phase==1);
  tick=10680;camera_line("XYZ,2,110665000000,1,FRD,4,0,0",0);
  assert(flight_vision_raw_ready(&a,tick));assert(!flight_vision_accept_raw(&a));
  assert(a.approach.height.reject_reason==REJECT_TIME_OUT_OF_RANGE);
  tick=10750;rates[1]=.9f;
  nav_attitude(15720,rpy,rates,NS(tick));nav_position(15720,pos,vel,NS(tick));
  camera_line("XYZ,3,110720000000,1,FRD,4,0,0",0);
  assert(flight_vision_raw_ready(&a,tick));assert(flight_vision_accept_raw(&a));
  assert(a.approach.height.reject_reason==REJECT_HIGH_PITCH_RATE);
  puts("PASS: full 50ms flight pipeline rejects initial low frame, confirms median, locks base, gates outliers, freezes terminal height, handles CV/FRD once and estimates receive-time exposure");
}

static void visual_only_range_offset_regression(void)
{
  FlightConfig saved=g_flight_config;uint32_t seq=g_flight_config_seq;
  g_flight_config.rf_tz_m=-.1f;g_flight_config.auto_arm=1;
  FlightApp a;camera_waypoint_fixture(&a);
  a.armed=0;a.home_valid=a.origin_frozen=0;
  a.vision_route_complete=a.vision_gate_seen=0;
  a.height_align_phase=0;a.safety_reference_valid=0;
  a.ground_height=(GroundHeight){0};
  a.ready_since_ms=a.stream_start_ms=tick-2000;
  float rpy[3]={0},rates[3]={0},pos[3]={a.x,a.y,a.z},vel[3]={0};
  nav_attitude(15600,rpy,rates,NS(tick));nav_position(15600,pos,vel,NS(tick));
  nav_attitude(15650,rpy,rates,NS(tick));nav_position(15650,pos,vel,NS(tick));
  /* Real DISTANCE_SENSOR ingestion at 8cm: used to become -2cm and
     return before either the Offboard prestream or the arm request. */
  ground_range_packet(&a,15650,8);flight_tick(&a,tick,capture);
  assert(a.height_ready && a.safety_reference_valid && a.safety_wait!=11);
  assert(a.arm_request_count==1 && !a.terminal);
  near(a.range_m,.08f);near(a.height_agl,.08f);
  near(a.ground_height.raw_up,.08f);near(a.safety_ground_range,.08f);
  near(a.setpoint_up,.08f);
  /* Hot visual tuning must retain the current height history/baseline. */
  GroundHeight history=a.ground_height;
  a.approach.height.window_count=2;a.approach.height.window_image_ns=1;
  g_flight_config.rf_tz_m=.1f;g_flight_config_seq=seq+2;
  flight_config_load(&a);
  assert(!memcmp(&history,&a.ground_height,sizeof(history)));
  assert(a.height_ready && a.safety_reference_valid);
  assert(!a.approach.height.window_count && !a.approach.height.window_image_ns);
  near(a.safety_ground_range,.08f);
  /* Takeoff starts from the same measured AGL for either visual offset. */
  FlightApp b=a;a.config.rf_tz_m=-.1f;
  flight_takeoff_begin(&a,tick,1);flight_takeoff_begin(&b,tick,1);
  near(a.takeoff_origin_agl,b.takeoff_origin_agl);
  near(a.takeoff_profile.height,b.takeoff_profile.height);
  near(a.setpoint_up,b.setpoint_up);

  const float offsets[]={-.1f,0,.1f};
  for(unsigned mode=0;mode<2;++mode) for(unsigned k=0;k<3;++k) {
    g_flight_config.rf_tz_m=offsets[k];
    camera_waypoint_fixture(&a);flight_height_align_begin(&a);
    for(unsigned i=0;i<3;++i)
      guard_frame(&a,i+1,mode?"CV":"FRD",mode?0:4,mode?-.15f:0,mode?4:-.2f);
    assert(a.approach.height.samples==1 && a.height_align_phase==2);
    near(a.height_agl,1);near(a.vision_image_height_agl,1);
    near(a.target_height_agl,1.2f+offsets[k]);
    near(a.approach.target[0],a.x+4);near(a.approach.target[1],a.y);
    /* Reusing/locking the confirmed goal never applies the offset twice. */
    a.approach.height.phase=TERMINAL_LOCK;
    for(unsigned i=0;i<5;++i) flight_vision_height_goal(&a,tick);
    near(a.target_height_agl,1.2f+offsets[k]);
    a.height_align_phase=3;a.approach.phase=APPROACH_DONE;a.vision_control_active=1;
    flight_send_setpoint(&a,tick,capture,a.approach.target[0]-a.home_x,
        a.approach.target[1]-a.home_y,a.target_height_agl);
    position_packet(a.x+4,a.y,a.z+a.height_agl-a.target_height_agl);
  }
  /* Exposure roll/pitch must project the visual correction; deliberately
     different current attitude must not change the observation. */
  g_flight_config.rf_tz_m=-.1f;
  camera_waypoint_fixture(&a);flight_height_align_begin(&a);
  float r=.2f,p=-.3f,cr=cosf(r),sr=sinf(r),cp=cosf(p),sp=sinf(p);
  rpy[0]=r;rpy[1]=p;
  pos[0]=a.x;pos[1]=a.y;pos[2]=a.z;
  nav_attitude(15600,rpy,rates,NS(tick));nav_position(15600,pos,vel,NS(tick));
  nav_attitude(15620,rpy,rates,NS(tick));nav_position(15620,pos,vel,NS(tick));
  a.roll=.7f;a.pitch=.6f;
  for(unsigned i=0;i<3;++i) {
    char line[180];snprintf(line,sizeof(line),"XYZ,%u,%llu,1,FRD,%.9g,%.9g,%.9g",i+1,
        (unsigned long long)(110610000000ULL+i),
        (double)(4*cp+.2f*sp),(double)(sr*(4*sp-.2f*cp)),(double)(cr*(4*sp-.2f*cp)));
    camera_line(line,0);assert(flight_vision_raw_ready(&a,tick));
    assert(flight_vision_accept_raw(&a));
    assert(a.approach.height.samples==(i==2));
  }
  near(a.height_agl,1);near(a.vision_image_height_agl,1);
  near(a.target_height_agl,1.2f-.1f*cr*cp);
  near(a.approach.target[0],a.x+4);near(a.approach.target[1],a.y);
  flight_publish_telemetry(&a,tick,0);
  assert(g_flight_safety.nav_log.target_image_height_agl_mm==1000);
  g_flight_config=saved;g_flight_config_seq=seq;
  puts("PASS: 8cm ground height with -10cm visual offset permits arm request; hot tuning preserves height, takeoff is unchanged, CV/FRD targets shift once, and exposure attitude projects the correction");
}

static void independent_targets_start(FlightApp *a)
{
  camera_waypoint_fixture(a);flight_height_align_begin(a);
  guard_frame(a,1,"FRD",4,.04f,0);
  assert(!a->approach.height.samples && a->height_align_phase==1);
  assert(!a->vision_control_active && a->approach.phase==APPROACH_IDLE);
  near(a->approach.target[0],a->x+4);near(a->approach.target[1],a->y+.04f);
  near(a->setpoint_x,a->height_align_x);near(a->setpoint_y,a->height_align_y);
  guard_frame(a,2,"FRD",4,0,0);guard_frame(a,3,"FRD",4,0,0);
  for(unsigned i=0;i<8;++i) { tick+=50;refresh_flight(a);camera_tick_mode(a,0); }
  assert(a->height_align_phase==3 && a->vision_control_active);
  assert(a->approach.height.base_valid && a->approach.height.phase==HEIGHT_APPROACH);
}

static void independent_targets_frame(FlightApp *a,unsigned sequence,float x,float y,float z,
                                      float pitch_rate,int missing_height,int cv)
{
  tick+=50;refresh_flight(a);
  float rpy[3]={0},rates[3]={0,pitch_rate,0},pos[3]={a->x,a->y,a->z},vel[3]={0};
  nav_attitude(tick+4990,rpy,rates,NS(tick));nav_position(tick+4990,pos,vel,NS(tick));
  nav_attitude(tick+5000,rpy,rates,NS(tick));nav_position(tick+5000,pos,vel,NS(tick));
  if(missing_height) {
    /* Current AGL is valid, but there is no range anchor at/before exposure. */
    a->ground_height=(GroundHeight){0};float q[4]={1,0,0,0};
    assert(ground_height_observe(&a->ground_height,NS(tick+5000),1,q,2));
  }
  char line[200];
  snprintf(line,sizeof(line),"XYZ,%u,%llu,1,%s,%.8g,%.8g,%.8g,.25,0,4",sequence,
      (unsigned long long)NS(100000u+tick-10),cv?"CV":"FRD",
      (double)(cv?y:x),(double)(cv?z+.05f:y),(double)(cv?x:z));
  camera_line(line,0);flight_tick(a,tick,capture);
}

static void independent_visual_targets_regression(void)
{
  FlightConfig saved=g_flight_config;
  g_flight_config.vision_height_gate_calibrated=1;
  /* A nonzero contact offset makes accidental replacement of locked body
     Z with the raw confirmed visual Z observable in this regression. */
  g_flight_config.hit_tz_m=.03f;
  const float cases[][5]={
    {3.9f,.04f,.2f,0,REJECT_INCONSISTENT_FRAME},
    {3.8f,.04f,.5f,0,REJECT_GATE_OUTLIER},
    {.5f,.04f,.5f,0,REJECT_DIST_OUT_OF_RANGE},
    {31,.04f,.5f,0,REJECT_DIST_OUT_OF_RANGE},
    {3.7f,.04f,0,.9f,REJECT_HIGH_PITCH_RATE},
    {3.6f,.04f,0,0,REJECT_TIME_OUT_OF_RANGE},
    {3.5f,.04f,-.2f,0,REJECT_TERMINAL_LOCK}
  };
  for(unsigned cv=0;cv<2;++cv) for(unsigned k=0;k<7;++k) {
    FlightApp a;independent_targets_start(&a);
    if(k==6) a.approach.height.phase=TERMINAL_LOCK;
    float down=a.approach.target[2];uint32_t samples=a.approach.height.samples;
    int64_t height_time=a.vision_confirmed_local_ns;
    independent_targets_frame(&a,4,cases[k][0],cases[k][1],cases[k][2],cases[k][3],k==5,cv);
    assert(!a.terminal && a.height_ready && a.vision_track_valid);
    assert(a.approach.height.reject_reason==(uint32_t)cases[k][4]);
    assert(a.approach.height.samples==samples && a.vision_confirmed_local_ns==height_time);
    near(a.approach.target[0],a.x+cases[k][0]);near(a.approach.target[1],a.y+cases[k][1]);
    near(a.approach.target[2],down);near(a.target_height_agl,.97f);
    assert(a.vision_image_local_ns>height_time);
    assert(a.vision_last_frame_ns==vision_uart_rx_pose()->timestamp_ns);
    assert(a.setpoint_vx>0 && a.setpoint_vy>0);
    assert(a.yaw_active && fabsf(a.vision_command.yaw_rate)>0);
    goal_packet(&a,a.x+cases[k][0],a.y+cases[k][1],down);
    flight_publish_telemetry(&a,tick,0);
    assert(g_flight_safety.vision_valid && g_flight_safety.nav_log.image_track_valid);
    assert(g_flight_safety.nav_log.vision_reject_reason==(uint32_t)cases[k][4]);
  }
  /* Continuous fresh planar images do not refresh confirmed HEIGHT age. */
  FlightApp a;independent_targets_start(&a);
  for(unsigned i=4;i<=6;++i) independent_targets_frame(&a,i,4,0,0,0,0,0);
  int64_t confirmed=a.vision_confirmed_local_ns;
  float goal=a.approach.target[2];a.x=a.approach.target[0]-1.8f;
  for(unsigned i=7;i<=12;++i) {
    float right=.01f*(i-6);
    independent_targets_frame(&a,i,1.8f,right,.5f,0,0,0);
    assert(a.vision_confirmed_local_ns==confirmed);
    near(a.approach.target[0],a.x+1.8f);near(a.approach.target[1],a.y+right);
    near(a.approach.target[2],goal);
    if(i<=9) assert(a.approach.height.phase==HEIGHT_APPROACH);
  }
  assert(a.approach.height.phase==TERMINAL_LOCK);
  /* Real target loss keeps following the last XYZ; it does not zero X/Y. */
  float target[3];memcpy(target,a.approach.target,sizeof(target));
  tick+=50;refresh_flight(&a);
  camera_line("XYZ,13,200000000000,0,FRD,nan,nan,nan",0);flight_tick(&a,tick,capture);
  for(unsigned j=0;j<3;++j) near(a.approach.target[j],target[j]);
  assert(a.approach.phase==APPROACH_FLYING);

  /* Shared failures still reject all axes; braking cannot be interrupted. */
  for(unsigned k=0;k<6;++k) {
    independent_targets_start(&a);memcpy(target,a.approach.target,sizeof(target));
    uint64_t frame=a.vision_last_frame_ns;uint32_t samples=a.approach.height.samples;
    if(k==0) g_nav_fusion.attitude_count=0;
    if(k==1) g_nav_fusion.position_count=0;
    if(k==2) a.approach.phase=APPROACH_BRAKING;
    if(k==3) a.height_ready=0;
    char line[180];
    snprintf(line,sizeof(line),"XYZ,4,%llu,1,FRD,%s,.2,.5",
        (unsigned long long)NS(100000u+tick+(k==4?1000:0)),k==5?"101":"3");
    camera_line(line,0);assert(!flight_vision_accept_raw(&a));
    for(unsigned j=0;j<3;++j) near(a.approach.target[j],target[j]);
    assert(a.vision_last_frame_ns==frame && a.approach.height.samples==samples);
    if(k==2) assert(a.approach.phase==APPROACH_BRAKING);
  }
  g_flight_config=saved;
  puts("PASS: height-only rejects retain Z while forward/right targets and image yaw update for CV/FRD; alignment holds, height age still locks, target loss persists, shared failures and braking reject all axes");
}

int main(int argc,char **argv)
{
  /* Integration scenarios need fixed calibration/filter inputs, independent
     of the user's live web/config.json values compiled into defaults. */
  g_flight_config.cam_tz_m=.05f;
  g_flight_config.rf_tx_m=g_flight_config.rf_ty_m=g_flight_config.rf_tz_m=0;
  g_flight_config.hit_tx_m=g_flight_config.hit_ty_m=g_flight_config.hit_tz_m=0;
  g_flight_config.vision_height_gate_calibrated=0;
  g_flight_config.vision_height_consist_frames=3;
  g_flight_config.vision_height_approach_speed_m_s=.3f;
  g_flight_config.vision_height_approach_accel_m_s2=.5f;
  g_flight_config.vision_height_blind_lock_m=.7f;
  g_flight_config.vision_height_loss_lock_ms=200;
  visual_only_range_offset_regression();
  if(argc==2 && !strcmp(argv[1],"--visual-range-offset")) return 0;
  g_flight_config.horizontal_speed_m_s=1;
  g_flight_config.vision_pursuit_speed_m_s=1;
  g_flight_config.horizontal_accel_m_s2=1;
  g_flight_config.horizontal_tracking_accel_m_s2=1;
  independent_visual_targets_regression();
  if(argc==2 && !strcmp(argv[1],"--independent-targets")) return 0;
  height_guard_integration();
  if(argc==2 && !strcmp(argv[1],"--height-guards")) return 0;
  measured_height_motion_regression();stationary_height_alignment_regression();
  alignment_parameter_update_regression();
  alignment_vertical_limits_regression();
  if(argc==2 && !strcmp(argv[1],"--height-alignment")) return 0;
  interpolation();yaw_invariance();tilted_frames();clock_guards();parser_integration();flight_pipeline();capture_time_height_regression();independent_yaw_lateral_regression();persistent_target();repeat_approach_regression();removed_impact_and_ramps();formatting();camera_readiness();diagnostic_logging();px4_reply_guards();px4_compat_regression();heartbeat_timeout_regression();takeoff_height_regression();recovering_height_timer_regression();
  configurable_tilt_regression();
  separate_vertical_speed_regression();
  common_ground_height_regression();
  target_height_pose_invariance();
  smooth_takeoff_integration();
  adaptive_period_integration();
  puts("PASS: timestamp alignment, translation compensation, 37 yaw angles, yaw wrap, clock restart/expiry/rollover, MAVLink and camera parsers");
}
