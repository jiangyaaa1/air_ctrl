#include "vision_height.h"
#include "nav_fusion.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define NS(ms) ((int64_t)(ms)*1000000LL)
#define NEAR(a,b) assert(fabsf((a)-(b))<1e-5f)

static void clock_regression(void)
{
  nav_init();assert(nav_now_ns(1000)==NS(1000));
  assert(nav_now_ns(1010)==NS(1010));
  for(unsigned i=0;i<3;++i) assert(nav_now_ns(1009)==NS(1010));
  assert(g_nav_diag.old_tick_count==3);
  assert(nav_now_ns(1010)==NS(1010));assert(nav_now_ns(1011)==NS(1011));
  nav_init();assert(nav_now_ns(UINT32_MAX-10)==NS(UINT32_MAX-10));
  assert(nav_now_ns(4)==NS((int64_t)UINT32_MAX+5));
  assert(nav_now_ns(UINT32_MAX-2)==NS((int64_t)UINT32_MAX+5));
  assert(g_nav_diag.old_tick_count==1);
  assert(nav_now_ns(5)==NS((int64_t)UINT32_MAX+6));
}

static void rigid_transform(void)
{
  const float pi=3.14159265358979323846f;
  for(int deg=-30;deg<=30;deg+=10) {
    float pitch=deg*pi/180,q[4]={cosf(pitch/2),0,sinf(pitch/2),0};
    float rpy[3]={0},t[3]={0,0,.05f};
    /* Same-height world point 4m ahead; camera is 50mm above body. */
    float cv[3]={0,4*sinf(pitch)+.05f,4*cosf(pitch)},frd[3],enu[3];
    assert(nav_camera_to_body(cv,rpy,t,frd));
    float flu[3]={frd[0],-frd[1],-frd[2]};
    nav_body_flu_to_enu(q,flu,enu);
    NEAR(enu[0],0);NEAR(enu[1],4);NEAR(enu[2],0);
  }
  float optical[3]={0,0,2},rpy[3]={0,pi/6,0},t[3]={.1f,.2f,.05f},frd[3];
  assert(nav_camera_to_body(optical,rpy,t,frd));
  NEAR(frd[0],sqrtf(3)+.1f);NEAR(frd[1],-.2f);NEAR(frd[2],.95f);
  optical[2]=-1;assert(!nav_camera_to_body(optical,rpy,t,frd));
}

static void filter_guards(void)
{
  VisionHeightFilterConfig c={3,300,.1f,.8f,.6f,30,.3f,1};
  VisionHeightEstimate s={0};
  assert(!vision_height_observe_filtered(&s,-.5f,4,1,NS(1000),0,&c));
  assert(!vision_height_observe_filtered(&s,-1,4,1,NS(1050),0,&c));
  assert(!vision_height_observe_filtered(&s,-1.02f,4,1,NS(1100),0,&c));
  assert(!s.samples); /* isolated first low cannot become the held height */
  assert(vision_height_observe_filtered(&s,-.99f,4,1,NS(1150),0,&c));
  NEAR(s.down,-1);assert(s.samples==1);
  float saved=s.down;
  s.phase=HEIGHT_APPROACH;s.base_valid=1;s.base_down=saved;s.initial_distance=4;
  assert(!vision_height_observe_filtered(&s,-1.4f,3,1,NS(1200),0,&c));
  assert(s.reject_reason==REJECT_GATE_OUTLIER);
  assert(!vision_height_observe_filtered(&s,-1.1f,3,1,NS(1250),.81f,&c));
  assert(s.reject_reason==REJECT_HIGH_PITCH_RATE);
  assert(!vision_height_observe_filtered(&s,-1.1f,.59f,1,NS(1300),0,&c));
  assert(s.reject_reason==REJECT_DIST_OUT_OF_RANGE);
  assert(!vision_height_observe_filtered(&s,-1.2f,3,1,NS(1350),0,&c));
  assert(s.reject_reason==REJECT_INCONSISTENT_FRAME);
  NEAR(s.down,saved);
  assert(!vision_height_observe_filtered(&s,-1.2f,3,1,NS(1350),0,&c));
  assert(s.reject_reason==REJECT_DUPLICATE_FRAME);
  assert(!vision_height_observe_filtered(&s,-1.2f,3,1,NS(1700),0,&c));
  assert(s.window_count==1);NEAR(s.down,saved);
  assert(!vision_height_observe_filtered(&s,-1.18f,3,1,NS(1750),0,&c));
  assert(vision_height_observe_filtered(&s,-1.19f,3,1,NS(1800),0,&c));
  NEAR(s.down,-1.19f);NEAR(s.base_down,-1);
  assert(!vision_height_terminal_update(&s,3,1000,.7f,200));
  assert(!vision_height_terminal_update(&s,1.9f,200,.7f,200));
  assert(vision_height_terminal_update(&s,1.9f,201,.7f,200));
  assert(vision_height_terminal_update(&s,4,0,.7f,200));
  assert(!vision_height_observe_filtered(&s,-1.1f,3,1,NS(1850),0,&c));
  assert(s.reject_reason==REJECT_TERMINAL_LOCK);NEAR(s.down,-1.19f);
  s.phase=HEIGHT_APPROACH;assert(vision_height_terminal_update(&s,.69f,0,.7f,200));
  assert(s.rejected_by_reason[REJECT_GATE_OUTLIER]==1);
  assert(s.rejected_by_reason[REJECT_HIGH_PITCH_RATE]==1);
  assert(s.rejected_by_reason[REJECT_DIST_OUT_OF_RANGE]==1);
  /* A calibrated gate is optional; it must never be applied during align. */
  s=(VisionHeightEstimate){.base_valid=1,.base_down=-1};
  for(unsigned i=0;i<3;++i)
    assert(vision_height_observe_filtered(&s,-2,4,1,NS(2000+i*50),0,&c)==(i==2));
  NEAR(s.down,-2);
}

static void bounded_approach_reference(void)
{
  VisionHeightPlan p={0};float measured=0,v=0,u=0,dt=.02f;
  for(unsigned i=0;i<600;++i) {
    float goal=i<100 ? -.3f : i<300 ? .1f : -.2f;
    float previous=u,ref=p.reference_down,rv=p.path_velocity;
    u=vision_height_hold_velocity(&p,goal,measured,v,u,.3f,.5f,dt);
    assert(fabsf(u)<=.30001f && fabsf(u-previous)<=.01001f);
    assert(fabsf(p.path_velocity)<=.3001f && fabsf(p.path_accel)<=.5001f);
    assert(fabsf(p.reference_down-ref)<=.3f*dt+.0001f);
    assert(fabsf(p.path_velocity-rv)<=.5f*dt+.0001f);
    float old=v;v+=(u-v)*(1-expf(-dt/.15f));measured+=(v+old)*.5f*dt;
  }
  assert(fabsf(measured+.2f)<.01f && fabsf(v)<.02f);
}
int main(void)
{
  clock_regression();rigid_transform();filter_guards();bounded_approach_reference();
  puts("PASS: old ticks/rollover, FLU/ENU rigid transforms, hard gates, median windows, permanent terminal lock and bounded continuous reference");
}
