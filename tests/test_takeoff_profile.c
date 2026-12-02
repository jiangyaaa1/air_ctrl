#include "takeoff_profile.h"
#include "ground_height.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void bounds(TakeoffProfile s,TakeoffProfile old,float dt)
{
  assert(isfinite(s.height) && isfinite(s.velocity) && isfinite(s.accel));
  assert(s.velocity>=0 && s.velocity<=.60001f);
  assert(fabsf(s.accel)<=.50001f);
  assert(fabsf(s.accel-old.accel)<=dt+.00001f);
  assert(s.height>=old.height-.000001f);
}
static void stationary_ground(void)
{
  TakeoffProfile s;takeoff_profile_begin(&s,.02f,1);
  for(unsigned i=0;i<400;++i) {
    TakeoffProfile old=s;
    takeoff_profile_step(&s,.02f,0,1,.6f,.5f,1,.05f);
    bounds(s,old,.05f);assert(s.height<=1.00001f && s.active);
    if(i==29) assert(s.height>.17f && s.velocity>.15f);
    if(i==0) { assert(s.velocity<.002f && s.accel<=.05001f); }
  }
  printf("stationary ground after 20s: reference %.5fm, velocity %.5f, accel %.5f\n",
      (double)s.height,(double)s.velocity,(double)s.accel);
  assert(fabsf(s.height-1)<.001f && s.velocity<1e-5f);
  /* The reference may reach the goal while still grounded, but the actual
     height gate must keep the flight in takeoff until convergence/timeout. */
  assert(s.active);
}
static void delayed_liftoff(float spool,float lag,float noise)
{
  TakeoffProfile s;takeoff_profile_begin(&s,.02f,1);
  float h=.02f,v=0,maxh=h;
  unsigned i;
  for(i=0;i<500 && s.active;++i) {
    float measured=h+noise*sinf((float)i*1.7f);
    TakeoffProfile old=s;
    takeoff_profile_step(&s,measured,v,1,.6f,.5f,1,.05f);
    bounds(s,old,.05f);assert(s.height<=1.00001f);
    if(i*.05f>=spool) {
      /* Position + trajectory feedforward through a finite velocity loop. */
      float command=s.velocity+1.5f*(s.height-h)+lag*s.accel;
      command=fmaxf(-.6f,fminf(.6f,command));
      float f=1-expf(-.05f/lag),oldv=v;v+=(command-v)*f;
      h+=command*.05f+(oldv-command)*lag*f;
      maxh=fmaxf(maxh,h);
    }
  }
  printf("takeoff spool %.1fs lag %.2fs noise %.3fm: done %.2fs, height %.5fm, vmax-height %.5fm\n",
      (double)spool,(double)lag,(double)noise,i*.05,(double)h,(double)maxh);
  assert(!s.active && fabsf(h-1)<.031f && maxh<1.04f);
  assert(s.height==1 && s.velocity==0 && s.accel==0);
}
static void braking_and_resume(void)
{
  TakeoffProfile s;takeoff_profile_begin(&s,.02f,1);
  for(unsigned i=0;i<10;++i) takeoff_profile_step(&s,.02f,0,1,.6f,.5f,1,.05f);
  s.flags|=TAKEOFF_PROFILE_PAUSED;
  takeoff_profile_step(&s,.4f,0,1,.6f,.5f,1,.05f);
  assert(s.height>=.4f && s.height<.401f && s.velocity<.002f);
  TakeoffProfile before=s;
  takeoff_profile_step(&s,NAN,0,1,.6f,.5f,1,.05f);
  assert(s.flags&TAKEOFF_PROFILE_PAUSED);assert(s.height==before.height);
  /* A measured upward velocity that cannot stop before the goal requests
     braking even when the reference itself is still below the goal. */
  takeoff_profile_begin(&s,.85f,1);
  takeoff_profile_step(&s,.85f,.6f,1,.6f,.5f,1,.05f);
  assert(s.flags&TAKEOFF_PROFILE_BRAKE);assert(s.velocity<1e-5f);
}
static void parameter_edges(void)
{
  const float periods[]={.04f,.2f},accels[]={.1f,5},jerks[]={.1f,20};
  for(unsigned d=0;d<2;++d) for(unsigned a=0;a<2;++a)
    for(unsigned j=0;j<2;++j) {
      TakeoffProfile s;takeoff_profile_begin(&s,.02f,1);
      for(unsigned i=0;i<100;++i) {
        TakeoffProfile old=s;
        takeoff_profile_step(&s,.02f,0,1,.6f,accels[a],jerks[j],periods[d]);
        assert(isfinite(s.height) && s.height<=1.00001f);
        assert(s.velocity>=0 && s.velocity<=.60001f);
        assert(fabsf(s.accel)<=accels[a]+.00001f);
        assert(fabsf(s.accel-old.accel)<=jerks[j]*periods[d]+.00001f);
      }
    }
  TakeoffProfile s;takeoff_profile_begin(&s,1,2);
  for(unsigned i=0;i<10;++i) takeoff_profile_step(&s,1,0,2,.6f,.5f,1,.05f);
  for(unsigned i=0;i<100 && s.active;++i) {
    TakeoffProfile old=s;
    takeoff_profile_step(&s,1,0,.9f,.6f,.5f,1,.05f);
    bounds(s,old,.05f);
  }
  assert(!s.active && s.velocity==0 && s.accel==0);
}
static void delayed_height_source(void)
{
  TakeoffProfile s;takeoff_profile_begin(&s,.02f,1);
  GroundHeight source={0};float q[4]={1,0,0,0},actual[501]={0};
  float h=.02f,v=0,maxh=h;actual[0]=h;
  assert(ground_height_observe(&source,800000000,.02f,q,40));
  assert(ground_height_observe(&source,900000000,.02f,q,40));
  unsigned i;
  for(i=0;i<500 && s.active;++i) {
    int64_t now=1000000000LL+(int64_t)i*50000000LL;
    if(i && i%2==0) {
      float range=roundf(actual[i-2]*100)/100; /* 1cm MAVLink resolution */
      assert(ground_height_observe(&source,now-100000000,range,q,40));
    }
    float measured,vup;assert(ground_height_at(&source,now,&measured,&vup));
    TakeoffProfile old=s;
    takeoff_profile_step(&s,measured,vup,1,.6f,.5f,1,.05f);
    bounds(s,old,.05f);assert(s.height<=1.00001f);
    if(i>=60) {
      float command=fmaxf(-.6f,fminf(.6f,s.velocity+1.5f*(s.height-measured)+.15f*s.accel));
      float f=1-expf(-.05f/.15f),old_v=v;v+=(command-v)*f;
      h+=command*.05f+(old_v-command)*.15f*f;maxh=fmaxf(maxh,h);
    }
    actual[i+1]=h;
  }
  printf("10Hz/100ms/1cm height source: done %.2fs height %.5fm peak %.5fm\n",i*.05,(double)h,(double)maxh);
  assert(!s.active && fabsf(h-1)<.04f && maxh<1.05f);
}
int main(void)
{
  stationary_ground();braking_and_resume();parameter_edges();
  delayed_liftoff(0,.12f,0);delayed_liftoff(3,.15f,0);
  delayed_liftoff(3,.3f,.005f);
  delayed_height_source();
  puts("PASS: independent jerk/acceleration, no measured-height lead cap, delayed liftoff, measured braking and resume");
}
