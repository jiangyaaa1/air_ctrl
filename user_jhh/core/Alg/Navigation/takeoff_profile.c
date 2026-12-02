#include "takeoff_profile.h"
#include <math.h>

static float clamp(float x,float lo,float hi) { return fmaxf(lo,fminf(hi,x)); }
static void integrate(TakeoffProfile *s,float jerk,float t)
{
  s->height+=s->velocity*t+.5f*s->accel*t*t+jerk*t*t*t/6;
  s->velocity+=s->accel*t+.5f*jerk*t*t;s->accel+=jerk*t;
}
/* Exact minimum-distance jerk-limited stop ending at v=a=0. Integrate only
 * dt seconds of its -J / constant-negative-A / +J phases when requested. */
static int brake(TakeoffProfile *s,float amax,float jerk,float dt)
{
  if(s->velocity<-1e-5f) return 0;
  float v=fmaxf(0,s->velocity),a=s->accel;
  if(v<1e-7f && fabsf(a)<1e-6f) { s->velocity=s->accel=0;return 1; }
  if(a<0 && v+1e-6f<a*a/(2*jerk)) return 0;
  float peak=fminf(amax,sqrtf(fmaxf(0,jerk*v+.5f*a*a)));
  float first=fmaxf(0,(a+peak)/jerk),last=peak/jerk;
  float middle=peak>1e-7f ? fmaxf(0,(v+(a*a-2*peak*peak)/(2*jerk))/peak):0;
  float t=fminf(dt,first);integrate(s,-jerk,t);dt-=t;
  if(t<first) return 1;
  s->accel=-peak;t=fminf(dt,middle);integrate(s,0,t);dt-=t;
  if(t<middle) return 1;
  t=fminf(dt,last);integrate(s,jerk,t);
  if(t>=last) s->velocity=s->accel=0;
  return 1;
}
static float stopping_distance(float velocity,float accel,float amax,float jerk)
{
  TakeoffProfile s={.velocity=velocity,.accel=accel};
  return brake(&s,amax,jerk,1000000) ? fmaxf(0,s.height):INFINITY;
}
static TakeoffProfile candidate(const TakeoffProfile *s,float j,float dt)
{ TakeoffProfile next=*s;integrate(&next,j,dt);return next; }
static int fits(const TakeoffProfile *s,float target,float vmax,float amax,float jerk)
{
  if(s->velocity<-.000001f || s->velocity>vmax+.000001f) return 0;
  /* Positive acceleration needs headroom to ramp back to zero without
     exceeding the speed limit; negative acceleration must not reverse v. */
  if(s->velocity+fmaxf(0,s->accel)*fmaxf(0,s->accel)/(2*jerk)>vmax+.000001f) return 0;
  return s->height+stopping_distance(s->velocity,s->accel,amax,jerk)<=target+.000001f;
}
void takeoff_profile_begin(TakeoffProfile *s,float height,float target)
{
  *s=(TakeoffProfile){.height=height,.active=target>height+.001f};
}
void takeoff_profile_step(TakeoffProfile *s,float height,float measured_vup,
                          float target,float vmax,float amax,float jerk,float dt)
{
  if(!s->active) return;
  uint32_t paused=s->flags&TAKEOFF_PROFILE_PAUSED;
  s->flags=0;
  if(!isfinite(height) || !isfinite(measured_vup) || !isfinite(target) ||
     !isfinite(vmax) || vmax<=0 || !isfinite(amax) || amax<=0 ||
     !isfinite(jerk) || jerk<=0 ||
     !isfinite(dt) || dt<=0 || dt>.2f) { s->flags=TAKEOFF_PROFILE_PAUSED;return; }
  if(paused) { s->height=height;s->velocity=s->accel=0; }
  /* No maximum lead above measured height. A stalled aircraft must not
     stop the reference at a small artificial intermediate altitude. */
  float physical_room=fmaxf(0,target-height);
  float lo=0,hi=vmax;
  for(unsigned i=0;i<18;++i) {
    float mid=.5f*(lo+hi);
    if(stopping_distance(mid,0,amax,jerk)>physical_room) hi=mid;else lo=mid;
  }
  float planned_speed=lo;
  if(stopping_distance(fmaxf(0,measured_vup),0,amax,jerk)>=physical_room) {
    s->flags|=TAKEOFF_PROFILE_BRAKE;
    planned_speed=0;
  }
  float jhi=clamp((amax-s->accel)/dt,-jerk,jerk);
  float jlo=clamp((-amax-s->accel)/dt,-jerk,jerk);
  TakeoffProfile next=candidate(s,jhi,dt);
  if(!fits(&next,target,planned_speed,amax,jerk)) {
    TakeoffProfile anchor=candidate(s,jlo,dt);
    float lower=jlo;
    if(!fits(&anchor,target,planned_speed,amax,jerk)) {
      lower=clamp(0,jlo,jhi);anchor=candidate(s,lower,dt);
    }
    if(fits(&anchor,target,planned_speed,amax,jerk)) {
      float upper=jhi;
      for(unsigned i=0;i<20;++i) {
        float mid=.5f*(lower+upper);TakeoffProfile trial=candidate(s,mid,dt);
        if(fits(&trial,target,planned_speed,amax,jerk)) lower=mid;else upper=mid;
      }
      next=candidate(s,lower,dt);
    } else {
      next=*s;
      /* Continue the exact stopping profile, including changes of jerk
         inside this tick, instead of clipping speed/position discontinuously. */
      if(!brake(&next,amax,jerk,dt)) { s->flags|=TAKEOFF_PROFILE_PAUSED;return; }
      s->flags|=TAKEOFF_PROFILE_BRAKE;
    }
  }
  s->height=next.height;s->velocity=fmaxf(0,next.velocity);s->accel=next.accel;
  /* A hot target reduction may move the goal below this ascent. Stop
     smoothly, then hand the current reference to ordinary descent control. */
  if(target<s->height-.001f && s->velocity<1e-5f && fabsf(s->accel)<1e-4f) {
    s->velocity=s->accel=0;s->active=0;return;
  }
  if(fabsf(target-s->height)<=.001f && fabsf(target-height)<=.03f &&
     fabsf(measured_vup)<.08f && s->velocity<1e-5f && fabsf(s->accel)<1e-4f) {
    s->height=target;s->velocity=s->accel=0;s->active=0;
  }
}
