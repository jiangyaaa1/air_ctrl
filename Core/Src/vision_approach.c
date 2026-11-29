#include "vision_approach.h"
#include <math.h>
#include <string.h>

static float norm(const float v[3])
{ return hypotf(hypotf(v[0],v[1]),v[2]); }
static int crossed(const VisionApproach *s,const float p[3])
{
  float along=0;
  for(unsigned k=0;k<3;++k) along+=(s->target[k]-p[k])*s->direction[k];
  return along<=0;
}
int vision_approach_target(VisionApproach *s,const float p[3],
                            const float target[3],const float velocity[3])
{
  /* Finish braking before accepting another approach. The flight layer
     requires a fresh image captured after completion before restarting. */
  if(s->phase==APPROACH_FLYING && crossed(s,p)) s->phase=APPROACH_BRAKING;
  if(s->phase==APPROACH_BRAKING) return 0;
  if(s->phase==APPROACH_IDLE || s->phase==APPROACH_DONE)
    memcpy(s->velocity,velocity,sizeof(s->velocity));
  memcpy(s->target,target,sizeof(s->target));
  float delta[3];
  for(unsigned k=0;k<3;++k) delta[k]=target[k]-p[k];
  float d=norm(delta);
  if(d<=0.001f) { s->phase=APPROACH_BRAKING;return 1; }
  for(unsigned k=0;k<3;++k) s->direction[k]=delta[k]/d;
  s->phase=APPROACH_FLYING;
  return 1;
}
void vision_approach_step(VisionApproach *s,const float p[3],
                          float cruise,float terminal,float accel,
                          float vertical_speed,float vertical_accel,float dt)
{
  if(s->phase==APPROACH_IDLE || s->phase==APPROACH_DONE) return;
  float desired[3]={0},delta[3];
  float a=fminf(accel,vertical_accel);
  if(s->phase==APPROACH_FLYING) {
    if(crossed(s,p)) s->phase=APPROACH_BRAKING;
    else {
      for(unsigned k=0;k<3;++k) delta[k]=s->target[k]-p[k];
      float d=norm(delta);
      if(d>0.001f) {
        /* Nonzero terminal speed removes the ordinary stop-at-goal envelope.
           Accelerate with the configured bound; do not teleport velocity if
           there is too little distance to attain the requested speed. */
        /* Use half the acceleration bound for the distance envelope to
           reserve braking authority for velocity-controller lag. */
        float speed=fminf(fmaxf(cruise,terminal),sqrtf(terminal*terminal+a*d));
        if(fabsf(delta[2])>0.001f)
          speed=fminf(speed,vertical_speed*d/fabsf(delta[2]));
        for(unsigned k=0;k<3;++k) desired[k]=speed*delta[k]/d;
      } else s->phase=APPROACH_BRAKING;
    }
  }
  for(unsigned k=0;k<3;++k) delta[k]=desired[k]-s->velocity[k];
  float dv=norm(delta),scale=dv>0 ? fminf(1,a*dt/dv) : 1;
  for(unsigned k=0;k<3;++k) s->velocity[k]+=scale*delta[k];
  /* Only brake after the measured aircraft crosses the target plane.
     This is not an IMU collision detector; a new image must start a new pass. */
  if(s->phase==APPROACH_BRAKING && norm(s->velocity)<0.0001f) {
    memset(s->velocity,0,sizeof(s->velocity));s->phase=APPROACH_DONE;
  }
}
