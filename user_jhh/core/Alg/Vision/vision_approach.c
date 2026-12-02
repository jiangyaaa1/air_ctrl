#include "vision_approach.h"
#include <math.h>
#include <string.h>

/* Cross-track position feedback (1/s) and measured velocity damping.
   These act in the fixed approach frame, independently of camera yaw. */
#define LATERAL_POSITION_GAIN 12.0f
#define LATERAL_VELOCITY_GAIN 0.0f

static float norm(const float v[3])
{ return hypotf(hypotf(v[0],v[1]),v[2]); }
static int crossed(const VisionApproach *s,const float p[3])
{
  /* The pass normal is horizontal: altitude error must neither extend the
     pass nor cause an early crossing when the aircraft climbs/descends. */
  float horizontal=hypotf(s->direction[0],s->direction[1]);
  if(horizontal<.001f) return fabsf(s->target[2]-p[2])<=.01f;
  return (s->target[0]-p[0])*s->direction[0]+
         (s->target[1]-p[1])*s->direction[1]<=.001f;
}
uint32_t vision_approach_period_ms(const VisionApproach *s,const float p[3],uint32_t base)
{
  if(s->phase==APPROACH_BRAKING) return base<20u ? base:20u;
  if(s->phase!=APPROACH_FLYING) return base;
  float distance=hypotf(s->target[0]-p[0],s->target[1]-p[1]);
  if(!isfinite(distance) || base<=20u) return base;
  float fraction=fmaxf(0,fminf(1,(distance-2)/4));
  return (uint32_t)lroundf(20+(base-20)*fraction);
}
int vision_approach_target(VisionApproach *s,const float p[3],
                            const float target[3],const float velocity[3])
{
  /* Finish braking before accepting another approach. The flight layer
     requires a fresh image captured after completion before restarting. */
  if(s->phase==APPROACH_FLYING && crossed(s,p)) {
    s->crossing_height_error=s->target[2]-p[2];
    s->crossing_vertical_speed=velocity[2];
    s->phase=APPROACH_BRAKING;
  }
  if(s->phase==APPROACH_BRAKING) return 0;
  int starting=s->phase==APPROACH_IDLE || s->phase==APPROACH_DONE;
  if(starting) {
    memcpy(s->velocity,velocity,sizeof(s->velocity));
    memset(&s->height,0,sizeof(s->height));
    memset(&s->height_plan,0,sizeof(s->height_plan));
    s->crossing_height_error=s->crossing_vertical_speed=0;
    s->horizontal_response_s=.15f;s->horizontal_response_samples=0;
    memcpy(s->previous_horizontal_measured,velocity,2*sizeof(float));
    s->horizontal_measured_valid=0;
  }
  memcpy(s->target,target,sizeof(s->target));
  float delta[3];
  for(unsigned k=0;k<3;++k) delta[k]=target[k]-p[k];
  float d=norm(delta);
  if(d<=0.001f) { s->phase=APPROACH_BRAKING;return 1; }
  float planar=hypotf(delta[0],delta[1]);
  s->direction[0]=planar>.001f ? delta[0]/planar : 0;
  s->direction[1]=planar>.001f ? delta[1]/planar : 0;
  s->direction[2]=0;
  if(starting) {
    float horizontal=hypotf(delta[0],delta[1]);
    s->reference[0]=horizontal>0.001f ? delta[0]/horizontal : 0.0f;
    s->reference[1]=horizontal>0.001f ? delta[1]/horizontal : 0.0f;
  }
  s->phase=APPROACH_FLYING;
  return 1;
}
/* Predict the horizontal pass with a bounded forward acceleration and a
 * nominal 150ms velocity response, starting with MEASURED closing speed.
 * This prediction has no dependency on vertical error or vertical limits. */
static float arrival_time(float distance,float measured,float command,
                           float cruise,float terminal,float accel,float response_s)
{
  if(distance<=.001f || accel<=0 || fmaxf(cruise,terminal)<=0) return 0;
  const float step=.01f;
  const float response=1-expf(-step/response_s);
  float elapsed=0;
  for(unsigned i=0;i<2000;++i) {
    float desired=fminf(fmaxf(cruise,terminal),
                        sqrtf(terminal*terminal+accel*distance));
    float change=desired-command;
    command+=fmaxf(-accel*step,fminf(accel*step,change));
    float next=measured+(command-measured)*response;
    float travel=.5f*(measured+next)*step;
    if(travel>=distance && travel>0) return elapsed+step*distance/travel;
    distance-=travel;measured=next;elapsed+=step;
  }
  return 0; /* No useful deadline within 20s, reported as HEIGHT_NO_ETA. */
}
static void horizontal_response(VisionApproach *s,const float measured[3],float dt)
{
  if(s->horizontal_response_s<.08f || !isfinite(s->horizontal_response_s))
    s->horizontal_response_s=.15f;
  if(s->horizontal_measured_valid && dt<=.2f) {
    float gap[2],accel[2],gap2=0,dot=0,accel2=0;
    for(unsigned k=0;k<2;++k) {
      gap[k]=s->velocity[k]-s->previous_horizontal_measured[k];
      accel[k]=(measured[k]-s->previous_horizontal_measured[k])/dt;
      gap2+=gap[k]*gap[k];dot+=gap[k]*accel[k];accel2+=accel[k]*accel[k];
    }
    /* Estimate tau from v_dot=(last_command-last_measured)/tau. Do not
       learn from noise, cross-axis disturbances or opposing acceleration. */
    if(gap2>.09f && accel2>.09f && dot>.5f*sqrtf(gap2*accel2)) {
      float estimate=fmaxf(.08f,fminf(1.5f,gap2/dot));
      s->horizontal_response_s+=(1-expf(-dt/.25f))*(estimate-s->horizontal_response_s);
      ++s->horizontal_response_samples;
    }
  }
  memcpy(s->previous_horizontal_measured,measured,2*sizeof(float));
  s->horizontal_measured_valid=1;
}
void vision_approach_step(VisionApproach *s,const float p[3],
                          const float measured_velocity[3],
                          float cruise,float terminal,float accel,
                          float vertical_speed,float vertical_accel,float dt)
{
  if(s->phase==APPROACH_IDLE || s->phase==APPROACH_DONE ||
     !isfinite(dt) || dt<=0) return;
  float desired[3]={0},delta[3];
  if(s->phase==APPROACH_FLYING) {
    horizontal_response(s,measured_velocity,dt);
    if(crossed(s,p)) {
      s->crossing_height_error=s->target[2]-p[2];
      s->crossing_vertical_speed=measured_velocity[2];
      s->phase=APPROACH_BRAKING;
    } else {
      for(unsigned k=0;k<3;++k) delta[k]=s->target[k]-p[k];
      float d=hypotf(delta[0],delta[1]);
      if(d>.001f) {
        /* The existing terminal envelope now applies to horizontal speed.
           Vertical demand never consumes this speed/acceleration budget. */
        float speed=fminf(fmaxf(cruise,terminal),sqrtf(terminal*terminal+accel*d));
        desired[0]=speed*delta[0]/d;desired[1]=speed*delta[1]/d;
        float horizontal=hypotf(s->reference[0],s->reference[1]);
        if(horizontal>.001f) {
          float fn=s->reference[0]/horizontal,fe=s->reference[1]/horizontal;
          float error=-fe*delta[0]+fn*delta[1];
          float measured=-fe*measured_velocity[0]+fn*measured_velocity[1];
          float lateral=LATERAL_POSITION_GAIN*error-LATERAL_VELOCITY_GAIN*measured;
          float forward=fn*desired[0]+fe*desired[1];
          lateral=fmaxf(-speed,fminf(speed,lateral));
          float forward_limit=sqrtf(fmaxf(0,speed*speed-lateral*lateral));
          forward=fmaxf(-forward_limit,fminf(forward_limit,forward));
          desired[0]=fn*forward-fe*lateral;
          desired[1]=fe*forward+fn*lateral;
        }
      }
      float eta=0;
      float remaining=delta[0]*s->direction[0]+delta[1]*s->direction[1];
      if(remaining>.001f) {
        float measured=measured_velocity[0]*s->direction[0]+measured_velocity[1]*s->direction[1];
        float command=s->velocity[0]*s->direction[0]+s->velocity[1]*s->direction[1];
        /* Use the planned closing component after lateral allocation. */
        float closing=fmaxf(0,desired[0]*s->direction[0]+desired[1]*s->direction[1]);
        float fraction=fmaxf(cruise,terminal)>0 ?
            fminf(1,closing/fmaxf(cruise,terminal)) : 0;
        eta=arrival_time(remaining,measured,command,cruise*fraction,terminal*fraction,accel,
            s->horizontal_response_s);
      }
      if(s->height.base_valid) {
        /* Alignment/approach share one continuous bounded reference. A
           shrinking horizontal ETA must not demand a last-moment dive. */
        desired[2]=vision_height_hold_velocity(&s->height_plan,s->target[2],p[2],measured_velocity[2],
            s->velocity[2],vertical_speed,vertical_accel,dt);
        s->height_plan.eta=eta; /* horizontal ETA is diagnostic only */
      } else desired[2]=vision_height_velocity(&s->height_plan,s->target[2],p[2],measured_velocity[2],
          s->velocity[2],eta,vertical_speed,vertical_accel,dt);
    }
  }
  /* Planar vector limit and vertical scalar limit are independent. */
  float dn=desired[0]-s->velocity[0],de=desired[1]-s->velocity[1];
  float dv=hypotf(dn,de),scale=dv>0 ? fminf(1,accel*dt/dv) : 1;
  s->velocity[0]+=scale*dn;s->velocity[1]+=scale*de;
  if(s->phase==APPROACH_BRAKING) {
    float change=-s->velocity[2];
    s->velocity[2]+=fmaxf(-vertical_accel*dt,fminf(vertical_accel*dt,change));
  } else s->velocity[2]=desired[2];
  if(s->phase==APPROACH_BRAKING && norm(s->velocity)<.0001f) {
    memset(s->velocity,0,sizeof(s->velocity));s->phase=APPROACH_DONE;
  }
}
