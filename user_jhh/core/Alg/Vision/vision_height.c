#include "vision_height.h"
#include <math.h>

static float clamp(float x,float lo,float hi)
{ return fmaxf(lo,fminf(hi,x)); }

int vision_height_observe(VisionHeightEstimate *s,float down,float distance,
                          float quality,uint64_t image_ns)
{
  const VisionHeightFilterConfig config={3,300,.10f,.8f,.6f,30,.30f,0};
  return vision_height_observe_filtered(s,down,distance,quality,image_ns,0,&config);
}

void vision_height_reject(VisionHeightEstimate *s,VisionRejectReason reason)
{
  s->reject_reason=reason;++s->rejected;
  if((unsigned)reason<=REJECT_DUPLICATE_FRAME) ++s->rejected_by_reason[reason];
}

int vision_height_terminal_update(VisionHeightEstimate *s,float distance,
                                   uint32_t age,float blind,uint32_t loss_ms)
{
  if(s->phase==HEIGHT_APPROACH && s->samples && isfinite(distance) &&
     (distance<blind || (s->initial_distance>0 && distance<=.5f*s->initial_distance && age>loss_ms)))
    s->phase=TERMINAL_LOCK;
  return s->phase==TERMINAL_LOCK;
}

int vision_height_observe_filtered(VisionHeightEstimate *s,float down,float distance,
                                    float quality,uint64_t image_ns,float rate,
                                    const VisionHeightFilterConfig *c)
{
  if(s->phase==TERMINAL_LOCK) { vision_height_reject(s,REJECT_TERMINAL_LOCK);return 0; }
  if(!isfinite(down) || !isfinite(distance) || distance<=0 ||
     !isfinite(quality) || quality<.05f || !image_ns || !c ||
     c->frames<3 || c->frames>VISION_HEIGHT_WINDOW_MAX || !isfinite(c->span_m) || c->span_m<=0) {
    vision_height_reject(s,REJECT_BAD_OBSERVATION);return 0;
  }
  if(image_ns<=s->seen_image_ns) { vision_height_reject(s,REJECT_DUPLICATE_FRAME);return 0; }
  s->seen_image_ns=image_ns;
  s->raw_down=down;s->distance=distance;
  if(!isfinite(rate) || fabsf(rate)>c->pitch_rate_limit) {
    vision_height_reject(s,REJECT_HIGH_PITCH_RATE);return 0;
  }
  if(distance<c->min_distance || distance>c->max_distance) {
    vision_height_reject(s,REJECT_DIST_OUT_OF_RANGE);return 0;
  }
  if(s->phase==HEIGHT_APPROACH && s->base_valid && c->gate_enabled &&
     fabsf(down-s->base_down)>c->gate_half_m) {
    vision_height_reject(s,REJECT_GATE_OUTLIER);return 0;
  }
  if(s->window_image_ns && image_ns-s->window_image_ns>(uint64_t)c->window_gap_ms*1000000u)
    s->window_count=s->window_head=0;
  s->window_image_ns=image_ns;
  s->window[s->window_head]=down;s->window_head=(s->window_head+1)%c->frames;
  if(s->window_count<c->frames) ++s->window_count;
  s->candidate_count=s->window_count;
  float sorted[VISION_HEIGHT_WINDOW_MAX];
  for(unsigned i=0;i<s->window_count;++i) {
    float value=s->window[i];unsigned j=i;
    while(j && sorted[j-1]>value) { sorted[j]=sorted[j-1];--j; }
    sorted[j]=value;
  }
  if(s->window_count<c->frames || sorted[c->frames-1]-sorted[0]>c->span_m+1e-6f) {
    vision_height_reject(s,REJECT_INCONSISTENT_FRAME);return 0;
  }
  s->down=c->frames%2 ? sorted[c->frames/2] :
      .5f*(sorted[c->frames/2-1]+sorted[c->frames/2]);
  s->image_ns=image_ns;s->gain=1;s->reject_reason=OBS_VALID;
  ++s->samples;
  /* Adoption score, not a calibrated precision probability.
     No calls during loss means no artificial increase. */
  s->confidence=clamp(2.0f/distance,0,1);
  return 1;
}

static float polynomial(const float *c,unsigned degree,float x)
{
  float value=c[degree];
  while(degree) value=value*x+c[--degree];
  return value;
}

/* Roots on [0,1], degree <= 3. Derivative roots partition monotone intervals;
   bisection then finds ALL extrema, including roots tangent to zero. */
static unsigned roots(const float *c,unsigned degree,float out[3])
{
  if(!degree) return 0;
  if(degree==1) {
    if(c[1]==0) return 0;
    float r=-c[0]/c[1];
    if(r>0 && r<1) { out[0]=r;return 1; }
    return 0;
  }
  float derivative[3],turns[3],points[5]={0};
  for(unsigned i=1;i<=degree;++i) derivative[i-1]=i*c[i];
  unsigned n=roots(derivative,degree-1,turns),count=0;
  for(unsigned i=0;i<n;++i) points[i+1]=turns[i];
  points[n+1]=1;
  for(unsigned i=0;i<=n;++i) {
    float lo=points[i],hi=points[i+1];
    float left=polynomial(c,degree,lo),right=polynomial(c,degree,hi);
    if(i && left==0 && count<degree) out[count++]=lo;
    if((left<0 && right>0) || (left>0 && right<0)) {
      for(unsigned j=0;j<24;++j) {
        float mid=.5f*(lo+hi),value=polynomial(c,degree,mid);
        if(value==0) { lo=hi=mid;break; }
        if((left<0 && value<0) || (left>0 && value>0)) { lo=mid;left=value; }
        else hi=mid;
      }
      if(count<degree) out[count++]=.5f*(lo+hi);
    }
  }
  return count;
}

static void quintic(float c[6],float start,float v,float a,float goal,float t)
{
  float e=goal-start,vt=v*t,at=a*t*t;
  c[0]=start;c[1]=vt;c[2]=.5f*at;
  c[3]=10*e-6*vt-1.5f*at;
  c[4]=-15*e+8*vt+1.5f*at;
  c[5]=6*e-3*vt-.5f*at;
}

static void requirements(VisionHeightPlan *p,const float c[6],float t)
{
  float v[5],a[4],j[3],r[3];
  for(unsigned i=1;i<6;++i) v[i-1]=i*c[i]/t;
  for(unsigned i=1;i<5;++i) a[i-1]=i*v[i]/t;
  for(unsigned i=1;i<4;++i) j[i-1]=i*a[i]/t;
  p->required_speed=fmaxf(fabsf(v[0]),fabsf(polynomial(v,4,1)));
  unsigned n=roots(a,3,r);
  for(unsigned i=0;i<n;++i)
    p->required_speed=fmaxf(p->required_speed,fabsf(polynomial(v,4,r[i])));
  p->required_accel_min=fminf(a[0],polynomial(a,3,1));
  p->required_accel_max=fmaxf(a[0],polynomial(a,3,1));
  n=roots(j,2,r);
  for(unsigned i=0;i<n;++i) {
    float value=polynomial(a,3,r[i]);
    p->required_accel_min=fminf(p->required_accel_min,value);
    p->required_accel_max=fmaxf(p->required_accel_max,value);
  }
  p->required_accel=fmaxf(fabsf(p->required_accel_min),fabsf(p->required_accel_max));
  p->required_jerk=fmaxf(fabsf(j[0]),fabsf(polynomial(j,2,1)));
  if(j[2]!=0) {
    float turn=-j[1]/(2*j[2]);
    if(turn>0 && turn<1)
      p->required_jerk=fmaxf(p->required_jerk,fabsf(polynomial(j,2,turn)));
  }
}

float vision_height_hold_velocity(VisionHeightPlan *p,float goal,float measured,
                                  float v,float previous,float vmax,float amax,float dt)
{
  if(!isfinite(goal) || !isfinite(measured) || !isfinite(v) ||
     !isfinite(previous) || !isfinite(vmax) || vmax<=0 ||
     !isfinite(amax) || amax<=0 || !isfinite(dt) || dt<=0) {
    *p=(VisionHeightPlan){.flags=HEIGHT_NO_ETA};return 0;
  }
  if(!p->initialized) {
    p->reference_down=measured;p->path_velocity=v;p->path_accel=0;
    p->hold_mode=0;
  }
  if(!p->hold_mode || goal!=p->hold_goal || vmax!=p->hold_speed || amax!=p->hold_accel ||
     (p->hold_braking && p->hold_remaining<=0)) {
    /* There is no horizontal deadline. Find a feasible quintic from the
       executing reference, including its nonzero speed AND acceleration. */
    float t=fmaxf(.02f,dt);int feasible=0;
    float horizon=fmaxf(60,4*fabsf(goal-p->reference_down)/vmax+
        4*fabsf(p->path_velocity)/amax);
    p->hold_path_goal=goal;p->hold_braking=0;
    /* Feasibility need not be monotone in duration when the initial
       acceleration is nonzero. Search from short to long, not from e/v. */
    for(unsigned i=0;i<128 && t<=horizon;++i,t*=1.10f) {
      float c[6];VisionHeightPlan required={0};
      quintic(c,p->reference_down,p->path_velocity,p->path_accel,goal,t);
      requirements(&required,c,t);
      /* An initial measured overspeed cannot be removed instantaneously. */
      if(required.required_speed<=fmaxf(vmax,fabsf(p->path_velocity))+.0001f &&
         required.required_accel<=fmaxf(amax,fabsf(p->path_accel))+.0001f) { feasible=1;break; }
    }
    if(!feasible) {
      /* Some moving states cannot reach a newly reversed endpoint with one
         bounded quintic. First use a continuous braking segment with a free
         endpoint, then plan to the latest requested goal from rest. The
         adopted goal remains immediate and unchanged in hold_goal. */
      p->hold_braking=1;t=fmaxf(.02f,dt);
      float best=INFINITY,best_t=t,best_goal=p->reference_down;
      for(unsigned i=0;i<128 && t<=horizon;++i,t*=1.10f) {
        float endpoint=p->reference_down+.5f*p->path_velocity*t+p->path_accel*t*t/12;
        float c[6];VisionHeightPlan required={0};
        quintic(c,p->reference_down,p->path_velocity,p->path_accel,endpoint,t);
        requirements(&required,c,t);
        float excess=fmaxf(required.required_speed/fmaxf(vmax,fabsf(p->path_velocity)),
            required.required_accel/fmaxf(amax,fabsf(p->path_accel)));
        if(excess<best) { best=excess;best_t=t;best_goal=endpoint; }
        if(excess<=1.00005f) break;
      }
      t=best_t;p->hold_path_goal=best_goal;
    }
    p->hold_remaining=t;p->hold_goal=goal;
    p->hold_speed=vmax;p->hold_accel=amax;p->hold_mode=1;
  }
  float t=fmaxf(dt,p->hold_remaining);
  float command=vision_height_velocity(p,p->hold_path_goal,measured,v,previous,t,vmax,amax,dt);
  p->zero_effort_error+=goal-p->hold_path_goal;
  p->predicted_arrival_error+=goal-p->hold_path_goal;
  if(p->hold_braking) p->flags|=HEIGHT_HOLD_BRAKING;
  p->hold_remaining=fmaxf(0,t-dt);
  return command;
}

int vision_height_stable(VisionHeightStability *s,uint32_t now,int valid,
                         float target,float measured,float velocity,
                         float height_tolerance,float stable_speed,uint32_t stable_ms)
{
  if(!valid || !isfinite(target) || !isfinite(measured) || !isfinite(velocity) ||
     !isfinite(height_tolerance) || height_tolerance<=0 ||
     !isfinite(stable_speed) || stable_speed<=0 ||
     fabsf(target-measured)>height_tolerance || fabsf(velocity)>=stable_speed ||
     (s->last_ms && (uint32_t)(now-s->last_ms)>200u)) {
    s->since_ms=0;s->active=0;s->last_ms=now;return 0;
  }
  s->last_ms=now;
  if(!s->active) { s->since_ms=now;s->active=1; }
  return (uint32_t)(now-s->since_ms)>=stable_ms;
}

/* Predict this controller with its bounded velocity commands and nominal
 * vertical response. Diagnostic only: never changes the horizontal deadline.
 * The ideal endpoint alone would hide output saturation and vehicle lag. */
static float arrival_error(const float c[6],float t,float measured,float v,
                           float command,float vmax,float amax,float guard)
{
  unsigned steps=(unsigned)fminf(128,ceilf(t/.01f));
  if(!steps) steps=1;
  float dt=t/steps;
  const float tau=.15f;
  float decay=expf(-dt/tau);
  for(unsigned k=0;k<steps;++k) {
    float u=(float)k/steps;
    float ref=polynomial(c,5,u);
    float rv=(c[1]+u*(2*c[2]+u*(3*c[3]+u*(4*c[4]+u*5*c[5]))))/t;
    float ra=(2*c[2]+u*(6*c[3]+u*(12*c[4]+u*20*c[5])))/(t*t);
    float horizon=fmaxf(t-k*dt,guard);
    float demand=ra+6*(ref-measured)/(horizon*horizon)+4*(rv-v)/horizon;
    float desired=clamp(v+tau*clamp(demand,-amax,amax),-vmax,vmax);
    command+=clamp(desired-command,-amax*dt,amax*dt);
    float old=v;
    v=command+(v-command)*decay;
    measured+=command*dt+(old-command)*tau*(1-decay);
  }
  return polynomial(c,5,1)-measured;
}

float vision_height_velocity(VisionHeightPlan *p,float goal,float measured,float v,
                             float previous,float eta,float vmax,float amax,float dt)
{
  p->flags=0;p->eta=0;
  p->required_speed=p->required_accel=0;
  p->required_jerk=0;p->predicted_arrival_error=0;
  p->required_accel_min=p->required_accel_max=p->command_accel=0;
  p->tracking_accel=p->tracking_horizon=0;
  if(!isfinite(goal) || !isfinite(measured) || !isfinite(v) || !isfinite(previous) ||
     !isfinite(dt) || dt<=0 || !isfinite(vmax) || vmax<=0 ||
     !isfinite(amax) || amax<=0) {
    *p=(VisionHeightPlan){.flags=HEIGHT_NO_ETA};return 0;
  }
  float e=goal-measured;
  p->zero_effort_error=e-v*(isfinite(eta) && eta>0 ? eta : 0);
  p->predicted_arrival_error=e;
  float desired;
  if(!isfinite(eta) || eta<=0) {
    p->flags=HEIGHT_NO_ETA;p->initialized=0;
    /* No horizontal deadline (e.g. a vertical-only move): bounded height
       feedback with a stopping envelope. Never invent a new arrival time. */
    desired=copysignf(fminf(2*fabsf(e),sqrtf(2*amax*fabsf(e))),e);
    p->reference_down=measured;p->path_velocity=v;p->path_accel=0;
  } else {
    p->eta=eta;
    if(!p->initialized) {
      p->reference_down=measured;p->path_velocity=v;p->path_accel=0;
      p->initialized=1;
    }
    /* Replanning starts from the previous continuous reference, so a new
       goal/ETA changes future jerk, not current height, speed or acceleration.
       A deadline that counts down exactly preserves the original quintic. */
    float t=fmaxf(eta,.001f),c[6],u=fminf(dt/t,1);
    quintic(c,p->reference_down,p->path_velocity,p->path_accel,goal,t);
    requirements(p,c,t);
    /* Also report the effort to correct measured lag within the deadline;
       reference feasibility alone must not hide an already missed flight. */
    VisionHeightPlan actual={0};float actual_c[6];
    quintic(actual_c,measured,v,0,goal,t);requirements(&actual,actual_c,t);
    p->required_speed=fmaxf(p->required_speed,actual.required_speed);
    p->required_accel_min=fminf(p->required_accel_min,actual.required_accel_min);
    p->required_accel_max=fmaxf(p->required_accel_max,actual.required_accel_max);
    p->required_accel=fmaxf(p->required_accel,actual.required_accel);
    p->required_jerk=fmaxf(p->required_jerk,actual.required_jerk);
    if(p->required_speed>vmax+.0001f) p->flags|=HEIGHT_SPEED_LIMIT;
    if(p->required_accel>amax+.0001f) p->flags|=HEIGHT_ACCEL_LIMIT;
    if(p->required_jerk>VISION_HEIGHT_JERK_DIAGNOSTIC_M_S3) p->flags|=HEIGHT_JERK_LIMIT;
    if(eta<dt && (fabsf(e)>.001f || fabsf(v)>.01f))
      p->flags|=HEIGHT_COMMAND_LIMIT;
    /* Deadline-aware acceleration feedback. With a perfect acceleration
       loop, 6*position_error/T² + 4*velocity_error/T drives tracking error
       and its derivative to zero at the deadline (solutions T² and T³).
       Expand the 300ms horizon floor for known range-state latency: do not
       create unbounded late feedback from a delayed/noisy derivative.
       This floor does NOT extend horizontal ETA or alter its speed plan. */
    float sensor_delay=isfinite(p->measurement_delay_s) ?
        clamp(p->measurement_delay_s,0,.5f):.5f;
    float guard=fmaxf(.30f,.15f+2*sensor_delay+dt);
    p->predicted_arrival_error=arrival_error(c,t,measured,v,previous,vmax,amax,guard);
    p->tracking_horizon=fmaxf(eta,guard);
    float position_error=p->reference_down-measured;
    float velocity_error=p->path_velocity-v;
    if(eta<guard && (fabsf(position_error)>.005f || fabsf(velocity_error)>.05f))
      p->flags|=HEIGHT_DELAY_GUARD;
    p->tracking_accel=p->path_accel+6*position_error/
        (p->tracking_horizon*p->tracking_horizon)+4*velocity_error/p->tracking_horizon;
    if(fabsf(p->tracking_accel)>amax+.0001f) p->flags|=HEIGHT_ACCEL_LIMIT;
    /* Nominal velocity-loop inverse turns the requested acceleration into
       an actual command. Unlike the old fixed P/D term, measured lag and
       remaining time now drive control, not just feasibility diagnostics. */
    desired=v+.15f*clamp(p->tracking_accel,-amax,amax);
    if(u>=1) {
      p->reference_down=goal;p->path_velocity=p->path_accel=0;
    } else {
      p->reference_down=polynomial(c,5,u);
      p->path_velocity=(c[1]+u*(2*c[2]+u*(3*c[3]+u*(4*c[4]+u*5*c[5]))))/t;
      p->path_accel=(2*c[2]+u*(6*c[3]+u*(12*c[4]+u*20*c[5])))/(t*t);
    }
  }
  p->reference_velocity=desired;
  float limited=clamp(desired,-vmax,vmax);
  float command=previous+clamp(limited-previous,-amax*dt,amax*dt);
  p->command_accel=(command-previous)/dt;
  if(fabsf(command-desired)>.0001f) p->flags|=HEIGHT_COMMAND_LIMIT;
  return command;
}
