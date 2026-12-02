#include "vision_approach.h"
#include "ground_height.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void plant(float *p,float *v,float command,float tau,float dt)
{
  float f=1-expf(-dt/tau),old=*v;
  *v+=(command-*v)*f;
  *p+=command*dt+(old-command)*tau*f;
}
static void measured_catchup(void)
{
  /* Reference already finished; aircraft is still 8cm away. Deadline must
     influence the REAL command, not only the feasibility diagnostics. */
  VisionHeightPlan plan={.initialized=1};
  float command=vision_height_velocity(&plan,0,-.08f,0,0,.176f,6,40,.05f);
  assert(command>.45f && plan.tracking_accel>3);
  assert(plan.flags&HEIGHT_DELAY_GUARD);
  for(unsigned sign=0;sign<2;++sign) for(unsigned model=0;model<3;++model)
    for(unsigned period=0;period<2;++period) {
      float dt=period?.05f:.01f,tau=.12f+.04f*model;
      float p=sign?.08f:-.08f,v=0,u=0;plan=(VisionHeightPlan){.initialized=1};
      unsigned count=(unsigned)lroundf(.6f/dt);
      for(unsigned i=0;i<count;++i) {
        float old=u;
        u=vision_height_velocity(&plan,0,p,v,u,.6f-i*dt,6,40,dt);
        assert(fabsf(u)<=6.00001f && fabsf(u-old)<=40*dt+.0001f);
        plant(&p,&v,u,tau,dt);
      }
      assert(fabsf(p)<.006f && fabsf(v)<.07f);
      printf("catchup tau %.2f period %.2f: height error %.5fm, vz %.5fm/s\n",
          (double)tau,(double)dt,(double)p,(double)v);
    }
}
static void delayed_range_feedback(void)
{
  /* Actual height source: 10Hz range, 100ms delivery latency, velocity
     filtering and bounded current-time prediction, not ideal measurements. */
  for(unsigned model=0;model<3;++model) {
    GroundHeight height={0};float q[4]={1,0,0,0};
    const float dt=.01f,tau=.12f+.04f*model,T=1.2f;
    float p=-.08f,v=0,u=0,history[121]={0};history[0]=p;
    VisionHeightPlan plan={.initialized=1};
    assert(ground_height_observe(&height,800000000,1-p,q,40));
    assert(ground_height_observe(&height,900000000,1-p,q,40));
    for(unsigned i=0;i<120;++i) {
      int64_t now=1000000000LL+(int64_t)i*10000000LL;
      if(i && i%10==0)
        assert(ground_height_observe(&height,now-100000000,1-history[i-10],q,40));
      float up,vup;assert(ground_height_at(&height,now,&up,&vup));
      int64_t last=height.history[(height.head+GROUND_HEIGHT_HISTORY-1)%GROUND_HEIGHT_HISTORY].ns;
      plan.measurement_delay_s=.08f+(float)(now-last)*1e-9f;
      float old=u;
      u=vision_height_velocity(&plan,0,1-up,-vup,u,T-i*dt,.8f,2,dt);
      assert(fabsf(u)<=.80001f && fabsf(u-old)<=.02001f);
      plant(&p,&v,u,tau,dt);history[i+1]=p;
    }
    printf("delayed range tau %.2f: error %.5fm, vz %.5fm/s\n",(double)tau,(double)p,(double)v);
    assert(fabsf(p)<.015f && fabsf(v)<.08f);
  }
}
static float exact_eta(float distance,float v,float command,float tau)
{
  float lo=0,hi=20;
  for(unsigned i=0;i<30;++i) {
    float t=.5f*(lo+hi);
    float travel=command*t+(v-command)*tau*(1-expf(-t/tau));
    if(travel<distance) lo=t;else hi=t;
  }
  return .5f*(lo+hi);
}
static void learned_horizontal_eta(void)
{
  VisionApproach s={0};float p[3]={0},v[3]={0},goal[3]={4,0,0};
  assert(vision_approach_target(&s,p,goal,v));
  for(unsigned i=0;i<50;++i) {
    vision_approach_step(&s,p,v,6,6,60,6,40,.01f);
    /* Learning ETA must not turn into a horizontal speed reduction. */
    assert(fabsf(s.velocity[0]-fminf(6,(i+1)*.6f))<.0001f);
    plant(&p[0],&v[0],s.velocity[0],.55f,.01f);
  }
  vision_approach_step(&s,p,v,6,6,60,6,40,.01f);
  float truth=exact_eta(4-p[0],v[0],6,.55f);
  float fixed=exact_eta(4-p[0],v[0],6,.15f);
  assert(s.horizontal_response_samples>5 && s.horizontal_response_s>.4f);
  printf("horizontal lag learned %.3fs: predicted %.3fs, true %.3fs, old %.3fs\n",
      (double)s.horizontal_response_s,(double)s.height_plan.eta,(double)truth,(double)fixed);
  assert(fabsf(s.height_plan.eta-truth)<.5f*fabsf(fixed-truth));
}
static void near_observation_and_continuity(void)
{
  VisionHeightEstimate height={0};
  assert(!vision_height_observe(&height,-.75f,8,1,1000000000));
  assert(!vision_height_observe(&height,-.85f,4,1,1050000000));
  assert(!vision_height_observe(&height,-.87f,2.1f,1,1100000000));
  assert(vision_height_observe(&height,-.86f,2,.3f,1150000000));
  assert(height.down==-.86f && height.confidence==1);
  uint32_t samples=height.samples;float saved=height.down;
  assert(!vision_height_observe(&height,-2,1,1,1200000000));
  assert(height.samples==samples && height.down==saved);
  assert(!vision_height_observe(&height,-2.01f,1,1,1250000000));
  assert(vision_height_observe(&height,-2.02f,1,1,1300000000));
  assert(height.down==-2.01f);
  saved=height.down;
  assert(!vision_height_observe(&height,-.95f,1,1,2000000000));
  assert(height.window_count==1 && height.down==saved);

  /* A shrinking scheduler period must not reset the quintic or turn a new
     near endpoint into a jump in the executed height reference. */
  VisionHeightPlan plan={0};float command=0,elapsed=0;
  for(unsigned i=0;i<16;++i) {
    float dt=i<4?.05f:.02f,T=.8f-elapsed;
    command=vision_height_velocity(&plan,-.15f,0,0,command,T,2,5,dt);
    elapsed+=dt;
    float u=elapsed/.8f;
    float expected=-.15f*u*u*u*(10+u*(-15+6*u));
    assert(fabsf(plan.reference_down-expected)<.00001f);
  }
  float old_height=plan.reference_down,old_v=plan.path_velocity,old_a=plan.path_accel;
  vision_height_velocity(&plan,-.27f,0,0,command,.8f-elapsed,2,5,.00001f);
  assert(fabsf(plan.reference_down-old_height)<.00002f);
  assert(fabsf(plan.path_velocity-old_v)<.0001f);
  assert(fabsf(plan.path_accel-old_a)<.002f);
  assert(fabsf(plan.reference_down+.27f)>.05f);
  puts("PASS: latest valid estimate at all distances, distance score, loss/reacquisition and continuous variable-period reference");
}
static void feasibility_and_period(void)
{
  VisionHeightPlan plan={0};
  vision_height_velocity(&plan,1,0,0,0,2,2,3,.02f);
  assert(fabsf(plan.required_jerk-7.5f)<.001f);
  assert(isfinite(plan.predicted_arrival_error));
  plan=(VisionHeightPlan){0};
  vision_height_velocity(&plan,.5f,0,0,0,.15f,.2f,.5f,.02f);
  assert(plan.flags&HEIGHT_JERK_LIMIT);
  assert(plan.flags&HEIGHT_SPEED_LIMIT);
  assert(plan.flags&HEIGHT_ACCEL_LIMIT);
  assert(plan.predicted_arrival_error>.48f && plan.predicted_arrival_error<=.5f);
  VisionApproach s={.phase=APPROACH_FLYING,.target={10,0,0}};
  float p[3]={0};uint32_t previous=201;
  for(unsigned i=0;i<=100;++i) {
    p[0]=i*.1f;
    uint32_t period=vision_approach_period_ms(&s,p,200);
    assert(period>=20 && period<=previous);previous=period;
  }
  p[0]=4;assert(vision_approach_period_ms(&s,p,50)==50);
  p[0]=6;assert(vision_approach_period_ms(&s,p,50)==35);
  p[0]=8;assert(vision_approach_period_ms(&s,p,50)==20);
  s.phase=APPROACH_BRAKING;assert(vision_approach_period_ms(&s,p,50)==20);
  s.phase=APPROACH_DONE;assert(vision_approach_period_ms(&s,p,50)==50);
  puts("PASS: exact jerk extrema, bounded-command residual prediction and monotonically faster distance-based scheduling");
}
static void stationary_profile(void)
{
  for(unsigned model=0;model<3;++model) for(unsigned sign=0;sign<2;++sign) {
    VisionHeightPlan plan={0};float p=sign?-.8f:.8f,v=sign?-.25f:.25f,u=v;
    const float dt=.02f,limit=.8f,accel=2,tau=.1f+.05f*model;
    float goal=sign?-.601f:.601f;
    for(unsigned i=0;i<500;++i) {
      if(i==25) goal=sign?-1.006f:1.006f;
      if(i==80) goal=sign?-.72f:.72f; /* reverse during a live reference */
      float old=u,oldref=plan.reference_down,oldv=plan.path_velocity;
      u=vision_height_hold_velocity(&plan,goal,p,v,u,limit,accel,dt);
      assert(isfinite(plan.eta) && plan.eta<20);
      assert(fabsf(u)<=limit+.00001f && fabsf(u-old)<=accel*dt+.00001f);
      assert(plan.required_speed<=limit+.001f || (plan.flags&HEIGHT_SPEED_LIMIT));
      if(i) {
        assert(fabsf(plan.reference_down-oldref)<=limit*dt+.0001f);
        assert(fabsf(plan.path_velocity-oldv)<=accel*dt+.0001f);
      }
      assert(fabsf(plan.path_velocity)<=limit+.0001f);
      assert(fabsf(plan.path_accel)<=accel+.0001f);
      plant(&p,&v,u,tau,dt);
    }
    assert(fabsf(goal-p)<.005f && fabsf(v)<.02f);
    assert(fabsf(plan.path_velocity)<.0001f && fabsf(plan.path_accel)<.0001f);
  }
  VisionHeightStability stable={0};
  assert(!vision_height_stable(&stable,1000,1,1,1,0,.05f,.1f,300u));
  for(unsigned t=1050;t<=1250;t+=50) assert(!vision_height_stable(&stable,t,1,1,1,0,.05f,.1f,300u));
  assert(!vision_height_stable(&stable,1300,1,1.2f,1,0,.05f,.1f,300u)); /* new valid goal breaks window */
  assert(!stable.active);
  assert(!vision_height_stable(&stable,1350,1,1.2f,1.2f,0,.05f,.1f,300u));
  assert(!vision_height_stable(&stable,1650,1,1.2f,1.2f,0,.05f,.1f,300u)); /* missed feedback interval */
  for(unsigned t=1700;t<=1950;t+=50) assert(!vision_height_stable(&stable,t,1,1.2f,1.2f,0,.05f,.1f,300u));
  assert(vision_height_stable(&stable,2000,1,1.2f,1.2f,0,.05f,.1f,300u));
  VisionHeightPlan plan={0};float p=0,v=0,u=0,goal=0;
  uint32_t seed=7;
  for(unsigned i=0;i<1500;++i) {
    if(i<500 && i%5==0) {
      seed=1664525u*seed+1013904223u;
      goal=((float)(seed%2401)-1200)*.001f;
    }
    float old=u;
    u=vision_height_hold_velocity(&plan,goal,p,v,u,.8f,2,.02f);
    assert(isfinite(plan.eta) && plan.eta<20);
    assert(fabsf(plan.path_velocity)<=.8001f && fabsf(plan.path_accel)<=2.0001f);
    assert(fabsf(u-old)<=.04001f);
    plant(&p,&v,u,.15f,.02f);
  }
  assert(fabsf(goal-p)<.005f && fabsf(v)<.02f);
  puts("PASS: free-duration profiles at 100/150/200ms plant response, target jumps/reversal, bounded reference and output, measured stability resets");
}
static void unsync_00016_observation_replay(void)
{
  /* UNSYNC_00016.CSV: first snapshot of each of the 3 fused image frames.
     These are already exposure-rotated D observations, NOT current AGL.
     Replay only observation adoption; the 5Hz CSV cannot reconstruct the
     full-rate attitude/range/LOCAL_POSITION history or a new real flight. */
  const float raw_d[]={-.839f,-.499f,-1.109f};
  const float distance[]={5.138f,5.044f,2.919f};
  const uint64_t image[]={28457139080ULL,28673230320ULL,29707444840ULL};
  VisionHeightEstimate estimate={0};
  for(unsigned i=0;i<3;++i) {
    assert(!vision_height_observe(&estimate,raw_d[i],distance[i],1,image[i]));
  }
  assert(estimate.samples==0 && estimate.rejected==3);
  assert(estimate.window_count==1); /* >300ms gap clears earlier candidates */
  puts("PASS: sparse inconsistent UNSYNC_00016 heights cannot establish a trusted height");
}
static void configurable_stability(void)
{
  VisionHeightStability s={0};
  /* Actual error 6.25cm, speed .125m/s: defaults must block completion. */
  assert(!vision_height_stable(&s,1000,1,1.0625f,1,.125f,.05f,.10f,300u));
  assert(!s.active);
  /* Height is inclusive; speed is strict. User values change the decision. */
  assert(!vision_height_stable(&s,1050,1,1.0625f,1,.125f,.0625f,.125f,300u));
  assert(!s.active);
  for(unsigned t=1100;t<1400;t+=50)
    assert(!vision_height_stable(&s,t,1,1.0625f,1,.125f,.0625f,.2f,300u));
  assert(vision_height_stable(&s,1400,1,1.0625f,1,.125f,.0625f,.2f,300u));
  assert(!vision_height_stable(&s,1450,1,1,1,0,NAN,.2f,300u) && !s.active);
  s=(VisionHeightStability){0};
  for(unsigned t=2000;t<2750;t+=50)
    assert(!vision_height_stable(&s,t,1,1,1,0,.05f,.1f,750u));
  assert(vision_height_stable(&s,2750,1,1,1,0,.05f,.1f,750u));
  s=(VisionHeightStability){0};
  assert(!vision_height_stable(&s,3000,0,1,1,0,.05f,.1f,0));
  assert(vision_height_stable(&s,3050,1,1,1,0,.05f,.1f,0));
  s=(VisionHeightStability){0};
  for(unsigned t=0;t<10000;t+=100)
    assert(!vision_height_stable(&s,UINT32_MAX-500u+t,1,1,1,0,.05f,.1f,10000u));
  assert(vision_height_stable(&s,UINT32_MAX-500u+10000u,1,1,1,0,.05f,.1f,10000u));
  puts("PASS: configurable measured height/speed thresholds, inclusive height and strict speed boundary, invalid threshold reset");
}
int main(void)
{
  stationary_profile();unsync_00016_observation_replay();configurable_stability();
  measured_catchup();delayed_range_feedback();learned_horizontal_eta();
  near_observation_and_continuity();feasibility_and_period();
  puts("PASS: deadline-driven measured-state catchup, realistic range latency and independent learned horizontal ETA");
}
