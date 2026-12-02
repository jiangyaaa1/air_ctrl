#include "vision_approach.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static float length(const float v[3])
{ return hypotf(hypotf(v[0],v[1]),v[2]); }
static void lateral_feedback(void)
{
  /* Identical physical situations rotated through NED must give identical
     course-relative corrections, including east-facing and reversed flight. */
  for(int heading=-180;heading<=180;heading+=45) {
    float angle=heading*.01745329252f,fn=cosf(angle),fe=sinf(angle);
    float p[3]={0},v[3]={0},goal[3]={5*fn,5*fe,0};VisionApproach s={0};
    assert(vision_approach_target(&s,p,goal,v));
    /* Target changes sides near the end of the approach. The reference
       direction stays fixed; the actual saved target is not offset. */
    p[0]=4*fn;p[1]=4*fe;
    goal[0]=5*fn-.4f*fe;goal[1]=5*fe+.4f*fn;
    v[0]=.4f*fe;v[1]=-.4f*fn; /* leftward drift, target on the right */
    assert(vision_approach_target(&s,p,goal,v));
    assert(fabsf(s.reference[0]-fn)<.00001f && fabsf(s.reference[1]-fe)<.00001f);
    for(unsigned i=0;i<100;++i) {
      float old[3]={s.velocity[0],s.velocity[1],s.velocity[2]};
      vision_approach_step(&s,p,v,1,1,1,.6f,1.5f,.02f);
      float change[3];for(unsigned k=0;k<3;++k) change[k]=s.velocity[k]-old[k];
      assert(length(change)<=.02001f && length(s.velocity)<=1.00001f);
    }
    assert(-fe*s.velocity[0]+fn*s.velocity[1]>.7f);
    for(unsigned k=0;k<3;++k) assert(s.target[k]==goal[k]);

    /* Preserve the current user setting: measured-velocity damping is zero. */
    goal[0]=5*fn;goal[1]=5*fe;
    assert(vision_approach_target(&s,p,goal,v));
    v[0]=-.4f*fe;v[1]=.4f*fn;
    for(unsigned i=0;i<100;++i)
      vision_approach_step(&s,p,v,1,1,1,.6f,1.5f,.02f);
    assert(fabsf(-fe*s.velocity[0]+fn*s.velocity[1])<.0001f);
  }
  /* Closed loop with 120 ms velocity response, an initial left offset and
     leftward drift. Check recovery in the approach, not just command signs. */
  VisionApproach s={0};float p[3]={0},v[3]={.8f,-.12f,0},goal[3]={5,0,0};
  assert(vision_approach_target(&s,p,goal,v));p[1]=-.09f;
  int corrected=0;
  for(unsigned i=0;i<1000 && s.phase==APPROACH_FLYING;++i) {
    vision_approach_step(&s,p,v,1,1,1,.6f,1.5f,.02f);
    assert(length(s.velocity)<=1.00001f);
    for(unsigned k=0;k<3;++k) {
      v[k]+=(s.velocity[k]-v[k])*(.02f/.12f);p[k]+=.02f*v[k];
    }
    if(v[1]>.1f) corrected=1;
  }
  assert(corrected && fabsf(p[1])<.03f);
  printf("PASS: rotated cross-track feedback, preserved zero-damping setting, fixed reference and target; lag-model final lateral error %.4f m\n",p[1]);
}
static void run(float distance,float cruise,float terminal,float lag)
{
  VisionApproach s={0};float p[3]={0},v[3]={0},goal[3]={distance,0,0};
  vision_approach_target(&s,p,goal,v);
  float crossing_speed=-1,previous=0;
  for(unsigned i=0;i<12000;++i) {
    vision_approach_step(&s,p,v,cruise,terminal,1,.6f,1.5f,.01f);
    assert(fabsf(s.velocity[0]-previous)<=.01001f);
    assert(s.velocity[0]>=-0.00001f);previous=s.velocity[0];
    float old=p[0];
    v[0]+=fminf(1,.01f/fmaxf(.01f,lag))*(s.velocity[0]-v[0]);
    p[0]+=.01f*v[0];
    if(old<distance && p[0]>=distance && crossing_speed<0) crossing_speed=v[0];
    if(s.phase==APPROACH_DONE) break;
  }
  assert(s.phase==APPROACH_DONE);
  if(terminal>0) assert(crossing_speed>=0);
  else { assert(fabsf(p[0]-distance)<.02f);crossing_speed=v[0]; }
  if(distance>=2 && terminal>0) assert(fabsf(crossing_speed-terminal)<.09f);
  if(distance<.1f) assert(crossing_speed<.5f); /* insufficient acceleration distance */
  printf("crossing: distance=%.2f cruise=%.2f target=%.2f lag=%.2f actual=%.3f\n",
         distance,cruise,terminal,lag,crossing_speed);
  float replacement[3]={p[0]+10,0,0};
  vision_approach_target(&s,p,replacement,v);
  assert(s.phase==APPROACH_FLYING && s.target[0]==replacement[0]);
  vision_approach_step(&s,p,v,cruise,terminal,1,.6f,1.5f,.01f);
  assert(s.velocity[0]>0); /* explicit new target starts the next pass */
}
static void height_estimation(void)
{
  VisionHeightEstimate far={0},close={0};
  for(unsigned i=0;i<3;++i) {
    uint64_t image=1000000000ULL+i*50000000ULL;
    assert(vision_height_observe(&far,-1,5,1,image)==(i==2));
    assert(vision_height_observe(&close,-1,1,1,image)==(i==2));
  }
  assert(close.confidence==1 && close.confidence>far.confidence);
  assert(close.down==-1 && far.down==-1);
  float down=close.down;uint32_t samples=close.samples;
  assert(!vision_height_observe(&close,-4,1,1,1150000000));
  assert(!vision_height_observe(&close,NAN,1,1,1200000000));
  assert(!vision_height_observe(&close,-4,.2f,1,1250000000));
  assert(close.down==down && close.samples==samples);
  assert(!vision_height_observe(&close,-1.15f,1,1,2000000000));
  assert(!vision_height_observe(&close,-1.16f,1,1,2050000000));
  assert(vision_height_observe(&close,-1.17f,1,1,2100000000));
  assert(close.down==-1.16f);
  puts("PASS: median confirmation, distance confidence, invalid/outlier persistence and fresh-window reacquisition");
}
static void height_prediction(void)
{
  VisionHeightPlan plan={0};
  float cmd=vision_height_velocity(&plan,-.1f,0,.1f,.1f,.4f,.6f,1.5f,.02f);
  assert(fabsf(plan.required_accel-4.582502f)<.001f);
  assert(fabsf(plan.required_accel_min+4.582502f)<.001f);
  assert(fabsf(plan.required_accel_max-4.082564f)<.001f);
  assert(plan.flags&HEIGHT_ACCEL_LIMIT);
  assert(fabsf(cmd-.1f)<=1.5f*.02f+.00001f);
  /* End-to-end vertical response: starts descending, must arrive 10cm up
     with near-zero vertical speed. Use measured state + a 120ms lag model. */
  for(unsigned scenario=0;scenario<3;++scenario) {
    plan=(VisionHeightPlan){0};
    float T=scenario==0?1.5f:3.0f,goal=scenario==2?.1f:-.1f;
    float p=0,v=scenario==2?-.1f:.1f,command=v;
    for(unsigned i=0;i<(unsigned)(T*100);++i) {
      float old=command;
      command=vision_height_velocity(&plan,goal,p,v,command,T-i*.01f,.6f,1.5f,.01f);
      assert(fabsf(command)<=.60001f && fabsf(command-old)<=.01501f);
      v+=(command-v)*(.01f/.12f);p+=v*.01f;
    }
    assert(fabsf(p-goal)<.01f && fabsf(v)<.06f);
    printf("height lag simulation: horizon %.2fs, end error %.4fm, vertical speed %.4fm/s\n",T,(double)(goal-p),(double)v);
  }
  cmd=vision_height_velocity(&plan,-1,0,0,0,0,.6f,1.5f,.02f);
  assert(plan.flags&HEIGHT_NO_ETA);assert(isfinite(cmd) && cmd<0);
  puts("PASS: quintic arrival, infeasibility reporting, vertical-only fallback, independent command limits");
}
static void independent_height_control(void)
{
  VisionApproach low={0},high={0};float p[3]={0},v[3]={0};
  float a[3]={4,0,0},b[3]={4,0,-2};
  assert(vision_approach_target(&low,p,a,v));assert(vision_approach_target(&high,p,b,v));
  /* Infeasible vertical demand must NEVER lower/raise the horizontal plan. */
  for(unsigned i=0;i<100;++i) {
    vision_approach_step(&low,p,v,6,6,6,.6f,1.5f,.02f);
    vision_approach_step(&high,p,v,6,6,6,.2f,.5f,.02f);
    assert(fabsf(low.velocity[0]-high.velocity[0])<.00001f);
    assert(fabsf(low.velocity[1]-high.velocity[1])<.00001f);
    assert(fabsf(high.velocity[2])<=.20001f);
  }
  assert(high.height_plan.flags&(HEIGHT_SPEED_LIMIT|HEIGHT_ACCEL_LIMIT));
  assert(fabsf(high.velocity[0]-6)<.0001f); /* no hidden 1.5m/s^2 planar cap */
  p[0]=4.01f;v[2]=-.3f;
  vision_approach_step(&high,p,v,6,6,6,.2f,.5f,.02f);
  assert(high.phase==APPROACH_BRAKING);
  assert(fabsf(high.crossing_height_error+2)<.00001f);
  assert(fabsf(high.crossing_vertical_speed+.3f)<.00001f);
  puts("PASS: vertical infeasibility leaves horizontal speed unchanged, horizontal crossing records altitude miss");
}
static void height_goal_changes(void)
{
  /* A goal/ETA update must preserve the current reference p/v/a. Check
     at a tiny timestep so a restart at the new goal cannot hide in dt. */
  VisionHeightPlan plan={0};float cmd=0;
  for(unsigned i=0;i<50;++i)
    cmd=vision_height_velocity(&plan,-.1f,0,0,cmd,3-i*.01f,1,3,.01f);
  float pos=plan.reference_down,v=plan.path_velocity,a=plan.path_accel;
  vision_height_velocity(&plan,-.25f,0,0,cmd,1.8f,1,3,.00001f);
  assert(fabsf(plan.reference_down-pos)<.00001f);
  assert(fabsf(plan.path_velocity-v)<.0001f);
  assert(fabsf(plan.path_accel-a)<.001f);

  /* Latest height moves upward OR reverses direction after reacquisition.
     ETA changes once, then counts down: don't postpone the deadline. */
  for(unsigned scenario=0;scenario<4;++scenario) {
    plan=(VisionHeightPlan){0};
    float p=0,measured_v=.1f,command=measured_v,goal=-.1f;
    float end=3,lag=scenario<2?.12f:.20f;
    for(unsigned i=0;i<(unsigned)(end*100);++i) {
      if(i==100) { goal=(scenario%2)? .1f:-.25f;end=3.3f; }
      float old=command;
      command=vision_height_velocity(&plan,goal,p,measured_v,command,
          end-i*.01f,.8f,2,.01f);
      assert(fabsf(command-old)<=.02001f && fabsf(command)<=.80001f);
      measured_v+=(command-measured_v)*(.01f/lag);p+=measured_v*.01f;
    }
    printf("updated goal: %.3fm, lag %.2fs, error %.5fm, speed %.5fm/s\n",
        (double)goal,(double)lag,(double)(p-goal),(double)measured_v);
    assert(fabsf(p-goal)<.01f && fabsf(measured_v)<.06f);
    assert(fabsf(plan.reference_down-goal)<.00001f);
    assert(fabsf(plan.path_velocity)<.00001f && fabsf(plan.path_accel)<.00001f);
  }
  /* Rest-to-rest 1m/2s quintic: peak speed 1.875*e/T, accel 10/sqrt(3)*e/T². */
  plan=(VisionHeightPlan){0};
  vision_height_velocity(&plan,1,0,0,0,2,2,3,.01f);
  assert(fabsf(plan.required_speed-.9375f)<.0001f);
  assert(fabsf(plan.required_accel-1.4433757f)<.0001f);
  /* Very late, physically impossible updates: keep commands finite/bounded
     and report limits, rather than claiming arrival can still be guaranteed. */
  plan=(VisionHeightPlan){0};cmd=0;
  for(unsigned i=0;i<100;++i) {
    float old=cmd,eta=i%2 ? .001f:2;
    cmd=vision_height_velocity(&plan,i%2 ? -2:1,0,0,cmd,eta,.6f,1.5f,.05f);
    assert(isfinite(cmd) && fabsf(cmd)<=.60001f && fabsf(cmd-old)<=.07501f);
    assert(isfinite(plan.reference_down) && isfinite(plan.path_accel));
    if(i%2) assert(plan.flags&HEIGHT_ACCEL_LIMIT);
  }
  vision_height_velocity(&plan,-1,0,0,cmd,NAN,.6f,1.5f,.05f);
  assert(plan.flags&HEIGHT_NO_ETA);assert(!plan.initialized);
  puts("PASS: goal/ETA updates preserve reference continuity and reach latest endpoint; exact speed/accel extrema");
}
static void combined_arrival_simulation(void)
{
  float horizontal_at_crossing=0;
  for(unsigned scenario=0;scenario<4;++scenario) {
    VisionApproach s={0};float p[3]={0},v[3]={0,0,.1f};
    float target[3]={4,0,scenario==0?-.1f:scenario==1?.1f:scenario==2?-.2f:-1};
    assert(vision_approach_target(&s,p,target,v));
    uint32_t infeasible=0;
    for(unsigned i=0;i<1000 && s.phase==APPROACH_FLYING;++i) {
      vision_approach_step(&s,p,v,6,6,6,.6f,1.5f,.01f);
      infeasible|=s.height_plan.flags;
      for(unsigned k=0;k<3;++k) {
        v[k]+=(s.velocity[k]-v[k])*(.01f/.12f);
        p[k]+=.01f*v[k];
      }
    }
    assert(s.phase==APPROACH_BRAKING);
    assert(fabsf(v[0]-6)<.1f);
    if(!scenario) horizontal_at_crossing=v[0];
    else assert(fabsf(v[0]-horizontal_at_crossing)<.00001f);
    if(scenario<3) {
      assert(fabsf(s.crossing_height_error)<.01f);
      assert(fabsf(s.crossing_vertical_speed)<.08f);
    } else {
      /* Deliberately impossible height change: report the miss and limits,
         while still preserving the identical horizontal speed plan. */
      assert(fabsf(s.crossing_height_error)>.3f);
      assert(infeasible&(HEIGHT_ACCEL_LIMIT|HEIGHT_SPEED_LIMIT));
    }
    printf("combined lag model: target D %.2fm, crossing error %.4fm, vertical speed %.4fm/s, horizontal speed %.3fm/s\n",
        (double)target[2],(double)s.crossing_height_error,
        (double)s.crossing_vertical_speed,(double)v[0]);
  }
}
int main(void)
{
  height_estimation();height_prediction();height_goal_changes();independent_height_control();
  combined_arrival_simulation();
  lateral_feedback();
  run(3,1,1,0);run(3,1,.4f,.08f);run(4,1,2,.08f);run(.05f,1,2,0);run(3,1,0,0);
  VisionApproach braking={.target={1,0,0},.velocity={.5f,0,0},.phase=APPROACH_BRAKING};
  float bp[3]={1.1f,0,0},bg[3]={3,0,0},bv[3]={0};
  vision_approach_target(&braking,bp,bg,bv);
  assert(braking.phase==APPROACH_BRAKING && braking.target[0]==1);
  VisionApproach s={0};float p[3]={0},goal[3]={0,2,-2},v[3]={0};
  vision_approach_target(&s,p,goal,v);
  for(unsigned i=0;i<500;++i) {
    float old[3]={s.velocity[0],s.velocity[1],s.velocity[2]};
    vision_approach_step(&s,p,v,2,2,1,.6f,1.5f,.02f);
    float delta[3];for(unsigned k=0;k<3;++k) delta[k]=s.velocity[k]-old[k];
    assert(hypotf(delta[0],delta[1])<=.02001f);
    assert(fabsf(delta[2])<=.03001f && fabsf(s.velocity[2])<=.60001f);
  }
  assert(s.velocity[1]>0 && s.velocity[2]<0); /* up/right XYZ trajectory */
  puts("PASS: terminal speed, acceleration bounds, zero-speed stop, vertical limit, crossing and repeat approaches");
}
