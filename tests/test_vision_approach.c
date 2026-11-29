#include "vision_approach.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static float length(const float v[3])
{ return hypotf(hypotf(v[0],v[1]),v[2]); }
static void run(float distance,float cruise,float terminal,float lag)
{
  VisionApproach s={0};float p[3]={0},v[3]={0},goal[3]={distance,0,0};
  vision_approach_target(&s,p,goal,v);
  float crossing_speed=-1,previous=0;
  for(unsigned i=0;i<12000;++i) {
    vision_approach_step(&s,p,cruise,terminal,1,.6f,1.5f,.01f);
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
  vision_approach_step(&s,p,cruise,terminal,1,.6f,1.5f,.01f);
  assert(s.velocity[0]>0); /* explicit new target starts the next pass */
}
int main(void)
{
  run(3,1,1,0);run(3,1,.4f,.08f);run(4,1,2,.08f);run(.05f,1,2,0);run(3,1,0,0);
  VisionApproach braking={.target={1,0,0},.velocity={.5f,0,0},.phase=APPROACH_BRAKING};
  float bp[3]={1.1f,0,0},bg[3]={3,0,0},bv[3]={0};
  vision_approach_target(&braking,bp,bg,bv);
  assert(braking.phase==APPROACH_BRAKING && braking.target[0]==1);
  VisionApproach s={0};float p[3]={0},goal[3]={0,2,-2},v[3]={0};
  vision_approach_target(&s,p,goal,v);
  for(unsigned i=0;i<500;++i) {
    float old[3]={s.velocity[0],s.velocity[1],s.velocity[2]};
    vision_approach_step(&s,p,2,2,1,.6f,1.5f,.02f);
    float delta[3];for(unsigned k=0;k<3;++k) delta[k]=s.velocity[k]-old[k];
    assert(length(delta)<=.02001f && fabsf(s.velocity[2])<=.60001f);
  }
  assert(s.velocity[1]>0 && s.velocity[2]<0); /* up/right XYZ trajectory */
  puts("PASS: terminal speed, acceleration bounds, zero-speed stop, vertical limit, crossing and repeat approaches");
}
