#include "ground_height.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void quaternion(float r,float p,float y,float q[4])
{
  float cr=cosf(r/2),sr=sinf(r/2),cp=cosf(p/2),sp=sinf(p/2),cy=cosf(y/2),sy=sinf(y/2);
  q[0]=cr*cp*cy+sr*sp*sy;q[1]=sr*cp*cy-cr*sp*sy;
  q[2]=cr*sp*cy+sr*cp*sy;q[3]=cr*cp*sy-sr*sp*cy;
}
int main(void)
{
  GroundHeight s={0};float q[4],up,v;
  /* Known level floor at a fixed 1.2m body height. Yaw must not affect
     vertical projection. Full roll AND pitch must both be compensated. */
  int64_t stamp=1000000000LL;
  for(int roll=-45;roll<=45;roll+=15) for(int pitch=-45;pitch<=45;pitch+=15)
    for(int yaw=-180;yaw<=180;yaw+=45) {
      float r=roll*.01745329252f,p=pitch*.01745329252f;
      quaternion(r,p,yaw*.01745329252f,q);stamp+=100000000;
      assert(ground_height_observe(&s,stamp,1.2f/(cosf(r)*cosf(p)),q,3));
      assert(ground_height_at(&s,stamp,&up,&v));
      assert(fabsf(up-1.2f)<.00001f && fabsf(v)<.0001f);
    }
  assert(s.count==GROUND_HEIGHT_HISTORY);
  quaternion(0,0,0,q);s=(GroundHeight){0};
  assert(ground_height_observe(&s,1000000000,1,q,3));
  assert(!ground_height_at(&s,1050000000,&up,&v)); /* one sample cannot invent speed */
  assert(ground_height_observe(&s,1100000000,1.02f,q,3));
  assert(ground_height_at(&s,1050000000,&up,&v));assert(fabsf(up-1.01f)<.00001f);
  assert(!ground_height_at(&s,900000000,&up,&v));
  assert(ground_height_at(&s,1200000000,&up,&v));assert(up>1.02f && up<1.04f);
  assert(!ground_height_at(&s,1400000000,&up,&v));
  assert(!ground_height_observe(&s,1200000000,2,q,3));assert(s.status==GROUND_HEIGHT_OUTLIER);
  assert(s.accepted==2 && s.rejected==1);
  quaternion(0,89*.01745329252f,0,q);
  assert(!ground_height_observe(&s,1300000000,3,q,3));assert(s.status==GROUND_HEIGHT_TILT);
  q[0]=NAN;assert(!ground_height_observe(&s,1300000000,3,q,3));
  assert(!ground_height_at(&s,1500000000,&up,&v)); /* rejects never renew age */
  quaternion(0,0,0,q);
  assert(ground_height_observe(&s,2000000000,1.1f,q,3));
  assert(s.count==1 && !ground_height_at(&s,2010000000,&up,&v));
  assert(ground_height_observe(&s,2100000000,1.1f,q,3));
  assert(ground_height_at(&s,2110000000,&up,&v));assert(fabsf(v)<.00001f);
  puts("PASS: full-attitude projection, yaw invariance, constant true height, history, bounded prediction, outliers and tilt validity");
}
