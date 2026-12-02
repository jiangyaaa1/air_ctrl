#include "vision_servo.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void independent_yaw(void)
{
  /* Independent yaw neither needs depth nor invokes translation planning. */
  float yaw=0,limit=.785398163f;
  for(unsigned i=0;i<20;++i) {
    float old=yaw;
    yaw=vision_servo_yaw_step(yaw,.8f,limit,.05f);
    assert(yaw>0 && yaw<=limit && fabsf(yaw-old)<=.078541f);
  }
  assert(fabsf(yaw-limit)<.00001f);
  for(unsigned i=0;i<40;++i)
    yaw=vision_servo_yaw_step(yaw,-.8f,limit,.05f);
  assert(fabsf(yaw+limit)<.00001f);
  for(unsigned i=0;i<20;++i)
    yaw=vision_servo_yaw_step(yaw,.005f,limit,.05f);
  assert(yaw==0);
  assert(vision_servo_yaw_step(.1f,NAN,limit,.05f)==0);
  assert(vision_servo_yaw_step(.1f,.2f,INFINITY,.05f)==0);
  assert(vision_servo_yaw_step(.1f,.2f,limit,0)==0);
}

int main(void)
{
  independent_yaw();
  VisionServoLimits l={.15f,.3f,.3f,.785398163f,.5f,.8f};
  VisionServoCommand c={0};
  assert(vision_servo_step(&c,.1f,-.1f,2,&l,.05f));
  assert(c.forward>0 && c.down<0 && c.yaw_rate>0);
  c=(VisionServoCommand){0};
  assert(vision_servo_step(&c,-.1f,.1f,2,&l,.05f));
  assert(c.forward>0 && c.down>0 && c.yaw_rate<0);
  c=(VisionServoCommand){0};
  assert(vision_servo_step(&c,.5f,.5f,2,&l,.05f));
  assert(c.forward==0 && c.down>0 && c.yaw_rate>0);
  c=(VisionServoCommand){0};
  assert(vision_servo_step(&c,0,0,.15f,&l,.05f));
  assert(c.forward==0 && c.down==0 && c.yaw_rate==0);
  /* Zero reserves no gap; a small positive depth must not reduce pursuit speed. */
  l.stop_distance=0;
  c.forward=l.forward_speed;
  const float depths[]={5,.5f,.15f,.01f,.001f};
  for(unsigned i=0;i<sizeof(depths)/sizeof(depths[0]);++i) {
    assert(vision_servo_step(&c,0,0,depths[i],&l,.05f));
    assert(c.forward==l.forward_speed);
  }
  l.stop_distance=.15f;
  assert(vision_servo_step(&c,0,0,.15001f,&l,.05f));
  assert(c.forward==l.forward_speed); /* no anticipatory braking */
  assert(vision_servo_step(&c,0,0,.15f,&l,.05f));
  assert(c.forward<l.forward_speed); /* brake only after the boundary */
  l.stop_distance=10;c=(VisionServoCommand){0};
  assert(vision_servo_step(&c,0,0,10,&l,.05f));assert(c.forward==0);
  assert(vision_servo_step(&c,0,0,11,&l,.05f));assert(c.forward>0);
  l.stop_distance=.15f;
  c=(VisionServoCommand){1,1,1};
  assert(!vision_servo_step(&c,NAN,0,2,&l,.05f));
  assert(c.forward==0 && c.down==0 && c.yaw_rate==0);

  /* Closed-loop check with velocity/turn lag and a camera 10 cm above the
     body. No early braking means the stop boundary will be overshot. */
  l.stop_distance=.5f;
  float x=0,y=0,z=-1,yaw=0,vf=0,vd=0,yr=0;
  const float tx=2,ty=.4f,tz=-1,dt=.05f;
  c=(VisionServoCommand){0};
  for(unsigned i=0;i<1000;++i) {
    float dx=tx-x,dy=ty-y;
    float depth=cosf(yaw)*dx+sinf(yaw)*dy;
    float right=-sinf(yaw)*dx+cosf(yaw)*dy;
    float down=tz-(z-.1f);
    assert(depth>.08f);
    VisionServoCommand old=c;
    assert(vision_servo_step(&c,right/depth,down/depth,depth,&l,dt));
    assert(c.forward>=0 && c.forward<=l.forward_speed+.00001f);
    assert(fabsf(c.down)<=l.vertical_speed+.00001f);
    assert(fabsf(c.yaw_rate)<=l.yaw_rate_limit+.00001f);
    assert(fabsf(c.forward-old.forward)<=l.forward_accel*dt+.00001f);
    vf+=(c.forward-vf)*.25f;vd+=(c.down-vd)*.25f;yr+=(c.yaw_rate-yr)*.25f;
    x+=cosf(yaw)*vf*dt;y+=sinf(yaw)*vf*dt;z+=vd*dt;yaw+=yr*dt;
  }
  float dx=tx-x,dy=ty-y,depth=cosf(yaw)*dx+sinf(yaw)*dy;
  float ex=(-sinf(yaw)*dx+cosf(yaw)*dy)/depth,ey=(tz-(z-.1f))/depth;
  assert(depth>.20f && depth<l.stop_distance && fabsf(ex)<.02f && fabsf(ey)<.02f);
  assert(c.forward==0 && vf<.00001f);
  printf("PASS: constant pursuit speed at all positive depths, directions, limits, centering, stop; simulated stop boundary %.3f m, final depth %.3f m, image errors %.4f %.4f\n",l.stop_distance,depth,ex,ey);
}
