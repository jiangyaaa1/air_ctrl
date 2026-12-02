#include "vision_servo.h"
#include <math.h>
#include <string.h>

static float clamp(float x, float low, float high)
{ return fminf(high, fmaxf(low, x)); }
static float slew(float previous, float target, float step)
{ return previous + clamp(target - previous, -step, step); }

float vision_servo_yaw_step(float previous, float ex, float limit, float dt)
{
  if(!isfinite(previous) || !isfinite(ex) || fabsf(ex)>8.0f ||
     !isfinite(limit) || limit<0.0f || limit>1.570796327f ||
     !isfinite(dt) || dt<=0.0f || dt>0.2f) return 0.0f;
  float yaw=fabsf(ex)<=0.01f ? 0.0f : clamp(1.5f*atanf(ex),-limit,limit);
  return clamp(slew(previous,yaw,1.570796327f*dt),-limit,limit);
}

int vision_servo_step(VisionServoCommand *c, float ex, float ey, float depth,
                      const VisionServoLimits *l, float dt)
{
  if (!c) return 0;
  if (!l || !isfinite(ex) || !isfinite(ey) || !isfinite(depth) ||
      fabsf(ex) > 8.0f || fabsf(ey) > 8.0f || depth <= 0.0f || depth > 100.0f ||
      !isfinite(dt) || dt <= 0.0f || dt > 0.2f ||
      !isfinite(l->stop_distance) || l->stop_distance < 0.0f || l->stop_distance > 10.0f ||
      !isfinite(l->forward_speed) || l->forward_speed < 0.0f ||
      !isfinite(l->vertical_speed) || l->vertical_speed < 0.0f ||
      !isfinite(l->yaw_rate_limit) || l->yaw_rate_limit < 0.0f ||
      l->yaw_rate_limit > 1.570796327f ||
      !isfinite(l->forward_accel) || l->forward_accel <= 0.0f ||
      !isfinite(l->vertical_accel) || l->vertical_accel <= 0.0f) {
    memset(c, 0, sizeof(*c));
    return 0;
  }
  float down = fabsf(ey) <= 0.01f ? 0.0f :
      clamp(0.8f * ey * depth, -l->vertical_speed, l->vertical_speed);
  /* Center before advancing: full speed within ~3 degrees, stop advancing
     beyond ~11 degrees. Vertical corrections remain available throughout. */
  float alignment = clamp((0.20f - fmaxf(fabsf(ex), fabsf(ey))) / 0.15f, 0, 1);
  /* Keep the configured pursuit speed until the stop boundary is reached.
     Distance neither scales the speed nor starts braking ahead of it.
     Zero reserves no gap; image loss/freshness guards remain independent. */
  float forward = depth > l->stop_distance ? l->forward_speed * alignment : 0.0f;
  c->forward = slew(c->forward, forward, l->forward_accel * dt);
  c->down = slew(c->down, down, l->vertical_accel * dt);
  c->yaw_rate = vision_servo_yaw_step(c->yaw_rate,ex,l->yaw_rate_limit,dt);
  return 1;
}
