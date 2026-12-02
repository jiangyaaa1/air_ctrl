#ifndef TAKEOFF_PROFILE_H
#define TAKEOFF_PROFILE_H
#include <stdint.h>

#define TAKEOFF_JERK_M_S3 1.0f

/* Bits 1/4 belonged to the removed reference-lead constraint. */
enum { TAKEOFF_PROFILE_BRAKE=2u,TAKEOFF_PROFILE_PAUSED=8u };
typedef struct {
  float height,velocity,accel; /* AGL metres; UP positive */
  uint32_t active,flags;
} TakeoffProfile;

void takeoff_profile_begin(TakeoffProfile *s,float measured_height,float target);
/* Jerk/acceleration/speed bounded online ascent. Only the target altitude caps
 * reference height; measured height/velocity also trigger final braking. */
void takeoff_profile_step(TakeoffProfile *s,float measured_height,float measured_vup,
                          float target,float speed_limit,float accel_limit,
                          float jerk_limit,float dt);
#endif
