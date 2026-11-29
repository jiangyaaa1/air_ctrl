#ifndef VISION_APPROACH_H
#define VISION_APPROACH_H
#include <stdint.h>
enum { APPROACH_IDLE, APPROACH_FLYING, APPROACH_BRAKING, APPROACH_DONE };
typedef struct {
  float target[3], direction[3], velocity[3]; /* absolute local NED, m, m/s */
  uint32_t phase;
} VisionApproach;
/* Returns 1 when the new world target is accepted, 0 during braking. */
int vision_approach_target(VisionApproach *s, const float position[3],
                            const float target[3], const float velocity[3]);
void vision_approach_step(VisionApproach *s, const float position[3],
                          float cruise, float terminal, float accel,
                          float vertical_speed, float vertical_accel, float dt);
#endif
