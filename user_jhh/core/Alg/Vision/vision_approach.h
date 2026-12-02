#ifndef VISION_APPROACH_H
#define VISION_APPROACH_H
#include <stdint.h>
#include "vision_height.h"
enum { APPROACH_IDLE, APPROACH_FLYING, APPROACH_BRAKING, APPROACH_DONE };
typedef struct {
  /* N/E: PX4 local NED; D: virtual datum home_z-AGL in FlightApp.
     Standalone algorithm requires position/target to share a vertical datum. */
  float target[3];
  float direction[3]; /* horizontal target-plane normal, NED; D is zero */
  float reference[2]; /* fixed horizontal approach direction, north/east */
  float velocity[3]; /* final commanded local NED velocity, m/s */
  VisionHeightEstimate height;
  VisionHeightPlan height_plan;
  float crossing_height_error, crossing_vertical_speed; /* down-positive */
  /* Learned horizontal velocity-loop lag, used by ETA ONLY. */
  float horizontal_response_s,previous_horizontal_measured[2];
  uint32_t horizontal_response_samples;
  uint8_t horizontal_measured_valid;
  uint32_t phase;
} VisionApproach;
/* Returns 1 when the new world target is accepted, 0 during braking. */
int vision_approach_target(VisionApproach *s, const float position[3],
                            const float target[3], const float velocity[3]);
/* Horizontal distance >=6m: base period; <=2m: 20ms, linear in between.
   Continue at 20ms through braking, then restore the ordinary period. */
uint32_t vision_approach_period_ms(const VisionApproach *s,const float position[3],
                                  uint32_t base_period_ms);
void vision_approach_step(VisionApproach *s, const float position[3],
                          const float measured_velocity[3],
                          float cruise, float terminal, float accel,
                          float vertical_speed, float vertical_accel, float dt);
#endif
