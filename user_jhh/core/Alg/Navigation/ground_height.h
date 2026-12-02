#ifndef GROUND_HEIGHT_H
#define GROUND_HEIGHT_H
#include <stdint.h>

#define GROUND_HEIGHT_HISTORY 64u
#define GROUND_HEIGHT_PREDICT_NS 250000000LL
/* Below this downward projection (~87.1deg tilt), the ray is effectively
 * horizontal. Actual sensor min/max/quality checks remain independent. */
#define GROUND_HEIGHT_MIN_COS 0.05f
/* FRD translation from body origin to DOWNWARD range sensor, metres.
 * Zero means height at its mounting point; calibrate all three axes to
 * report body-origin AGL. This is NOT the camera's 50mm translation. */
#ifndef RANGE_SENSOR_X_M
#define RANGE_SENSOR_X_M 0.0f
#endif
#ifndef RANGE_SENSOR_Y_M
#define RANGE_SENSOR_Y_M 0.0f
#endif
#ifndef RANGE_SENSOR_Z_M
#define RANGE_SENSOR_Z_M 0.0f
#endif
enum { GROUND_HEIGHT_OK, GROUND_HEIGHT_NO_TIME, GROUND_HEIGHT_NO_ATTITUDE,
       GROUND_HEIGHT_TILT, GROUND_HEIGHT_OUTLIER, GROUND_HEIGHT_STALE,
       GROUND_HEIGHT_BAD_RANGE };
typedef struct { int64_t ns; float up, velocity; } GroundHeightSample;
typedef struct {
  GroundHeightSample history[GROUND_HEIGHT_HISTORY];
  uint32_t head,count,accepted,rejected,status;
  float raw_up,tilt_cos;
} GroundHeight;

/* q is the body->NED attitude AT THE RANGE SAMPLE TIME, not receive time.
 * The ray must be body-down and the observed floor level/unobstructed. */
int ground_height_observe(GroundHeight *s,int64_t ns,float range,
                          const float q[4],float max_accel);
int ground_height_observe_mounted(GroundHeight *s,int64_t ns,float range,
                                   const float q[4],float max_accel,
                                   const float translation_frd[3]);
/* Range-only diagnostic/model helper. Flight control and image conversion
 * use flight_height_at(), which integrates measured PX4 velocity history.
 * This helper's range-difference speed is NOT flight-control feedback. */
int ground_height_at(const GroundHeight *s,int64_t ns,float *up,float *velocity);
#endif
