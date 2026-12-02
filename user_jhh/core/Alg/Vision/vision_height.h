#ifndef VISION_HEIGHT_H
#define VISION_HEIGHT_H
#include <stdint.h>

/* Diagnostic threshold only; command speed/acceleration remain hard limits. */
#define VISION_HEIGHT_JERK_DIAGNOSTIC_M_S3 200.0f
#define VISION_HEIGHT_WINDOW_MAX 9u
typedef enum {
  OBS_VALID=0, REJECT_TIME_OUT_OF_RANGE, REJECT_HIGH_PITCH_RATE,
  REJECT_DIST_OUT_OF_RANGE, REJECT_GATE_OUTLIER,
  REJECT_INCONSISTENT_FRAME, REJECT_TERMINAL_LOCK, REJECT_BAD_OBSERVATION,
  REJECT_DUPLICATE_FRAME
} VisionRejectReason;
enum { HOVER_ALIGN=0, HEIGHT_APPROACH, TERMINAL_LOCK };
typedef struct {
  uint32_t frames,window_gap_ms;
  float span_m,pitch_rate_limit,min_distance,max_distance,gate_half_m;
  uint32_t gate_enabled;
} VisionHeightFilterConfig;

/* All heights/velocities here use local NED down-positive metres and m/s.
 * Confidence is a bounded observation score, not a calibrated probability. */
typedef struct {
  float raw_down, down, distance, gain, confidence;
  float candidate_down;
  uint64_t image_ns;
  uint32_t samples, rejected, candidate_count;
  float window[VISION_HEIGHT_WINDOW_MAX],base_down,initial_distance;
  uint64_t seen_image_ns,window_image_ns;
  uint32_t window_head,window_count,phase,base_valid,reject_reason;
  uint32_t rejected_by_reason[REJECT_DUPLICATE_FRAME+1];
} VisionHeightEstimate;

enum {
  HEIGHT_NO_ETA = 1u, HEIGHT_SPEED_LIMIT = 2u,
  HEIGHT_ACCEL_LIMIT = 4u, HEIGHT_COMMAND_LIMIT = 8u,
  HEIGHT_DELAY_GUARD = 16u, HEIGHT_JERK_LIMIT = 32u,
  HEIGHT_HOLD_BRAKING = 64u
};
typedef struct {
  float eta, reference_velocity, required_speed, required_accel;
  float zero_effort_error; /* target - (measured position + measured velocity*T) */
  uint32_t flags;
  /* Continuous quintic reference, retained across target/ETA updates. */
  float reference_down, path_velocity, path_accel;
  float required_accel_min, required_accel_max, command_accel;
  float tracking_accel,tracking_horizon;
  float measurement_delay_s; /* caller: range age + nominal speed-filter delay */
  uint32_t initialized;
  float required_jerk;
  float predicted_arrival_error; /* bounded-command 150ms response model, D */
  float hold_remaining,hold_goal,hold_speed,hold_accel;
  float hold_path_goal;
  uint32_t hold_mode,hold_braking;
} VisionHeightPlan;

typedef struct { uint32_t since_ms,last_ms,active; } VisionHeightStability;

/* New exposure frames only. Confirm a sliding-window median; rejected frames
 * never replace the last confirmed height. Distances are HORIZONTAL metres. */
int vision_height_observe(VisionHeightEstimate *s, float down, float distance,
                          float quality, uint64_t image_ns);
int vision_height_observe_filtered(VisionHeightEstimate *s,float down,float distance,
                                    float quality,uint64_t image_ns,float pitch_rate,
                                    const VisionHeightFilterConfig *config);
void vision_height_reject(VisionHeightEstimate *s,VisionRejectReason reason);
/* One-way lock within a round. Caller uses age of last CONFIRMED exposure. */
int vision_height_terminal_update(VisionHeightEstimate *s,float distance,
                                   uint32_t confirmed_age_ms,float blind_distance,
                                   uint32_t loss_lock_ms);
/* Continuous quintic reference ending at the latest goal with zero vertical
 * speed/acceleration. Replans from the retained reference; measured state
 * closes the tracking loop. A zero-initialized plan starts from measured state.
 * Infeasibility is reported; this function NEVER changes horizontal speed. */
float vision_height_velocity(VisionHeightPlan *plan, float target_down,
                             float measured_down, float measured_v,
                             float previous_command, float eta,
                             float speed_limit, float accel_limit, float dt);
/* Stationary alignment: choose duration from vertical limits, retain the
 * reference state across new goals and stop with zero reference v/a. */
float vision_height_hold_velocity(VisionHeightPlan *plan,float target_down,
                                  float measured_down,float measured_v,
                                  float previous_command,float speed_limit,
                                  float accel_limit,float dt);
int vision_height_stable(VisionHeightStability *s,uint32_t now,int valid,
                         float target,float measured,float velocity,
                         float height_tolerance,float stable_speed,uint32_t stable_ms);
#endif
