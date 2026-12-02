#ifndef VISION_SERVO_H
#define VISION_SERVO_H

/* Pure image-based controller. Inputs are current camera-frame errors, not
   an inertially reconstructed world position. Positive errors: right/down. */
typedef struct {
  float forward, down, yaw_rate;
} VisionServoCommand;

typedef struct {
  float stop_distance, forward_speed, vertical_speed, yaw_rate_limit;
  float forward_accel, vertical_accel;
} VisionServoLimits;

int vision_servo_step(VisionServoCommand *command, float image_x, float image_y,
                      float optical_depth, const VisionServoLimits *limits,
                      float dt);

/* Independent horizontal image centering; does not plan translation. */
float vision_servo_yaw_step(float previous, float image_x,
                            float yaw_rate_limit, float dt);

#endif
