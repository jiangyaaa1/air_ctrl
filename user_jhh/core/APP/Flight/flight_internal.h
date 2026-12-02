/* 飞行模块内部接口；业务调用请包含 flight_app.h。 */
#ifndef FLIGHT_INTERNAL_H
#define FLIGHT_INTERNAL_H

#include "flight_app.h"
#include "flight_config_generated.h"
#include "flight_config_validation.h"
#include "flight_build_id.h"
#include "mavlink_log.h"
#include "vision_uart_rx.h"
#include "main.h"
#include <math.h>
#include <string.h>

extern volatile uint32_t g_flight_build_id;

#define PHASE_FLYING 0u
#define PHASE_LANDING_TO_LOCK 1u
#define PHASE_REARM 2u
#define PHASE_WAIT_COMMAND 3u

/* The velocity feedforward may lead the measured along-track velocity by
   this much; the position setpoint has its own configurable lead limit. */
#define HORIZONTAL_SPEED_HEADROOM_M_S 1.0f
#define TAKEOFF_RANGE_FRESH_MS 1500u
#define TAKEOFF_CONFIRM_MS 500u
#define TAKEOFF_TIMEOUT_MS 20000u
#define TAKEOFF_CLEARANCE_M 0.20f
#define TAKEOFF_STABLE_CLEARANCE_M 0.80f
#define TAKEOFF_HEIGHT_TOLERANCE_M 0.20f
#define TAKEOFF_STABLE_VXY_M_S 0.35f
#define TAKEOFF_STABLE_VZ_M_S 0.20f

#define SAFETY_ESTIMATOR_MS 1500u
#define SAFETY_ATTITUDE_MS 500u
#define SAFETY_RANGE_MS 1500u
#define SAFETY_CONFIRM_MS 500u
#define SAFETY_ESTIMATE_BAD_MS 2000u
#define SAFETY_HEIGHT_ERROR_M 0.35f
#define SAFETY_HEIGHT_RECOVER_M 0.25f
#define SAFETY_HEIGHT_HARD_M 0.70f
#define TAKEOFF_HEIGHT_SETTLE_MS 2000u
#define SAFETY_HEIGHT_WAIT_MAX_MS 5000u

static inline int flight_data_fresh(uint32_t now, uint32_t last, uint32_t limit)
{ return last != 0u && (uint32_t)(now - last) <= limit; }

void flight_config_load(FlightApp *a);
int flight_route_is_flythrough(uint32_t action);
void flight_route_waypoint(const FlightConfig *c, uint32_t index,
                           float *x, float *y, float *up);
float flight_route_pass_speed(const FlightConfig *c, uint32_t index,
                              float accel, float speed_limit);
void flight_route_advance(FlightApp *a, const FlightConfig *c,
                               float accel, float speed_limit);
int flight_vision_raw_ready(FlightApp *a, uint32_t now);
/* 1: planar target accepted; height may independently retain its old goal. */
int flight_vision_accept_raw(FlightApp *a);
void flight_vision_height_goal(FlightApp *a,uint32_t now);
void flight_vision_yaw_command(FlightApp *a,uint32_t now);
void flight_vision_hold(FlightApp *a);
void flight_send_message(FlightApp *a, FlightSend send, uint8_t id,
                     uint8_t *payload, uint8_t len);
void flight_send_command(FlightApp *a, FlightSend send, uint16_t cmd, float p1, float p2);
void flight_navigation_service(FlightApp *a,uint32_t now,FlightSend send);
void flight_send_setpoint(FlightApp *a, uint32_t now, FlightSend send,
                     float relative_x, float relative_y, float relative_up);
void flight_request_attitude(FlightApp *a, uint32_t now, FlightSend send);
void flight_takeoff_begin(FlightApp *a, uint32_t now, float target_up);
void flight_takeoff_update(FlightApp *a, uint32_t now);
void flight_safety_ground(FlightApp *a, uint32_t now);
void flight_safety_stop(FlightApp *a, uint32_t reason, uint32_t now);
void flight_safety_monitor(FlightApp *a, uint32_t now);
void flight_height_update(FlightApp *a,uint32_t now);
int flight_height_at(const FlightApp *a,int64_t px4_ns,float *up,float *vup,
                     int64_t *range_ns);
void flight_height_align_begin(FlightApp *a);
void flight_height_align_step(FlightApp *a,uint32_t now,float dt);
float flight_height_down(const FlightApp *a);
float flight_height_hold_up(const FlightApp *a);

#endif
