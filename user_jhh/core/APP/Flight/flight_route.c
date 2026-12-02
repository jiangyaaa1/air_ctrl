/* 航点模块：航点坐标、通过速度约束与航点推进。 */
#include "flight_internal.h"

int flight_route_is_flythrough(uint32_t action)                                         //返回飞行通过||  飞行冲击跳过  ||  飞行冲击降落
{
  return action == FLIGHT_ACTION_FLY_THROUGH ||
         action == FLIGHT_ACTION_FLY_THROUGH_IMPACT_SKIP ||
         action == FLIGHT_ACTION_FLY_THROUGH_IMPACT_HOLD;
}

void flight_route_waypoint(const FlightConfig *c, uint32_t index,
                           float *x, float *y, float *up)                         //
{
  if (index == 0u) {
    *x = c->target_x_m; *y = c->target_y_m; *up = c->target_up_m;
  } else {
    const FlightWaypoint *wp = &c->extra_waypoints[index - 1u];
    *x = wp->x_m; *y = wp->y_m; *up = wp->up_m;
  }
}

/* Speed through a waypoint is limited by the turn needed to pass within the
   configured XY arrival radius, and by the distance available to brake for
   the following waypoint. A reverse or zero-length horizontal leg stops. */

float flight_route_pass_speed(const FlightConfig *c, uint32_t index,
                              float accel, float speed_limit)
{
  float next_speed = 0.0f;
  for (int32_t i = (int32_t)c->extra_count - 1; i >= (int32_t)index; --i) {
    float px = 0.0f, py = 0.0f, ignored;
    float x, y, nx, ny;
    flight_route_waypoint(c, (uint32_t)i, &x, &y, &ignored);
    flight_route_waypoint(c, (uint32_t)i + 1u, &nx, &ny, &ignored);
    float out_x = nx - x, out_y = ny - y;
    float out_len = hypotf(out_x, out_y);
    float reachable = sqrtf(next_speed * next_speed + 2.0f * accel * out_len);
    if (!flight_route_is_flythrough(c->waypoint_actions[i]) || out_len < 0.01f) {
      next_speed = 0.0f;
      continue;
    }
    if (i > 0)
      flight_route_waypoint(c, (uint32_t)i - 1u, &px, &py, &ignored);
    float in_x = x - px, in_y = y - py;
    float in_len = hypotf(in_x, in_y);
    if (in_len < 0.01f) {
      next_speed = 0.0f;
      continue;
    }
    float cosine = (in_x * out_x + in_y * out_y) / (in_len * out_len);
    cosine = fmaxf(-1.0f, fminf(1.0f, cosine));
    float corner_speed;
    if (cosine >= 0.9999f) corner_speed = speed_limit;
    else if (cosine <= -0.9999f) corner_speed = 0.0f;
    else {
      float tan_half = sqrtf((1.0f - cosine) / (1.0f + cosine));
      float radius = fminf(c->arrival_xy_m, c->horizontal_lead_m);
      corner_speed = sqrtf(accel * radius / tan_half);
    }
    next_speed = fminf(speed_limit,
                       fminf(corner_speed, reachable));
  }
  return next_speed;
}

void flight_route_advance(FlightApp *a, const FlightConfig *c,
                               float accel, float speed_limit)
{
  while (a->waypoint_index < c->extra_count &&
         flight_route_is_flythrough(c->waypoint_actions[a->waypoint_index])) {
    float x, y, up, px = 0.0f, py = 0.0f, ignored;
    flight_route_waypoint(c, a->waypoint_index, &x, &y, &up);
    if (a->waypoint_index > 0u)
      flight_route_waypoint(c, a->waypoint_index - 1u, &px, &py, &ignored);
    float dx = a->relative_x - x, dy = a->relative_y - y;
    float in_x = x - px, in_y = y - py;
    float in_len = hypotf(in_x, in_y);
    float xy_error = hypotf(dx, dy);
    float crossed = in_len > 0.01f ?
        (dx * in_x + dy * in_y) / in_len : -1.0f;
    float cross_track = in_len > 0.01f ?
        fabsf(dx * in_y - dy * in_x) / in_len : xy_error;
    float pass_speed = flight_route_pass_speed(c, a->waypoint_index, accel,
                                        speed_limit);
    if (fabsf(a->relative_up - up) >= c->arrival_z_m ||
        (xy_error >= c->arrival_xy_m &&
         !(crossed >= 0.0f && cross_track < c->arrival_xy_m)) ||
        hypotf(a->vx, a->vy) > pass_speed + 0.3f)
      break;
    ++a->waypoint_index;
    /* Keep the previous output velocity through a turn. The trajectory's
       single slew limiter, below, must also govern waypoint transitions. */
    a->landed_at_ms = 0u;
  }
}

