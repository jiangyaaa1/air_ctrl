/* 参数模块：SWD 参数快照、完整性校验和任务配置更新。 */
#include "flight_internal.h"

/* SWD writes this RAM config while the CPU runs. Odd seq means incomplete. */
volatile uint32_t g_flight_config_seq = 0;
/* The web bridge increments this only after a confirmed, disarmed landing. */
volatile uint32_t g_flight_resume_request = 0;
volatile uint32_t g_flight_build_id = FLIGHT_BUILD_ID;
volatile FlightConfig g_flight_config = FLIGHT_CONFIG_DEFAULTS;
void flight_config_load(FlightApp *a)
{
  uint32_t before = g_flight_config_seq;
  FlightConfig next;
  if (before & 1u) return;
  __asm__ volatile ("" ::: "memory");
  next = g_flight_config;
  __asm__ volatile ("" ::: "memory");
  if (before != g_flight_config_seq || !flight_config_valid(&next))
    return;
  if (next.target_x_m != a->config.target_x_m ||
      next.target_y_m != a->config.target_y_m ||
      next.target_up_m != a->config.target_up_m ||
      next.extra_count != a->config.extra_count ||
      memcmp(next.extra_waypoints, a->config.extra_waypoints,
             sizeof(next.extra_waypoints)) != 0 ||
      memcmp(next.waypoint_actions, a->config.waypoint_actions,
             sizeof(next.waypoint_actions)) != 0) {
    a->landed_at_ms = 0;
    a->vision_route_complete = 0u;
    a->vision_control_active = 0u;
    if (a->origin_frozen) a->bench_route_changed = 1u;
  }
  /* A new completion condition starts a fresh measured-stability window
     without resetting the route or the executing height reference. */
  if(next.vision_height_tolerance_m!=a->config.vision_height_tolerance_m ||
     next.vision_height_stable_speed_m_s!=a->config.vision_height_stable_speed_m_s ||
     next.vision_height_stable_ms!=a->config.vision_height_stable_ms)
    a->height_align_stability=(VisionHeightStability){0};
  /* Never mix calibration/time domains or differently sized windows. Keep
     the last confirmed goal and the executing trajectory across tuning. */
  if(memcmp(&next.cam_tx_m,&a->config.cam_tx_m,
       sizeof(next)-offsetof(FlightConfig,cam_tx_m))!=0) {
    a->approach.height.window_count=a->approach.height.window_head=0;
    a->approach.height.window_image_ns=0;
    a->height_align_stability=(VisionHeightStability){0};
  }
  /* The visual-only Z correction must not clear live ground feedback. */
  if(next.rf_tx_m!=a->config.rf_tx_m || next.rf_ty_m!=a->config.rf_ty_m)
    a->ground_height=(GroundHeight){0};
  a->config = next;
  a->config_valid = 1u;
  if (a->waypoint_index > a->config.extra_count)
    a->waypoint_index = a->config.extra_count;
  a->config_applied_seq = before;
}

