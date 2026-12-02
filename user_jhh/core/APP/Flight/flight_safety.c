/* 飞行保护模块：起飞确认、姿态/定位/测距一致性与故障状态。 */
#include "flight_internal.h"

void flight_takeoff_begin(FlightApp *a, uint32_t now, float target_up)
{
  a->takeoff_pending = a->config.takeoff_confirmation_enabled &&
                       target_up - a->height_agl >= TAKEOFF_CLEARANCE_M;
  a->takeoff_started_ms = now;
  a->airborne_since_ms = 0u;
  a->airborne_range_ms = 0u;
  a->takeoff_origin_z = a->z;
  a->takeoff_origin_agl=a->height_agl;
  takeoff_profile_begin(&a->takeoff_profile,a->height_agl,target_up);
  a->setpoint_up=a->height_agl;
  a->setpoint_vup=a->setpoint_aup=0;
  /* Keep XY locked until near the takeoff target, capped at 0.8 m for
     higher waypoints. */
  a->takeoff_release_height_m = fminf(TAKEOFF_STABLE_CLEARANCE_M,
      fmaxf(TAKEOFF_CLEARANCE_M,
            target_up - a->height_agl - a->config.arrival_z_m));
  a->takeoff_hold_x = a->x - a->home_x;
  a->takeoff_hold_y = a->y - a->home_y;
  a->ground_range_valid = a->range_valid &&
      flight_data_fresh(now, a->range_ms, TAKEOFF_RANGE_FRESH_MS) &&
      a->range_m <= 0.50f;
  a->ground_range_m = a->height_agl;
  a->setpoint_x = a->takeoff_hold_x;
  a->setpoint_y = a->takeoff_hold_y;
  a->setpoint_vx = a->setpoint_vy = 0.0f;
  a->setpoint_ax = a->setpoint_ay = 0.0f;
}

void flight_takeoff_update(FlightApp *a, uint32_t now)
{
  if (!a->takeoff_pending) return;
  float height = a->height_agl-a->takeoff_origin_agl;
  float clearance = a->height_agl-a->ground_range_m;
  int confirmed = a->ground_range_valid && a->range_valid &&
      flight_data_fresh(now, a->range_ms, TAKEOFF_RANGE_FRESH_MS) &&
      flight_data_fresh(now, a->landed_state_ms, 1500u) &&
      a->landed_state == 2u &&
      clearance >= a->takeoff_release_height_m &&
      height >= a->takeoff_release_height_m &&
      fabsf(clearance - height) <= TAKEOFF_HEIGHT_TOLERANCE_M &&
      hypotf(a->vx, a->vy) <= TAKEOFF_STABLE_VXY_M_S &&
      a->height_ready && fabsf(a->height_vup) <= TAKEOFF_STABLE_VZ_M_S;
  if (!confirmed) {
    a->airborne_since_ms = 0u;
    a->airborne_range_ms = 0u;
    return;
  }
  if (a->airborne_since_ms == 0u) {
    a->airborne_since_ms = now;
    a->airborne_range_ms = a->range_ms;
  }
  if ((uint32_t)(now - a->airborne_since_ms) >= TAKEOFF_CONFIRM_MS &&
      a->range_ms != a->airborne_range_ms) {
    a->takeoff_pending = 0u;
  }
}

static int safety_estimate_ok(const FlightApp *a, uint32_t now)
{
  /* PX4's ESTIMATOR_STATUS does not always set ATTITUDE bit 0. Attitude
     is checked separately, not inferred from that bit. AGL alone does not
     establish the local-Z state used by our absolute NED position target. */
  uint16_t f = a->estimator_flags;
  return flight_data_fresh(now, a->estimator_ms, SAFETY_ESTIMATOR_MS) &&
      (f & 6u) == 6u && (f & 24u) && (f & 32u) && !(f & (128u | 2048u));
}

static int safety_range_ok(const FlightApp *a, uint32_t now)
{
  return a->range_valid && flight_data_fresh(now, a->range_ms, SAFETY_RANGE_MS);
}

static int safety_attitude_ok(const FlightApp *a, uint32_t now)
{
  /* Body-down dot world-down = cos(roll)*cos(pitch). This is TOTAL tilt,
     not separate roll/pitch limits. The old 0.8214 constant was ~34.77deg
     despite its incorrect "25 degrees" comment. */
  float limit_cos=cosf(a->config.safety_tilt_limit_deg*.017453292519943295f);
  return flight_data_fresh(now, a->attitude_ms, SAFETY_ATTITUDE_MS) &&
      cosf(a->roll) * cosf(a->pitch) >= limit_cos;
}

void flight_safety_ground(FlightApp *a, uint32_t now)
{
  a->safety_wait = 0u;
  a->safety_height_wait=0u;
  a->safety_height_since_ms=a->safety_height_hard_since_ms=0u;
  a->safety_height_recover_since_ms=a->safety_height_samples=0u;
  a->safety_height_wait_since_ms=0u;
  /* Capture an aligned height baseline while disarmed. The AGL task waits
     for a qualified height/baseline before motion; no PX4 parameters change. */
  if (!a->ready_since_ms) a->ready_since_ms = now;
  if (!safety_attitude_ok(a, now) || !safety_range_ok(a, now) || !a->height_ready) return;
  /* Capture before arming, never learn a new baseline while airborne. */
  const GroundHeightSample *height=&a->ground_height.history[
      (a->ground_height.head+GROUND_HEIGHT_HISTORY-1u)%GROUND_HEIGHT_HISTORY];
  float position[3];
  if(!nav_position_at(height->ns,position)) return;
  a->safety_ground_range = height->up;
  a->safety_reference_z = position[2];
  a->safety_reference_valid = 1u;
  a->range_sensor_locked = 1u;
}

void flight_safety_stop(FlightApp *a, uint32_t reason, uint32_t now)
{
  if (a->safety_fault) return;
  a->safety_fault = reason; a->safety_fault_ms = now;
  a->terminal = a->landing = 1u;
  a->land_request_ms = 0u;
  a->resume_after_land = 0u;
  /* No position stream, rearm, resume or hot-config recovery after this.
     Let main flush the old DMA queue before sending Land on the NEXT tick. */
}

void flight_safety_monitor(FlightApp *a, uint32_t now)
{
  if (!safety_estimate_ok(a, now)) {
    if (!a->safety_estimate_bad_since_ms) a->safety_estimate_bad_since_ms = now;
    /* Healthy-flight logs also contain short validity-flag interruptions.
       Pause trajectory progression immediately, but do not turn one status
       update into an abrupt mode change. Range checks remain independent. */
    if (!flight_data_fresh(now, a->estimator_ms, SAFETY_ESTIMATOR_MS) ||
        now - a->safety_estimate_bad_since_ms >= SAFETY_ESTIMATE_BAD_MS) {
      flight_safety_stop(a, FLIGHT_FAULT_ESTIMATOR, now); return;
    }
  } else {
    a->safety_estimate_bad_since_ms = 0u;
  }
  if (!safety_attitude_ok(a, now)) {
    flight_safety_stop(a, FLIGHT_FAULT_ATTITUDE_LOST, now); return;
  }
  if (!a->safety_reference_valid || !safety_range_ok(a, now)) {
    flight_safety_stop(a, FLIGHT_FAULT_RANGE_LOST, now); return;
  }
  if(!a->height_ready) {
    if(!a->height_wait_since_ms) a->height_wait_since_ms=now;
    a->safety_wait=11u;
    if(now-a->height_wait_since_ms>=SAFETY_RANGE_MS)
      flight_safety_stop(a,FLIGHT_FAULT_RANGE_LOST,now);
    return;
  }
  a->height_wait_since_ms=0;
  if(a->safety_wait==11u) a->safety_wait=0u;
  const GroundHeightSample *height=&a->ground_height.history[
      (a->ground_height.head+GROUND_HEIGHT_HISTORY-1u)%GROUND_HEIGHT_HISTORY];
  if(height->ns==a->height_safety_seen_ns) return;
  float position[3];
  if(!nav_position_at(height->ns,position)) return;
  a->height_safety_seen_ns=height->ns;
  a->safety_range_seen_ms=a->range_ms;
  uint32_t height_ms=(uint32_t)(height->ns/1000000LL);
  float distance = height->up;
  a->safety_range_up = distance - a->safety_ground_range;
  float local_up = a->safety_reference_z - position[2];
  float velocity[3];
  if(!nav_velocity_at(height->ns,velocity)) return;
  a->safety_height_error = a->safety_range_up - local_up;
  /* Compare the two independent height measurements without treating the
     configured waypoint altitude as a reason to request Land. */
  float error=fabsf(a->safety_height_error);
  int inconsistent = error > SAFETY_HEIGHT_ERROR_M;
  if (inconsistent) {
    if (!a->safety_height_since_ms) a->safety_height_since_ms = now;
    ++a->safety_height_samples;
    if(!a->safety_height_wait) a->safety_height_wait_since_ms=now;
    a->safety_height_wait=1u;
    a->safety_height_recover_since_ms=0u;
  } else {
    /* The violation timer measures CONTINUOUS error above .35 m, not the
       whole pause. The uploaded flight landed at .256 m because the old
       timer kept running after the measurements were already recovering. */
    a->safety_height_since_ms=a->safety_height_samples=0u;
    if(a->safety_height_wait) {
      /* Hysteresis and distinct flight_data_fresh range samples prevent a single good
         measurement from restarting climb or repeatedly resetting the timer. */
      if(error<=SAFETY_HEIGHT_RECOVER_M) {
        if(!a->safety_height_recover_since_ms) a->safety_height_recover_since_ms=now;
        if(now-a->safety_height_recover_since_ms>=SAFETY_CONFIRM_MS) {
          a->safety_height_wait=0u;
          a->safety_height_since_ms=a->safety_height_samples=0u;
          a->safety_height_recover_since_ms=0u;
          a->safety_height_wait_since_ms=0u;
        }
      } else a->safety_height_recover_since_ms=0u;
    }
  }
  if(error>SAFETY_HEIGHT_HARD_M) {
    if(!a->safety_height_hard_since_ms) a->safety_height_hard_since_ms=now;
  } else a->safety_height_hard_since_ms=0u;
  if(a->safety_height_wait) {
    a->safety_wait=10u;
    uint32_t timeout=a->takeoff_pending ? TAKEOFF_HEIGHT_SETTLE_MS : SAFETY_CONFIRM_MS;
    if((inconsistent && a->safety_height_samples>=2u &&
        now-a->safety_height_since_ms>=timeout) ||
       (a->safety_height_hard_since_ms &&
        now-a->safety_height_hard_since_ms>=SAFETY_CONFIRM_MS) ||
       (now-a->safety_height_wait_since_ms>=SAFETY_HEIGHT_WAIT_MAX_MS)) {
      flight_safety_stop(a,FLIGHT_FAULT_HEIGHT_DISAGREEMENT,now);return;
    }
  } else if(a->safety_wait==10u) a->safety_wait=0u;
  if (a->safety_previous_range_ms) {
    uint32_t dt = height_ms - a->safety_previous_range_ms;
    if (dt >= 150u && dt <= SAFETY_RANGE_MS) {
      float dr = distance - a->safety_previous_range;
      float mean_vz = 0.5f * (velocity[2] + a->safety_previous_vz);
      int opposite = (dr > 0.10f && mean_vz > 0.30f) ||
                     (dr < -0.10f && mean_vz < -0.30f);
      if (opposite) {
        if (!a->safety_direction_since_ms) a->safety_direction_since_ms = now;
        ++a->safety_direction_samples;
        if (a->safety_direction_samples >= 2u &&
            now - a->safety_direction_since_ms >= SAFETY_CONFIRM_MS)
          flight_safety_stop(a, FLIGHT_FAULT_VERTICAL_DIRECTION, now);
      } else {
        a->safety_direction_since_ms = a->safety_direction_samples = 0u;
      }
    }
  }
  /* Accumulate a trend over >=150 ms even if the sensor runs at 50 Hz. */
  if (!a->safety_previous_range_ms ||
      (uint32_t)(height_ms - a->safety_previous_range_ms) >= 150u) {
    a->safety_previous_range_ms = height_ms;
    a->safety_previous_range = distance;
    a->safety_previous_vz = velocity[2];
  }
}

