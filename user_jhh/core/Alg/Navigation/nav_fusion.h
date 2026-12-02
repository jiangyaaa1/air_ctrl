#ifndef NAV_FUSION_H
#define NAV_FUSION_H
#include <stdint.h>

#define NAV_HISTORY_SIZE 128u
#define NAV_IMAGE_MAX_AGE_NS 300000000LL
#define NAV_SYNC_TIMEOUT_NS 3000000000LL

enum { NAV_OK, NAV_NO_SYNC, NAV_IMAGE_TIME, NAV_NO_ATTITUDE,
       NAV_NO_POSITION, NAV_BAD_VECTOR, NAV_BEFORE_GATE, NAV_DUPLICATE,
       NAV_TARGET_LOST };
enum { NAV_SYNC_ACCEPTED, NAV_SYNC_BAD_REPLY, NAV_SYNC_RTT, NAV_SYNC_JITTER };

/* All time offsets are remote clock minus STM32's extended monotonic clock.
 * Nanosecond units do not imply nanosecond timestamp accuracy (HAL tick: 1 ms). */
typedef struct {
  int64_t offset_ns, pending_ns, last_good_ns, best_rtt_ns;
  uint32_t samples, rejected;
  uint32_t last_reject; /* enum NAV_SYNC_*; zero after an accepted sample */
  /* Latest request/reply, including rejected replies; ns, each clock as named. */
  int64_t request_ns, echo_ns, remote_rx_ns, remote_tx_ns, reply_local_ns;
  int64_t last_rtt_ns, last_offset_ns; /* last_rtt_ns=-1 if timestamps invalid */
} NavClock;
typedef struct {
  uint32_t px4_requests, px4_replies, px4_accepted, px4_wrong_target;
  uint32_t px4_peer_requests, attitude_frames, position_frames, gyro_frames;
  /* Reply target fields are diagnostic only: PX4 1.14--1.17 can leave them
   * uninitialised. A selected source + pending ts1 + RTT identifies a reply. */
  uint32_t px4_compat_accepted, px4_unmatched_echo, px4_other_source;
  uint32_t px4_reply_target_system, px4_reply_target_component, px4_reply_wire_len;
  uint32_t px4_reply_echo_matched;
  int64_t px4_reply_tc1_ns, px4_reply_ts1_ns, px4_reply_local_ns;
  uint32_t old_tick_count;
} NavDiagnostics;
extern NavDiagnostics g_nav_diag;
typedef struct { int64_t ns; float q[4], rates[3]; } NavAttitude;
typedef struct { int64_t ns; float p[3], v[3]; } NavPosition;
typedef struct {
  uint32_t sequence, status;
  uint64_t camera_image_ns;
  int64_t local_now_ns, image_local_ns, image_px4_ns;
  int64_t attitude_before_ns, attitude_after_ns, position_before_ns, position_after_ns;
} NavAttempt;
typedef struct {
  int64_t image_local_ns, image_px4_ns;
  float q[4], rates[3], position_at_image[3];
  float relative_at_image[3], target_ned[3], relative_now[3];
} NavSolution;
typedef struct {
  NavClock px4_clock, camera_clock;
  NavAttitude attitudes[NAV_HISTORY_SIZE];
  NavPosition positions[NAV_HISTORY_SIZE];
  uint32_t attitude_head, attitude_count, position_head, position_count;
  uint32_t status, fused, rejected_samples;
  uint32_t attitude_boot_ms, position_boot_ms;
  uint64_t imu_time_usec;
  float gyro_rad_s[3];
  float camera_translation[3], camera_forward[3];
  uint8_t mount_valid;
  NavSolution last;
  NavAttempt attempt; /* latest attempt, also retained when fusion fails */
} NavFusion;
extern NavFusion g_nav_fusion;
/* Separate from FlightConfig: does not change the existing Web/SWD ABI. */
typedef struct { uint32_t yaw_enabled; float yaw_rate_limit_rad_s; } NavTrackingConfig;
extern volatile NavTrackingConfig g_nav_tracking_config;

void nav_init(void);
/* Main flight task only; successive NEW samples must be <2^31 ms apart.
 * Old/duplicate tick snapshots do not advance the clock or its baseline. */
int64_t nav_now_ns(uint32_t tick_ms);
void nav_reset_px4(void);
void nav_reset_camera(void);
int nav_clock_valid(const NavClock *clock, int64_t now);
void nav_sync_begin(NavClock *clock, int64_t now);
int nav_sync_finish(NavClock *clock, int64_t echo, int64_t remote_rx,
                    int64_t remote_tx, int64_t now);
int nav_mount(const float translation[3], const float forward[3]);
void nav_attitude(uint32_t boot_ms, const float rpy[3], const float rates[3], int64_t now);
void nav_position(uint32_t boot_ms, const float p[3], const float v[3], int64_t now);
void nav_gyro(uint64_t time_usec, const float gyro[3]);
int64_t nav_sample_ns(uint32_t boot_ms,int64_t now);
int nav_attitude_at(int64_t px4_ns,float q[4],float rates[3]);
int nav_position_at(int64_t px4_ns,float p[3]);
int nav_velocity_at(int64_t px4_ns,float v[3]);
/* Trapezoidal integral of measured world up velocity (-NED vz). Gaps >120ms
 * fail; at most 60ms of held last measured speed covers the delivery tail. */
int nav_vertical_motion(int64_t from_px4_ns,int64_t to_px4_ns,
                         float *delta_up,float *end_vup);
int nav_fuse(uint64_t image_camera_ns, const float frd[3], int64_t now, NavSolution *out);
int nav_fuse_exposure(int64_t image_local_ns,const float frd[3],int64_t now,NavSolution *out);
void nav_rotate(const float q[4], const float v[3], float out[3]);
/* OpenCV optical XYZ -> aligned FLU -> installation Rz*Ry*Rx + translation
 * (both in FLU) -> body FRD, for the existing PX4 NED navigation boundary. */
int nav_camera_to_body(const float optical[3],const float mount_rpy[3],
                        const float translation_flu[3],float body_frd[3]);
void nav_body_flu_to_enu(const float body_to_ned_q[4],const float flu[3],float enu[3]);
float nav_yaw_step(float current, float desired, float max_step);
void nav_format_u64(char out[21], uint64_t value);
void nav_format_i64(char out[22], int64_t value);
#endif
