#include "nav_fusion.h"
#include <math.h>
#include <string.h>
#include <limits.h>

NavFusion g_nav_fusion;
NavDiagnostics g_nav_diag;
volatile NavTrackingConfig g_nav_tracking_config = {1u, 0.785398163f};
static uint32_t previous_ms;
static uint64_t extended_ms;

static int finite3(const float v[3])
{ return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]); }
static int64_t abs_ns(int64_t n) { return n < 0 ? -n : n; }
/* newlib-nano deliberately disables printf's long-long support. */
void nav_format_u64(char out[21], uint64_t value)
{
  char reverse[20];unsigned n=0;
  do { reverse[n++]=(char)('0'+value%10u);value/=10u; } while(value);
  for(unsigned i=0;i<n;++i) out[i]=reverse[n-i-1u];
  out[n]=0;
}
void nav_format_i64(char out[22], int64_t value)
{
  if(value<0) { out[0]='-';nav_format_u64(out+1,(uint64_t)(-(value+1))+1u); }
  else nav_format_u64(out,(uint64_t)value);
}

void nav_init(void)
{
  memset(&g_nav_fusion, 0, sizeof(g_nav_fusion));
  memset(&g_nav_diag, 0, sizeof(g_nav_diag));
  previous_ms = 0u; extended_ms = 0u;
  g_nav_fusion.status = NAV_NO_SYNC;
}

int64_t nav_now_ns(uint32_t ms)
{
  extended_ms += (uint32_t)(ms - previous_ms);
  previous_ms = ms;
  return (int64_t)extended_ms * 1000000LL;
}

void nav_reset_px4(void)
{
  memset(&g_nav_fusion.px4_clock, 0, sizeof(NavClock));
  g_nav_fusion.attitude_count = g_nav_fusion.position_count = 0;
  g_nav_fusion.imu_time_usec = 0;
  memset(g_nav_fusion.gyro_rad_s, 0, sizeof(g_nav_fusion.gyro_rad_s));
  g_nav_fusion.status = NAV_NO_SYNC;
}
void nav_reset_camera(void)
{
  memset(&g_nav_fusion.camera_clock, 0, sizeof(NavClock));
  g_nav_fusion.mount_valid = 0;
  g_nav_fusion.status = NAV_NO_SYNC;
}
int nav_clock_valid(const NavClock *c, int64_t now)
{ return c->samples >= 3u && now >= c->last_good_ns &&
         now - c->last_good_ns <= NAV_SYNC_TIMEOUT_NS; }

void nav_sync_begin(NavClock *c, int64_t now)
{
  if (c->last_good_ns && now - c->last_good_ns > NAV_SYNC_TIMEOUT_NS) c->samples = 0;
  c->pending_ns = now;
  c->request_ns = now;
}

int nav_sync_finish(NavClock *c, int64_t echo, int64_t t2, int64_t t3, int64_t t4)
{
  c->echo_ns=echo;c->remote_rx_ns=t2;c->remote_tx_ns=t3;c->reply_local_ns=t4;
  c->last_rtt_ns=-1;c->last_offset_ns=0;
  /* Bounds also prevent overflow in untrusted wire timestamps. */
  if (echo <= 0 || echo != c->pending_ns || t2 <= 0 || t3 < t2 ||
      t2 > INT64_MAX / 4 || t3 > INT64_MAX / 4 || t4 < echo ||
      t4 - echo > 100000000LL || t3 - t2 > t4 - echo) {
    c->last_reject=NAV_SYNC_BAD_REPLY;++c->rejected; return 0;
  }
  c->pending_ns = 0;
  int64_t rtt = (t4 - echo) - (t3 - t2);
  c->last_rtt_ns=rtt;
  c->last_offset_ns=((t2-echo)+(t3-t4))/2;
  if (rtt > 40000000LL) { c->last_reject=NAV_SYNC_RTT;++c->rejected; return 0; }
  int64_t offset = c->last_offset_ns;
  if (c->samples && abs_ns(offset - c->offset_ns) > 20000000LL) {
    /* A clock restart/jump invalidates the entire fusion until relocked. */
    c->samples = 0;
    if (c == &g_nav_fusion.px4_clock) {
      g_nav_fusion.attitude_count = g_nav_fusion.position_count = 0;
      g_nav_fusion.imu_time_usec = 0;
      memset(g_nav_fusion.gyro_rad_s, 0, sizeof(g_nav_fusion.gyro_rad_s));
    }
    if (c == &g_nav_fusion.camera_clock) g_nav_fusion.mount_valid = 0;
  }
  if (!c->samples) {
    c->offset_ns = offset; c->best_rtt_ns = rtt; c->samples = 1;
  } else {
    if (rtt > c->best_rtt_ns + 8000000LL ||
        (c->samples < 3u && abs_ns(offset - c->offset_ns) > 5000000LL)) {
      c->last_reject=NAV_SYNC_JITTER;++c->rejected; return 0;
    }
    /* Track drift, but don't let backlog samples pull the clock estimate. */
    c->offset_ns += (offset - c->offset_ns) / (c->samples < 3u ? 2 : 8);
    if (rtt < c->best_rtt_ns) c->best_rtt_ns = rtt;
    if (c->samples < UINT32_MAX) ++c->samples;
  }
  c->last_good_ns = t4;
  c->last_reject=NAV_SYNC_ACCEPTED;
  return 1;
}

int nav_mount(const float t[3], const float f[3])
{
  float n = f[0]*f[0] + f[1]*f[1] + f[2]*f[2];
  if (!finite3(t) || !finite3(f) || n < .99f || n > 1.01f ||
      fabsf(t[0]) > 2 || fabsf(t[1]) > 2 || fabsf(t[2]) > 2) return 0;
  memcpy(g_nav_fusion.camera_translation, t, 3*sizeof(float));
  memcpy(g_nav_fusion.camera_forward, f, 3*sizeof(float));
  g_nav_fusion.mount_valid = 1;
  return 1;
}

/* ATTITUDE and LOCAL_POSITION_NED have uint32 boot-ms clocks. Unwrap each
 * against the TIMESYNC PX4 clock; do not reinterpret receive time as sample time. */
static int64_t sample_ns(uint32_t ms, int64_t now)
{
  const NavClock *c = &g_nav_fusion.px4_clock;
  if (!nav_clock_valid(c, now)) return -1;
  int64_t remote_now = now + c->offset_ns;
  if (remote_now <= 0) return -1;
  int64_t remote_ms = remote_now / 1000000LL;
  int64_t time = (remote_ms + (int32_t)(ms - (uint32_t)remote_ms)) * 1000000LL;
  if (time > remote_now + 10000000LL || remote_now - time > 1000000000LL) return -1;
  return time;
}

static void quaternion(const float r[3], float q[4])
{
  float cr=cosf(r[0]/2),sr=sinf(r[0]/2),cp=cosf(r[1]/2),sp=sinf(r[1]/2);
  float cy=cosf(r[2]/2),sy=sinf(r[2]/2);
  q[0]=cr*cp*cy+sr*sp*sy; q[1]=sr*cp*cy-cr*sp*sy;
  q[2]=cr*sp*cy+sr*cp*sy; q[3]=cr*cp*sy-sr*sp*cy;
}
void nav_attitude(uint32_t ms, const float rpy[3], const float rates[3], int64_t now)
{
  NavFusion *n=&g_nav_fusion;
  int64_t time=sample_ns(ms,now);
  if (time < 0 || !finite3(rpy) || !finite3(rates)) { ++n->rejected_samples; return; }
  if (n->attitude_count && time <= n->attitudes[(n->attitude_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE].ns) return;
  NavAttitude *s=&n->attitudes[n->attitude_head];
  s->ns=time; quaternion(rpy,s->q); memcpy(s->rates,rates,3*sizeof(float));
  n->attitude_head=(n->attitude_head+1u)%NAV_HISTORY_SIZE;
  if(n->attitude_count<NAV_HISTORY_SIZE) ++n->attitude_count;
  n->attitude_boot_ms=ms;
}
void nav_position(uint32_t ms, const float p[3], const float v[3], int64_t now)
{
  NavFusion *n=&g_nav_fusion;
  int64_t time=sample_ns(ms,now);
  if(time<0 || !finite3(p) || !finite3(v)) { ++n->rejected_samples; return; }
  if(n->position_count && time<=n->positions[(n->position_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE].ns) return;
  NavPosition *s=&n->positions[n->position_head];
  s->ns=time; memcpy(s->p,p,3*sizeof(float)); memcpy(s->v,v,3*sizeof(float));
  n->position_head=(n->position_head+1u)%NAV_HISTORY_SIZE;
  if(n->position_count<NAV_HISTORY_SIZE) ++n->position_count;
  n->position_boot_ms=ms;
}
void nav_gyro(uint64_t us, const float gyro[3])
{
  if(!finite3(gyro) || us<=g_nav_fusion.imu_time_usec) return;
  g_nav_fusion.imu_time_usec=us;
  memcpy(g_nav_fusion.gyro_rad_s,gyro,3*sizeof(float));
}

static void slerp(const float a[4],const float b[4],float t,float q[4])
{
  float dot=0,sign=1;
  for(int k=0;k<4;++k) dot+=a[k]*b[k];
  if(dot<0) { dot=-dot; sign=-1; }
  dot=fminf(1,dot);
  float u=1-t,v=t;
  if(dot<.9995f) { float angle=acosf(dot),s=sinf(angle); u=sinf((1-t)*angle)/s;v=sinf(t*angle)/s; }
  float norm=0;
  for(int k=0;k<4;++k) { q[k]=u*a[k]+v*sign*b[k]; norm+=q[k]*q[k]; }
  norm=sqrtf(norm); for(int k=0;k<4;++k) q[k]/=norm;
}

void nav_rotate(const float q[4],const float v[3],float out[3])
{
  float t[3]={2*(q[2]*v[2]-q[3]*v[1]),2*(q[3]*v[0]-q[1]*v[2]),2*(q[1]*v[1]-q[2]*v[0])};
  out[0]=v[0]+q[0]*t[0]+q[2]*t[2]-q[3]*t[1];
  out[1]=v[1]+q[0]*t[1]+q[3]*t[0]-q[1]*t[2];
  out[2]=v[2]+q[0]*t[2]+q[1]*t[1]-q[2]*t[0];
}

static int attitude_at(int64_t time,NavSolution *o)
{
  NavFusion *n=&g_nav_fusion;
  for(uint32_t i=0;i<n->attitude_count;++i) {
    uint32_t j=(n->attitude_head+NAV_HISTORY_SIZE-n->attitude_count+i)%NAV_HISTORY_SIZE;
    const NavAttitude *b=&n->attitudes[j];
    if(b->ns<time) { n->attempt.attitude_before_ns=b->ns;continue; }
    n->attempt.attitude_after_ns=b->ns;
    if(b->ns==time) { n->attempt.attitude_before_ns=b->ns;memcpy(o->q,b->q,sizeof(o->q));memcpy(o->rates,b->rates,sizeof(o->rates));return 1; }
    if(!i) return 0;
    const NavAttitude *a=&n->attitudes[(j+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE];
    if(b->ns-a->ns>60000000LL) return 0;
    float t=(float)(time-a->ns)/(float)(b->ns-a->ns);
    slerp(a->q,b->q,t,o->q);
    for(int k=0;k<3;++k) o->rates[k]=a->rates[k]+t*(b->rates[k]-a->rates[k]);
    return 1;
  }
  return 0;
}
static int position_at(int64_t time,float p[3])
{
  NavFusion *n=&g_nav_fusion;
  for(uint32_t i=0;i<n->position_count;++i) {
    uint32_t j=(n->position_head+NAV_HISTORY_SIZE-n->position_count+i)%NAV_HISTORY_SIZE;
    const NavPosition *b=&n->positions[j];
    if(b->ns<time) { n->attempt.position_before_ns=b->ns;continue; }
    n->attempt.position_after_ns=b->ns;
    if(b->ns==time) { n->attempt.position_before_ns=b->ns;memcpy(p,b->p,3*sizeof(float));return 1; }
    if(!i) return 0;
    const NavPosition *a=&n->positions[(j+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE];
    if(b->ns-a->ns>120000000LL) return 0;
    float t=(float)(time-a->ns)/(float)(b->ns-a->ns);
    for(int k=0;k<3;++k) p[k]=a->p[k]+t*(b->p[k]-a->p[k]);
    return 1;
  }
  return 0;
}
static int nav_fuse_impl(uint64_t camera_ns,const float frd[3],int64_t now,NavSolution *out)
{
  NavFusion *n=&g_nav_fusion;
  n->status=NAV_NO_SYNC;
  if(!nav_clock_valid(&n->px4_clock,now) || !nav_clock_valid(&n->camera_clock,now) || !n->mount_valid) return 0;
  n->status=NAV_IMAGE_TIME;
  if(camera_ns==0 || camera_ns>(uint64_t)INT64_MAX/4) return 0;
  NavSolution result={0};
  result.image_local_ns=(int64_t)camera_ns-n->camera_clock.offset_ns;
  result.image_px4_ns=result.image_local_ns+n->px4_clock.offset_ns;
  n->attempt.image_local_ns=result.image_local_ns;
  n->attempt.image_px4_ns=result.image_px4_ns;
  if(result.image_local_ns>now || now-result.image_local_ns>NAV_IMAGE_MAX_AGE_NS) return 0;
  n->status=NAV_BAD_VECTOR;
  if(!finite3(frd) || hypotf(hypotf(frd[0],frd[1]),frd[2])>100.0f) return 0;
  n->status=NAV_NO_ATTITUDE;
  if(!n->attitude_count || now+n->px4_clock.offset_ns-
      n->attitudes[(n->attitude_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE].ns>150000000LL ||
     !attitude_at(result.image_px4_ns,&result)) return 0;
  n->status=NAV_NO_POSITION;
  if(!n->position_count || now+n->px4_clock.offset_ns-
      n->positions[(n->position_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE].ns>150000000LL ||
     !position_at(result.image_px4_ns,result.position_at_image)) return 0;
  nav_rotate(result.q,frd,result.relative_at_image);
  const NavPosition *current=&n->positions[(n->position_head+NAV_HISTORY_SIZE-1u)%NAV_HISTORY_SIZE];
  for(int k=0;k<3;++k) {
    result.target_ned[k]=result.position_at_image[k]+result.relative_at_image[k];
    result.relative_now[k]=result.target_ned[k]-current->p[k];
  }
  if(!finite3(result.target_ned)) return 0;
  *out=result; n->last=result; n->status=NAV_OK; ++n->fused;
  return 1;
}
int nav_fuse(uint64_t camera_ns,const float frd[3],int64_t now,NavSolution *out)
{
  NavFusion *n=&g_nav_fusion;
  uint32_t sequence=n->attempt.sequence+1u;
  n->attempt=(NavAttempt){.sequence=sequence,.camera_image_ns=camera_ns,.local_now_ns=now};
  int accepted=nav_fuse_impl(camera_ns,frd,now,out);
  n->attempt.status=n->status;
  return accepted;
}
float nav_yaw_step(float current,float desired,float limit)
{
  float error=atan2f(sinf(desired-current),cosf(desired-current));
  float result=current+fmaxf(-limit,fminf(limit,error));
  return atan2f(sinf(result),cosf(result));
}
