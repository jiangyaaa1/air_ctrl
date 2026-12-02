#include "ground_height.h"
#include <math.h>

int ground_height_observe(GroundHeight *s,int64_t ns,float range,
                          const float q[4],float max_accel)
{
  const float mount[3]={RANGE_SENSOR_X_M,RANGE_SENSOR_Y_M,RANGE_SENSOR_Z_M};
  return ground_height_observe_mounted(s,ns,range,q,max_accel,mount);
}

int ground_height_observe_mounted(GroundHeight *s,int64_t ns,float range,
                                   const float q[4],float max_accel,const float mount[3])
{
  if(ns<=0 || !isfinite(range) || range<=0 || !isfinite(max_accel) || max_accel<=0) {
    s->status=GROUND_HEIGHT_BAD_RANGE;++s->rejected;return 0;
  }
  float norm=0;
  for(unsigned k=0;k<4;++k) {
    if(!isfinite(q[k])) { s->status=GROUND_HEIGHT_NO_ATTITUDE;++s->rejected;return 0; }
    norm+=q[k]*q[k];
  }
  if(fabsf(norm-1)>.01f) { s->status=GROUND_HEIGHT_NO_ATTITUDE;++s->rejected;return 0; }
  float row[3]={2*(q[1]*q[3]-q[0]*q[2]),2*(q[2]*q[3]+q[0]*q[1]),
                1-2*(q[1]*q[1]+q[2]*q[2])};
  s->tilt_cos=row[2];
  /* Near-horizontal/down-turned rays cannot establish reliable ground AGL.
     This validity limit does not alter the separate flight tilt protection. */
  if(row[2]<GROUND_HEIGHT_MIN_COS) { s->status=GROUND_HEIGHT_TILT;++s->rejected;return 0; }
  float up=range*row[2]+row[0]*mount[0]+row[1]*mount[1]+row[2]*mount[2];
  s->raw_up=up;
  if(!isfinite(up) || up<0) { s->status=GROUND_HEIGHT_BAD_RANGE;++s->rejected;return 0; }
  float velocity=0;
  if(s->count) {
    const GroundHeightSample *last=&s->history[(s->head+GROUND_HEIGHT_HISTORY-1)%GROUND_HEIGHT_HISTORY];
    if(ns<=last->ns) return 0;
    float dt=(float)(ns-last->ns)*1e-9f;
    if(dt<=.5f) {
      /* Reject isolated range jumps. Retaining the old sample does not
         renew freshness; a persistently bad source becomes unavailable. */
      float innovation=up-(last->up+last->velocity*dt);
      if(fabsf(innovation)>.25f+.5f*max_accel*dt*dt) {
        s->status=GROUND_HEIGHT_OUTLIER;++s->rejected;return 0;
      }
      float gain=1-expf(-dt/.08f);
      velocity=last->velocity+gain*((up-last->up)/dt-last->velocity);
    } else s->head=s->count=0; /* reacquisition needs a fresh velocity pair */
  }
  s->history[s->head]=(GroundHeightSample){ns,up,velocity};
  s->head=(s->head+1)%GROUND_HEIGHT_HISTORY;
  if(s->count<GROUND_HEIGHT_HISTORY) ++s->count;
  ++s->accepted;s->status=GROUND_HEIGHT_OK;return 1;
}

int ground_height_at(const GroundHeight *s,int64_t ns,float *up,float *velocity)
{
  for(unsigned i=0;i<s->count;++i) {
    unsigned j=(s->head+GROUND_HEIGHT_HISTORY-s->count+i)%GROUND_HEIGHT_HISTORY;
    const GroundHeightSample *b=&s->history[j];
    if(b->ns<ns) continue;
    if(b->ns==ns) { *up=b->up;*velocity=b->velocity;return 1; }
    if(!i) return 0;
    const GroundHeightSample *a=&s->history[(j+GROUND_HEIGHT_HISTORY-1)%GROUND_HEIGHT_HISTORY];
    if(b->ns-a->ns>300000000LL) return 0;
    float t=(float)(ns-a->ns)/(float)(b->ns-a->ns);
    *up=a->up+t*(b->up-a->up);*velocity=a->velocity+t*(b->velocity-a->velocity);return 1;
  }
  if(s->count<2) return 0;
  const GroundHeightSample *last=&s->history[(s->head+GROUND_HEIGHT_HISTORY-1)%GROUND_HEIGHT_HISTORY];
  if(ns<last->ns || ns-last->ns>GROUND_HEIGHT_PREDICT_NS) return 0;
  *up=last->up+last->velocity*(float)(ns-last->ns)*1e-9f;
  *velocity=last->velocity;return isfinite(*up) && *up>=0;
}
