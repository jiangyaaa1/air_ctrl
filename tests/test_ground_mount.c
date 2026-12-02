#include "ground_height.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
  /* Synthetic sensor 3cm forward, 2cm left, 5cm BELOW body. These values
     are test-only CMake definitions, not the user's installation values. */
  for(int roll=-40;roll<=40;roll+=20) for(int pitch=-40;pitch<=40;pitch+=20) {
    GroundHeight s={0};
    float r=roll*.01745329252f,p=pitch*.01745329252f;
    float cr=cosf(r/2),sr=sinf(r/2),cp=cosf(p/2),sp=sinf(p/2);
    float q[4]={cr*cp,sr*cp,cr*sp,-sr*sp};
    /* Known world origin height 1.2m. Ray origin moves under rotation;
       intersect the rotated down ray with the world ground plane. */
    float sensor_origin_down=-1.2f-sinf(p)*.03f+
        cosf(p)*sinf(r)*(-.02f)+cosf(p)*cosf(r)*.05f;
    float range=-sensor_origin_down/(cosf(p)*cosf(r));
    assert(ground_height_observe(&s,1000000000,range,q,3));
    float up,v;assert(ground_height_at(&s,1000000000,&up,&v));
    assert(fabsf(up-1.2f)<.00001f);
  }
  puts("PASS: tilted ray/lever-arm geometry recovers body-origin height with nonzero range sensor mounting offsets");
}
