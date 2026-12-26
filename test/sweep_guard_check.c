/* Desktop-only boundary checks; no vehicle or serial interfaces. */
#include <assert.h>
#include <math.h>
#include "weak_bearing_guard.h"

static BeaconObservation obs(float angle, float peak)
{
    return (BeaconObservation){.bearing_rad=angle*.01745329251994329577f,.detected=true,
                              .peak_counts=peak,.directionality=.85f};
}

int main(void)
{
    WeakHistory h={0};
    BeaconObservation x=obs(178,4);
    assert(weak_guard(&h,x,18).bearing_rad==x.bearing_rad);
    assert(weak_guard(&h,obs(-179,4),18).detected);
    assert(h.count==2);
    /* The second predecessor catches a pair of smaller steps across the wrap. */
    assert(!weak_guard(&h,obs(-163,4),18).detected && h.count==0);
    assert(weak_guard(&h,obs(-160,4),18).detected && h.count==1);
    assert(!weak_guard(&h,obs(165,4),18).detected && !h.count);
    assert(weak_guard(&h,obs(0,4),18).detected);
    assert(weak_guard(&h,obs(90,5),18).detected);
    assert(weak_guard(&h,obs(-90,4),0).detected);
    assert(!weak_guard(&h,(BeaconObservation){0},18).detected && !h.count);
    assert(!weak_guard(&h,obs(180.5f,4),18).detected);
    assert(!weak_guard(&h,obs(NAN,4),18).detected);
    assert(!weak_guard(&h,obs(0,NAN),18).detected);
    assert(!weak_guard(&h,obs(0,0),18).detected);
    x=obs(10,12);
    x.directionality=.54f;
    assert(!weak_guard(&h,x,18).detected);
    x.directionality=NAN;
    assert(!weak_guard(&h,x,18).detected);
    assert(!h.count);
    x.directionality=.55f;
    assert(weak_guard(&h,x,18).detected);
    assert(!weak_guard(&h,obs(30,4.999f),18).detected && !h.count);
    return 0;
}
