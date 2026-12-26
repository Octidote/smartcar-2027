/* Host experiment only. Never synthesize an observation or change its age.
 * A direction jump in weak light breaks the candidate lock. A subsequent
 * observation starts a new history, without pinning to the old light. */
#ifndef TEST_WEAK_BEARING_GUARD_H
#define TEST_WEAK_BEARING_GUARD_H
#include "beacon.h"
#include <math.h>
typedef struct {
    float latest, prior;
    unsigned count;
} WeakHistory;

static inline BeaconObservation weak_guard(WeakHistory *h, BeaconObservation obs, unsigned degrees)
{
    const float pi=3.141592653589793f;
    if (!obs.detected || !isfinite(obs.bearing_rad) || fabsf(obs.bearing_rad)>pi ||
        !isfinite(obs.peak_counts) || obs.peak_counts<=0 || !isfinite(obs.directionality) ||
        obs.directionality<.55f || obs.directionality>1) {
        *h=(WeakHistory){0};
        return (BeaconObservation){0};
    }
    if (obs.peak_counts<5 && h->count && degrees) {
        const float limit=(float)degrees*pi/180;
        if (fabsf(remainderf(obs.bearing_rad-h->latest,2*pi))>limit ||
            (h->count>=2 && fabsf(remainderf(obs.bearing_rad-h->prior,2*pi))>limit)) {
            *h=(WeakHistory){0};
            return (BeaconObservation){0};
        }
    }
    h->prior=h->latest;
    h->latest=obs.bearing_rad;
    if (h->count<2) ++h->count;
    return obs;
}
#endif
