/* Replay only. No peripherals or physical motor gate. One trial has six
 * non-overlapping samples. A separate warm test starts locked on true light. */
#ifndef TEST_PHASE_MISSION_H
#define TEST_PHASE_MISSION_H
#include "mission.h"
#include "observation_link.h"
#include "params.h"
#ifdef NDEBUG
#error "Replay calls inside assertions must run"
#endif
#include <assert.h>
#include <math.h>

enum { TRIAL_WINDOWS=6, TRACKS=4, TEST_SESSION=0x53494d31 };
_Static_assert(CTRL_TASK_US==5000 && HEAD_LOCK_FRAMES==3,"Review observation/control cadence");

typedef struct {
    unsigned trials, any_enabled, any_wrong, any_correct, any_wrong_forward;
    unsigned ticks, enabled, wrong, wrong_forward, wrong_turn, worst_run;
} DriveTotals;

static void send_sample(BodyMission *m, BeaconObservation obs, unsigned n, unsigned ms)
{
    uint8_t frame[HEAD_FRAME_SIZE];
    /* Exercise packet encoding, CRC, wraparound, and receiver validation. */
    assert(observation_encode(&obs, TEST_SESSION, (uint16_t)(65531u+n), 2, frame));
    assert(body_mission_receive(m, frame, sizeof frame, ms));
}

static void replay_drive(DriveTotals *t, const BeaconObservation obs[TRIAL_WINDOWS],
                         double angle, bool lit, unsigned track, unsigned phase)
{
    BodyMission m;
    body_mission_init(&m,TEST_SESSION,0);
    assert(body_mission_set_head_transport(&m,4));
    BodyInputs inputs={.reference_valid=true,.drivetrain_healthy=true,.speed_ceiling_mps=.3f};
    assert(body_mission_tick(&m,&inputs,5).mode==BODY_WAIT_START);
    inputs.start_permitted=true;
    assert(body_mission_tick(&m,&inputs,10).mode==BODY_WAIT_BEACON);
    const bool warm=(track&1u)!=0;
    const bool drop=(track&2u)!=0;
    const double pi=3.141592653589793;
    const float bearing=(float)remainder(angle,2*pi);
    const BeaconObservation locked={.detected=true,.bearing_rad=bearing,.peak_counts=8,.directionality=.9f};
    /* End of window i at 28+phase+4*i, packet fully available 2..4 ms later.
     * Warm input represents a synthetic correct prior lock, not measured motion. */
    const unsigned delay[]={2,3,4,3};
    unsigned at=0, run=0, good=0, bad=0, forward=0;
    for (unsigned now=11;now<=55;++now) {
        if (warm && (now==14 || now==18 || now==22 || now==26))
            send_sample(&m,locked,(now-14)/4,now);
        if (at<TRIAL_WINDOWS && now==28+phase+4*at+delay[at%4]) {
            if (!drop || at!=3) send_sample(&m,obs[at],4+at,now);
            ++at;
        }
        if (now%5) continue;
        const BodyCommand cmd=body_mission_tick(&m,&inputs,now);
        assert(cmd.mode!=BODY_FAULT && cmd.mode!=BODY_STOPPED);
        /* All five offsets modulo the control task. Score the same five
         * instants 35..55 ms, including the final arrival at 51..55 ms. */
        if (now<35) continue;
        assert(at);
        ++t->ticks;
        if (!cmd.drive_enabled) { run=0; continue; }
        assert(m.lock_frames>=HEAD_LOCK_FRAMES && m.received.detected &&
               m.received.quality>=HEAD_MIN_QUALITY && body_mission_head_current(&m,now));
        ++t->enabled;
        const double err=remainder(m.received.bearing_cdeg*pi/18000-angle,2*pi);
        if (lit && fabs(err)<=pi/8) {
            ++good;
            run=0;
            continue;
        }
        ++bad;
        if (cmd.speed_mps>0) ++forward;
        if (lit && cmd.yaw_rate_rad_s*bearing < 0) ++t->wrong_turn;
        if (++run>t->worst_run) t->worst_run=run;
    }
    assert(at==TRIAL_WINDOWS);
    ++t->trials;
    t->any_enabled+=(good+bad)>0;
    t->any_correct+=good>0;
    t->any_wrong+=bad>0;
    t->any_wrong_forward+=forward>0;
    t->wrong+=bad;
    t->wrong_forward+=forward;
}

static void drive_trial(DriveTotals totals[TRACKS], const BeaconObservation obs[TRIAL_WINDOWS],
                        double angle, bool lit)
{
    for (unsigned track=0;track<TRACKS;++track) {
        for (unsigned phase=0;phase<5;++phase)
            replay_drive(&totals[track],obs,angle,lit,track,phase);
    }
}
#endif
