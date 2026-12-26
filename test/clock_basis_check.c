/* Independent transfer bounds for the integer bench weights and mission truth cases. */
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "sweep_clock.c"
#include "phase_mission.h"

static const double pi = 3.141592653589793;
static uint16_t samples[4800];

static unsigned instant(unsigned j)
{
    /* Integrate the timer table independently of the synthesis function. */
    unsigned ticks = j / 75u * 6000u;
    for (unsigned i = 0; i < j%75u; ++i)
        ticks += i < 37u ? 82u : i == 37u ? 80u : 78u;
    return ticks;
}

/* Exact extremal gain vs input phase of the 2x2 real cos/sin mapping. */
static void response(unsigned pair, int hz, double *min_gain, double *max_gain)
{
    double x=0, y=0, z=0, w=0;
    for (unsigned j=0; j<150; ++j) {
        const double t = 2*pi*hz*instant(j)/12000000;
        const double a = basis[j][pair*2]/76800.0, b = basis[j][pair*2+1]/76800.0;
        x+=a*cos(t); y+=a*sin(t);
        z+=b*cos(t); w+=b*sin(t);
    }
    const double sum=hypot(x+w,y-z), diff=hypot(x-w,y+z);
    const double lo=.5*fabs(sum-diff), hi=.5*(sum+diff);
    if (lo<*min_gain) *min_gain=lo;
    if (hi>*max_gain) *max_gain=hi;
}

static void check_basis(void)
{
    unsigned above=0, below=0, same=0;
    for (unsigned j=0; j<600; ++j) {
        assert(80*j+scan_shift(j)==instant(j));
        const unsigned dt=instant(j+1)-instant(j);
        above+=dt==82; below+=dt==78; same+=dt==80;
    }
    assert(instant(600)==48000 && above==296 && below==296 && same==8);
    prepare_basis();
    for (unsigned k=0;k<8;++k) {
        int sum=0;
        long long bound=0;
        for (unsigned j=0;j<150;++j) {
            sum+=basis[j][k];
            bound+=(long long)abs(basis[j][k])*2048;
        }
        assert(sum==0 && bound+1200<=INT32_MAX);
    }
    const int desired[4]={40000,20000,30000,50000};
    for (unsigned k=0;k<4;++k) {
        double lo=1e6,hi=0,leak=0,design=0,other=1e6;
        response(k,desired[k],&lo,&hi);
        response(k,10000,&other,&design);
        for (int f=110000;f<=190000;f+=80000) {
            for (int d=-500;d<=500;d+=5) {
                response(k,f+d,&other,&leak);
                if (abs(d)==200 || d==0) response(k,f+d,&other,&design);
            }
        }
        printf("%d Hz gain [%.7f,%.7f] notch %.8f max image (+/-500 Hz) %.7f\n",
            desired[k],lo,hi,design,leak);
        assert(lo > .946 && hi < 1.001 && design < .00014 && leak < .0103);
        if (!k) assert(hi < .948);
    }
}

static void check_tones(void)
{
    BeaconCalibration cal={0};
    for (unsigned c=0;c<8;++c) {
        cal.channels[c].gain_correction=1;
        cal.channels[c].azimuth_rad=(float)remainder(pi*c/4,2*pi);
    }
    beacon_prepare_axes(&cal);
    BeaconAcquisition state;
    const int frequencies[]={40000,110000,190000,10000};
    for (unsigned k=0;k<4;++k) {
        for (unsigned u=0;u<32;++u) {
            const double bearing=(u+.31)*pi/16;
            for (unsigned i=0;i<600;++i) {
                for (unsigned c=0;c<8;++c) {
                    const double t=instant(i)/12000000.0+c*0.63e-6;
                    const double g=fmax(0,cos(bearing-pi*c/4));
                    samples[i*8+c]=(uint16_t)lround(1980+11*c+80*g*cos(2*pi*frequencies[k]*t+u*.51));
                }
            }
            const BeaconObservation out=timed_window(samples,&state);
            assert(out.detected==(k==0));
            if (out.detected) assert(fabs(remainder(out.bearing_rad-bearing,2*pi))<pi/24);
        }
    }
    const uint16_t invalid[]={0,4095,4096,65535};
    for (unsigned c=0;c<8;++c)
        for (unsigned i=0;i<600;i+=599)
            for (unsigned k=0;k<4;++k) {
                const unsigned pos=i*8+c;
                const uint16_t old=samples[pos];
                samples[pos]=invalid[k];
                assert(!timed_window(samples,&state).detected && state.clipped);
                samples[pos]=old;
            }
}

static void check_drive(void)
{
    BeaconObservation obs[TRIAL_WINDOWS];
    for (unsigned i=0;i<TRIAL_WINDOWS;++i)
        obs[i]=(BeaconObservation){.detected=true,.peak_counts=8,.directionality=.9f};
    DriveTotals ok[TRACKS]={0}, wrong[TRACKS]={0}, dark[TRACKS]={0}, low[TRACKS]={0};
    drive_trial(ok,obs,0,true);
    drive_trial(wrong,obs,pi/2,true);
    drive_trial(dark,obs,0,false);
    for (unsigned i=0;i<TRIAL_WINDOWS;++i) obs[i].directionality=.54f;
    drive_trial(low,obs,0,true);
    for (unsigned i=0;i<TRACKS;++i) {
        assert(ok[i].trials==5 && ok[i].ticks==25 && ok[i].any_correct==5 && !ok[i].wrong);
        assert(wrong[i].any_wrong==5 && wrong[i].any_wrong_forward==5 && !wrong[i].any_correct);
        assert(dark[i].any_wrong==5 && !dark[i].any_correct && dark[i].enabled==dark[i].wrong);
        assert(!low[i].any_enabled && !low[i].enabled);
    }
    assert(ok[1].enabled==25 && ok[0].enabled<25);
}

int main(void)
{
    check_basis();
    check_tones();
    check_drive();
    puts("clock basis, ADC clipping, angular truth and mission checks OK");
    return 0;
}
