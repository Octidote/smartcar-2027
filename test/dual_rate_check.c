/* Controlled ADC-input trials. These are not measured optical responses. */
#include "beacon.h"
#include "snapshot_profile.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

BeaconObservation pooled_carrier(const uint16_t input[BEACON_CHANNELS][BEACON_SAMPLES],
                                  const BeaconCalibration *settings, BeaconObservation primary);
BeaconObservation confirm_carrier(const uint16_t *data, const BeaconCalibration *settings,
                                  BeaconObservation first, const char **reason);

static const double tau = 6.2831853071795864769;
static uint16_t first[8][640], second[288*8], raw[(640+288)*8];
#ifdef TEST_RATE150
static uint16_t continuous[600*8];
BeaconObservation stream150(const uint16_t *samples, const BeaconCalibration *cal);
#endif
static uint32_t tick;
static uint32_t fake_timer(void) { tick += 17u; return tick; }
static bool same(ProfileObservation a, BeaconObservation b)
{
    return a.detected == b.detected && a.bearing_rad == b.bearing_rad &&
           a.peak_counts == b.peak_counts && a.directionality == b.directionality;
}
static uint32_t rng;
void beacon_prepare_axes(const BeaconCalibration *settings);
BeaconCaptureStatus queued_acquire(BeaconAcquisition *state, const uint32_t words[BEACON_DMA_WORDS],
                                   uint32_t chunk, bool loss, const BeaconCalibration *settings,
                                   BeaconObservation *observation, BeaconDiagnostics *diagnostics);

/* Independent build of the queued image's 32-scan reduction. Preserve
 * acquisition state across test cases, including one sequence rollover. */
static bool check_queued(const BeaconCalibration *cal, BeaconObservation expected)
{
    static BeaconAcquisition state;
    static uint32_t sequence = UINT32_MAX - 12u;
    BeaconObservation got;
    for (unsigned i = 0; i < BEACON_SAMPLES; i += BEACON_DMA_SCANS) {
        uint32_t words[BEACON_DMA_WORDS];
        for (unsigned j = 0; j < BEACON_DMA_WORDS; ++j) {
            const unsigned ch = j % BEACON_CHANNELS;
            const uint32_t tag = ch == 7u ? 0x82000000u : 0x81000000u | (ch << 20);
            words[j] = tag | ((uint32_t)first[ch][i + j / BEACON_CHANNELS] << 3);
        }
        const bool ready = i + BEACON_DMA_SCANS == BEACON_SAMPLES;
        const BeaconCaptureStatus status = queued_acquire(&state, words, sequence++, false, cal, &got, NULL);
        if (status != (ready ? BEACON_WINDOW_READY : BEACON_ACQUIRING) || (!ready && got.detected)) return false;
    }
    return got.detected == expected.detected && got.bearing_rad == expected.bearing_rad &&
           got.peak_counts == expected.peak_counts && got.directionality == expected.directionality;
}
enum Scenario { LIGHT, ALIAS, HANDOVER, DARK, TRIGGER, MIXED, BOTH, SAME, OFF, ON, SECOND, BLEND, SQUARE, FILTERED,
                NEW_LIGHT, NEW_ALIAS, HALF_OFF, SWAP45, SWAP22 };

static void synthesize(enum Scenario scenario, double bearing, double frequency, double amplitude,
                       double phase, unsigned duty, double gap, unsigned segment)
{
    const double rate = segment == 0 ? 160000 : 150000;
    const double start = segment == 1 ? .004 + gap : 0;
    const double change = scenario == HANDOVER ? tau / 4 : scenario == SWAP45 ? tau / 8 :
                          scenario == SWAP22 ? tau / 16 : 0;
    const bool extra = scenario >= NEW_LIGHT;
    for (unsigned ch = 0; ch < 8; ++ch) {
        for (unsigned i = 0; i < (segment == 2 ? 600u : segment ? 288u : 640u); ++i) {
#ifdef TEST_RATE150
            /* Paired first windows use the same physical 2 ms transition. */
            const bool changed = segment == 1 || i >= (segment == 2 ? 300u : 320u);
            const bool end = segment == 1 || i >= (segment == 2 ? 450u : 480u);
#else
            const bool changed = segment != 0;
            const bool end = segment && i >= 153u;
#endif
            const double angle = changed ? bearing + change : bearing;
            const double gain = fmax(0, cos(angle - tau*ch/8));
            const double t = start + i / rate + (extra ? .00000070 : .00000056) * ch;
            const double trigger = 10000*t + phase/tau;
            double signal = (extra ? 25 : 18) * sin(tau*trigger);
            if (scenario == TRIGGER) {
                signal = amplitude * gain * ((trigger - floor(trigger)) < duty / 16.0 ? 1 : -1);
            } else if (scenario != DARK && !(scenario == OFF && changed) && !(scenario == ON && !changed)
                       && !(scenario == HALF_OFF && end)) {
                const double theta = tau*frequency*t + phase;
                /* Square-wave amplitude is normalized to the same fundamental.
                 * FILTERED keeps only illustrative third and fifth harmonics. */
                const double wave = scenario == SQUARE ? copysign(tau/8, cos(theta)) :
                    scenario == FILTERED ? cos(theta) - .2*cos(3*theta) + .08*cos(5*theta) : cos(theta);
                signal += amplitude * gain * wave;
                if (scenario == MIXED) signal += 7 * gain * cos(tau*120000*t + .31);
                if (scenario == BLEND) signal += amplitude * gain * cos(tau*110000*t + .73);
            }
            rng = 1664525u * rng + 1013904223u;
            const double noise = (double)((rng >> 24) & 15u) - 7.5;
            const uint16_t sample = (uint16_t)lround(2048 + signal + noise);
#ifdef TEST_RATE150
            if (segment == 2) { continuous[i*8 + ch] = sample; continue; }
#endif
            if (segment) second[i*8 + ch] = sample;
            else first[ch][i] = sample;
        }
    }
}

int main(void)
{
    const char *names[] = {"lamp", "alias", "turn90", "dark", "pwm10", "lamp_plus_120", "common_image",
                           "same_band", "off", "on", "second_only_image", "dual_interferer", "square40", "harmonics40",
                           "repeat_lamp", "repeat_alias", "half_off", "turn45", "turn22.5"};
    BeaconCalibration cal = {.min_amplitude_counts=12, .min_tone_fraction=.54f, .min_directionality=.55f,
                             .check_carrier_phase=true};
    for (unsigned ch = 0; ch < 8; ++ch) cal.channels[ch] = (BeaconChannel){(float)(tau*ch/8),1};
    beacon_prepare_axes(&cal);
#ifdef TEST_RATE150
    puts("case,hz,peak,windows,pool_seen,pool_aligned,stream_seen,stream_aligned");
#else
    puts("case,hz,peak,windows,pool_seen,pool_aligned,confirmed,confirmed_aligned");
#endif
    for (enum Scenario type = LIGHT; type <= SWAP22; ++type) {
#ifdef TEST_RATE150
        const int frequencies[] = {120000,200000,280000,360000,110000,190000};
#else
        const int frequencies[] = {120000,200000,280000,360000};
#endif
        const int levels[] = {3, 7, 18, 80};
        const unsigned bands = type == ALIAS || type == NEW_ALIAS ? sizeof frequencies / sizeof frequencies[0] : 1u;
        for (unsigned band = 0; band < bands; ++band) {
            const int center = type == ALIAS || type == NEW_ALIAS ? frequencies[band] : type == BOTH ? 1160000 :
                               type == DARK ? 0 : type == TRIGGER ? 10000 : type == SECOND ? 110000 :
                               type == BLEND ? 120000 : 40000;
            const int excursion = type == LIGHT || type == ALIAS ? 250 :
                                  type == NEW_LIGHT || type == NEW_ALIAS ? 175 : 0;
            for (int f = center-excursion; f <= center+excursion; f += excursion ? excursion : 1) {
                for (unsigned l = 0; l < (type == DARK ? 1u : 4u); ++l) {
                    unsigned seen = 0, aligned = 0, accepted = 0, good = 0;
                    const int amplitude = type == DARK ? 0 : levels[l];
                    const unsigned runs = type == TRIGGER ? 240u : 96u;
                    for (unsigned k = 0; k < runs; ++k) {
                        rng = (type >= NEW_LIGHT ? 398417u : 12037u) + 107u*k;
                        const double bearing = ((double)(k%32) + (type >= NEW_LIGHT ? .5 : 0))*tau/32;
                        const double gap = (double)((k * 79u) % 1001u) / 1e6;
                        for (unsigned s = 0; s <= 1; ++s)
                            synthesize(type,bearing,f,amplitude,tau*(k%17)/17,k%15+1,gap,s);
                        const uint16_t (*data)[640] = (const uint16_t (*)[640])first;
                        const BeaconObservation primary = beacon_observe(data, &cal);
                        if (!check_queued(&cal, primary)) return 4;
                        const BeaconObservation pool = pooled_carrier(data, &cal, primary);
                        const char *reason;
                        const BeaconObservation dual = confirm_carrier(second, &cal, pool, &reason);
                        for (unsigned scan = 0; scan < 640; ++scan)
                            for (unsigned ch = 0; ch < 8; ++ch) raw[scan*8+ch] = first[ch][scan];
                        memcpy(raw + 640*8, second, sizeof second);
                        SnapshotProfile profile;
                        tick = UINT32_MAX - 26u;
                        if (!profile_snapshot(raw, &cal, fake_timer, &profile) || profile.ready ||
                            !same(profile.stage[0], primary) || !same(profile.stage[1], pool) ||
                            !same(profile.stage[2], dual) || strcmp(profile.reason, reason) ||
                            profile.ticks[0] != 17u || profile.ticks[1] != 17u || profile.ticks[2] != 17u)
                            return 3;
                        const double turn = type == HANDOVER ? tau/4 : type == SWAP45 ? tau/8 :
                                            type == SWAP22 ? tau/16 : 0;
                        const bool target = type == LIGHT || type == NEW_LIGHT || type == HANDOVER ||
                                            type == SWAP45 || type == SWAP22 || type == MIXED ||
                                            type == SQUARE || type == FILTERED || type == ON;
                        const bool correct = target && fabs(remainder(pool.bearing_rad - bearing - turn,tau)) <= tau/16;
                        seen += pool.detected;
                        aligned += pool.detected && correct;
#ifdef TEST_RATE150
                        rng = (type >= NEW_LIGHT ? 398417u : 12037u) + 107u*k;
                        synthesize(type,bearing,f,amplitude,tau*(k%17)/17,k%15+1,gap,2);
                        const BeaconObservation result = stream150(continuous, &cal);
                        accepted += result.detected;
                        good += result.detected && target && fabs(remainder(result.bearing_rad-bearing-turn,tau)) <= tau/16;
#else
                        accepted += dual.detected;
                        good += dual.detected && correct;
                        if (dual.detected && (!pool.detected || pool.bearing_rad != dual.bearing_rad)) return 2;
#endif
                    }
                    printf("%s,%d,%d,%u,%u,%u,%u,%u\n",names[type],f,amplitude,runs,seen,aligned,accepted,good);
                }
            }
        }
    }
    return 0;
}
