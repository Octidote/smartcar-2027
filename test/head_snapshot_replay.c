/* Host-only replay of RAW1. Input is one validated scan-major window. */
#include "beacon.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

typedef BeaconObservation Trial(const uint16_t input[BEACON_CHANNELS][BEACON_SAMPLES],
                                const BeaconCalibration *settings, BeaconObservation primary);
Trial weak_carrier, pooled_carrier;
BeaconObservation confirm_carrier(const uint16_t *data, const BeaconCalibration *settings,
                                  BeaconObservation first, const char **reason);

static void report(const char *mode, BeaconObservation obs)
{
    printf("%s,%d,%.6f,%.5f,%.5f\n", mode, (int)obs.detected,
           obs.bearing_rad * 57.29577951308232, (double)obs.peak_counts, (double)obs.directionality);
}

static int sample(void)
{
    const int lo = getchar();
    const int hi = getchar();
    if (lo < 0 || hi < 0 || hi > 15) exit(EXIT_FAILURE);
    return lo + 256 * hi;
}

int main(int argc, char **argv)
{
#ifdef _WIN32
    if (_setmode(_fileno(stdin), _O_BINARY) == -1) return EXIT_FAILURE;
#endif
    static uint16_t samples[BEACON_CHANNELS][BEACON_SAMPLES];
    BeaconCalibration settings = {.min_amplitude_counts = 12.0f, .min_tone_fraction = .54f,
                                  .min_directionality = .55f, .check_carrier_phase = true};
    for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
        settings.channels[ch] = (BeaconChannel){(float)(ch * 3.141592653589793 / 4.0), 1.0f};
    }
    const bool dual = argc == 2 && argv[1][0] == '2' && argv[1][1] == '\0';
    if (argc != 1 && !dual) return EXIT_FAILURE;
    static uint16_t second[288 * BEACON_CHANNELS];
    bool clipped = false;
    for (unsigned scan = 0; scan < BEACON_SAMPLES; ++scan) {
        for (unsigned ch = 0; ch < BEACON_CHANNELS; ++ch) {
            const int value = sample();
            clipped |= value == 0 || value == BEACON_ADC_MAX;
            samples[ch][scan] = (uint16_t)value;
        }
    }
    if (dual) {
        for (unsigned i = 0; i < 288 * BEACON_CHANNELS; ++i) second[i] = (uint16_t)sample();
    }
    if (getchar() != EOF || ferror(stdin)) return EXIT_FAILURE;
    const uint16_t (*input)[BEACON_SAMPLES] = (const uint16_t (*)[BEACON_SAMPLES])samples;
    const BeaconObservation primary = beacon_observe(input, &settings);
    report("reject", primary);
    report("weak", weak_carrier(input, &settings, primary));
    const BeaconObservation pooled = pooled_carrier(input, &settings, primary);
    report("pool", pooled);
    if (dual) {
        const char *reason = "first_clipped";
        const BeaconObservation confirmed = clipped ? (BeaconObservation){0} :
            confirm_carrier(second, &settings, pooled, &reason);
        report("confirmed", confirmed);
        printf("check,%s\n", reason);
    }
    return 0;
}
