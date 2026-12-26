/* Feed exactly the same raw scans as the ARM replay to the course decoder. */
#include "beacon.h"
#include "observation_link.h"
#include <stdio.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

BeaconObservation stream150(const uint16_t *samples, const BeaconCalibration *cal);
extern const char *stream150_reason;

int main(void)
{
#ifdef _WIN32
    if (_setmode(_fileno(stdin), _O_BINARY) == -1) return 1;
#endif
    const BeaconCalibration cal = {.channels = {
        {0.0f,1},{0.78539816f,1},{1.57079633f,1},{2.35619449f,1},
        {3.14159265f,1},{-2.35619449f,1},{-1.57079633f,1},{-0.78539816f,1}}};
    uint16_t samples[600*8];
    uint16_t seq = 65530;
    for (;;) {
        size_t n = fread(samples,1,sizeof samples,stdin);
        if (n == 0 && feof(stdin)) return 0;
        if (n != sizeof samples) return 2;
        const BeaconObservation obs = stream150(samples,&cal);
        uint8_t buf[HEAD_FRAME_SIZE];
        if (!observation_encode(&obs,UINT32_C(0x31484357),++seq,2,buf)) return 3;
        for (unsigned j=0;j<HEAD_FRAME_SIZE;++j) printf("%02x",(unsigned)buf[j]);
        printf(",%s,%.8g,%.8g,%.8g\n",stream150_reason,(double)obs.bearing_rad,
               (double)obs.peak_counts,(double)obs.directionality);
    }
}
