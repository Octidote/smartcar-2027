/* A host-only adapter for replaying exact NRF1 wire bytes and millisecond times.
 * The transport event values are documented by si24_link.h. Never writes hardware. */
#include "nrf_shadow.h"
#include "nrf_shadow_watch.h"
#include <stdio.h>
#include <string.h>
#if defined(_WIN32)
#include <io.h>
#include <fcntl.h>
#endif

static bool take(void *dst, size_t n) { return fread(dst, 1, n, stdin) == n; }

int main(int argc, char **argv)
{
    if (argc > 2 || (argc == 2 && strcmp(argv[1], "--watch") != 0)) return 1;
#if defined(_WIN32)
    if (_setmode(_fileno(stdin), _O_BINARY) < 0 || _setmode(_fileno(stdout), _O_BINARY) < 0) return 2;
#endif
    uint32_t start;
    if (!take(&start, sizeof start)) return 3;
    shadow_begin(start);
    uint32_t previous = start;
    for (;;) {
        uint32_t now;
        uint8_t task[4], frame[HEAD_FRAME_SIZE];
        if (!take(&now, sizeof now)) return 4;
        if (!take(task, sizeof task) || !take(frame, sizeof frame)) return 5;
        if (task[0] == 255u) break;
        if (task[0] > SI24_FRAME || now == previous || now - previous > 65536u) return 6;
        shadow_stop = task[1];
        WheelEncoders encoders = {.valid = task[2] == 0u, .time_ms = now};
        TimedImu imu = {.time_ms = now, .imu = {.accel_mps2 = {0.0f, 0.0f, 9.80665f}}};
        if (task[3] == 2u) imu.imu.saturated = true;
        if (task[3] != 1u) shadow_input(&imu);
        if (shadow_report.ready && !shadow_stop) {
            ++shadow_report.polls;
            const uint32_t dt = now - previous;
            if (dt > shadow_report.peak_poll_ms) shadow_report.peak_poll_ms = dt;
        }
        previous = now;
        if (shadow_stop == 0u) shadow_receive((Si24Result)task[0], frame, now);
        shadow_clock(now, &encoders);
    }
    if (fgetc(stdin) != EOF) return 7;
    if (fwrite((const void *)&shadow_report, 1, sizeof shadow_report, stdout) != sizeof shadow_report ||
        fwrite((const void *)&shadow_frames, 1, sizeof shadow_frames, stdout) != sizeof shadow_frames) return 8;
    if (argc == 2 && fwrite((const void *)&shadow_watch, 1, sizeof shadow_watch, stdout) != sizeof shadow_watch) return 9;
    return 0;
}
