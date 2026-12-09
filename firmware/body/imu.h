#ifndef SMARTCAR_IMU_H
#define SMARTCAR_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { IMU_I2C_ADDRESS = 0x6a, IMU_SAMPLE_RATE_HZ = 240 };

typedef struct {
    void *context;
    bool (*read)(void *context, uint8_t address, uint8_t reg, uint8_t *bytes, size_t size);
    bool (*write)(void *context, uint8_t address, uint8_t reg, uint8_t value);
    void (*delay_ms)(void *context, uint32_t delay_ms);
} ImuBus;

typedef struct {
    float accel_mps2[3];
    float gyro_rad_s[3];
    bool saturated;
} ImuSample;

typedef enum { IMU_PENDING, IMU_SAMPLE, IMU_BUS_ERROR } ImuReadResult;

/* Call once after the 3.3 V sensor supply is stable; keep motor output disabled. */
bool imu_configure(const ImuBus *bus);
ImuReadResult imu_read_sample(const ImuBus *bus, ImuSample *sample);

#endif
