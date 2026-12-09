#include "imu.h"

/* ST LSM6DSV16X datasheet DS13510, registers of the primary interface. */
enum {
    WHO_AM_I = 0x0f, CTRL1 = 0x10, CTRL2 = 0x11, CTRL3 = 0x12,
    CTRL6 = 0x15, CTRL8 = 0x17, STATUS = 0x1e, OUTX_L_G = 0x22,
    LSM6DSV16X_ID = 0x70, SOFTWARE_RESET = 0x01, BDU_AND_AUTO_INCREMENT = 0x44,
    ODR_240_HZ = 0x07, GYRO_500_DPS = 0x02, ACCEL_8_G = 0x02,
    ACCEL_GYRO_READY = 0x03, RESET_TIMEOUT_MS = 50
};

static bool write_and_verify(const ImuBus *bus, uint8_t reg, uint8_t value)
{
    uint8_t actual;
    return bus->write(bus->context, IMU_I2C_ADDRESS, reg, value) &&
           bus->read(bus->context, IMU_I2C_ADDRESS, reg, &actual, 1) && actual == value;
}

bool imu_configure(const ImuBus *bus)
{
    uint8_t value;
    if (!bus->read(bus->context, IMU_I2C_ADDRESS, WHO_AM_I, &value, 1) || value != LSM6DSV16X_ID ||
        !bus->write(bus->context, IMU_I2C_ADDRESS, CTRL3, SOFTWARE_RESET)) {
        return false;
    }
    for (unsigned i = 0; i < RESET_TIMEOUT_MS; ++i) {
        bus->delay_ms(bus->context, 1);
        if (bus->read(bus->context, IMU_I2C_ADDRESS, CTRL3, &value, 1) &&
            (value & SOFTWARE_RESET) == 0) {
            return write_and_verify(bus, CTRL3, BDU_AND_AUTO_INCREMENT) &&
                   write_and_verify(bus, CTRL6, GYRO_500_DPS) &&
                   write_and_verify(bus, CTRL8, ACCEL_8_G) &&
                   write_and_verify(bus, CTRL1, ODR_240_HZ) &&
                   write_and_verify(bus, CTRL2, ODR_240_HZ);
        }
    }
    return false;
}

static int32_t signed_le16(const uint8_t *bytes)
{
    int32_t raw = (int32_t)bytes[0] + ((int32_t)bytes[1] << 8);
    return raw > INT16_MAX ? raw - 65536 : raw;
}

ImuReadResult imu_read_sample(const ImuBus *bus, ImuSample *sample)
{
    uint8_t ready;
    uint8_t output[12];
    if (!bus->read(bus->context, IMU_I2C_ADDRESS, STATUS, &ready, 1)) {
        return IMU_BUS_ERROR;
    }
    if ((ready & ACCEL_GYRO_READY) != ACCEL_GYRO_READY) {
        return IMU_PENDING;
    }
    if (!bus->read(bus->context, IMU_I2C_ADDRESS, OUTX_L_G, output, sizeof output)) {
        return IMU_BUS_ERROR;
    }

    ImuSample result = {0};
    for (unsigned i = 0; i < 3; ++i) {
        const int32_t gyro = signed_le16(output + 2 * i);
        const int32_t accel = signed_le16(output + 6 + 2 * i);
        result.gyro_rad_s[i] = (float)gyro * (0.0175f * 3.14159265358979323846f / 180.0f);
        result.accel_mps2[i] = (float)accel * (0.000244f * 9.80665f);
        result.saturated |= gyro <= -32700 || gyro >= 32700 || accel <= -32700 || accel >= 32700;
    }
    *sample = result;
    return IMU_SAMPLE;
}
