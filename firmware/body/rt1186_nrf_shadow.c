/* FRDM-IMXRT1186 CM33, debugger load into RAM only. No motor, watchdog,
 * start/stop or power control output is connected to any observation. */
#include "nrf_shadow.h"
#include "board.h"
#include "fsl_iomuxc.h"
#include "fsl_rgpio.h"
#if NRF_SHADOW_SENSORS
#include "fsl_lpi2c.h"
#include "rt1186_encoders.h"
#endif

static Si24Link radio;

static void outputs_off(void)
{
    CLOCK_EnableClock(kCLOCK_Iomuxc1);
    CLOCK_EnableClock(kCLOCK_Iomuxc2);
    CLOCK_EnableClock(kCLOCK_Gpio4);
    const rgpio_pin_config_t low = {.pinDirection = kRGPIO_DigitalOutput, .outputLogic = 0u};
    RGPIO_PinInit(RGPIO4, 12u, &low);
    RGPIO_PinInit(RGPIO4, 16u, &low);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_12_GPIO4_IO12, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_16_GPIO4_IO16, 0u);
}

static uint32_t millis(void)
{
    return radio.bus.millis(radio.bus.context);
}

#if NRF_SHADOW_SENSORS
/* The IMU bus is slower than a radio poll. Keep the transfers interrupt
 * driven; service the RX and 5 ms controller between I2C interrupts. */
enum { I2C_BAUD = 100000, TIMEOUT_MS = 4, WAIT_STATUS = 1, WAIT_DATA = 2 };
static lpi2c_master_handle_t handle;
static volatile bool done;
static volatile status_t transfer_status;
static uint32_t state, since, last_check;
static uint8_t sample_bytes[12], ready_flags;

static void complete(LPI2C_Type *base, lpi2c_master_handle_t *h, status_t status, void *user)
{
    (void)base;
    (void)h;
    (void)user;
    transfer_status = status;
    done = true;
}

static bool begin(uint8_t addr, uint8_t reg, lpi2c_direction_t direction, uint8_t *bytes, size_t size)
{
    lpi2c_master_transfer_t cmd = {.slaveAddress = addr, .direction = direction, .subaddress = reg,
                                  .subaddressSize = 1u, .data = bytes, .dataSize = size};
    done = false;
    since = millis();
    return LPI2C_MasterTransferNonBlocking(LPI2C3, &handle, &cmd) == kStatus_Success;
}

static void cancel(void)
{
    const uint32_t irq = DisableGlobalIRQ();
    LPI2C_MasterTransferAbort(LPI2C3, &handle);
    EnableGlobalIRQ(irq);
}

static bool wait_transfer(void)
{
    while (!done) {
        if (millis() - since >= TIMEOUT_MS) {
            cancel();
            return false;
        }
    }
    return transfer_status == kStatus_Success;
}

static bool read_config(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, size_t n)
{
    (void)ctx;
    return begin(addr, reg, kLPI2C_Read, data, n) && wait_transfer();
}

static bool write_config(void *ctx, uint8_t addr, uint8_t reg, uint8_t data)
{
    (void)ctx;
    return begin(addr, reg, kLPI2C_Write, &data, 1u) && wait_transfer();
}

static void delay_ms(void *ctx, uint32_t duration)
{
    (void)ctx;
    const uint32_t start = millis();
    while (millis() - start < duration) {}
}

static bool init_sensors(void)
{
    const uint32_t hz = CLOCK_GetRootClockFreq(kCLOCK_Root_Lpi2c0304);
    if (hz < I2C_BAUD * 8u || !rt1186_encoders_init()) return false;
    IOMUXC_SetPinConfig(IOMUXC_GPIO_AD_18_LPI2C3_SCL, IOMUXC_SW_PAD_CTL_PAD_ODE_MASK);
    IOMUXC_SetPinConfig(IOMUXC_GPIO_AD_19_LPI2C3_SDA, IOMUXC_SW_PAD_CTL_PAD_ODE_MASK);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_18_LPI2C3_SCL, 1u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_AD_19_LPI2C3_SDA, 1u);
    lpi2c_master_config_t cfg;
    LPI2C_MasterGetDefaultConfig(&cfg);
    cfg.baudRate_Hz = I2C_BAUD;
    cfg.pinLowTimeout_ns = 2000000u;
    LPI2C_MasterInit(LPI2C3, &cfg, hz);
    NVIC_SetPriority(LPI2C3_IRQn, 2u);
    LPI2C_MasterTransferCreateHandle(LPI2C3, &handle, complete, NULL);
    const ImuBus bus = {.read = read_config, .write = write_config, .delay_ms = delay_ms};
    return imu_configure(&bus);
}

/* Decode with the exact IMU driver. Supply it only the completed readout. */
static bool cached(void *ctx, uint8_t addr, uint8_t reg, uint8_t *bytes, size_t n)
{
    (void)ctx;
    if (addr != IMU_I2C_ADDRESS) return false;
    if (reg == 0x1eu && n == 1u) {
        *bytes = ready_flags;
        return true;
    }
    if (reg != 0x22u || n != sizeof sample_bytes) return false;
    for (size_t i = 0; i < n; ++i) bytes[i] = sample_bytes[i];
    return true;
}

static bool service_imu(uint32_t now)
{
    if (state != 0u) {
        if (now - since >= TIMEOUT_MS) {
            cancel();
            return false;
        }
        if (!done) return true;
        if (transfer_status != kStatus_Success) return false;
        if (state == WAIT_STATUS && (ready_flags & 3u) == 3u) {
            state = WAIT_DATA;
            return begin(IMU_I2C_ADDRESS, 0x22u, kLPI2C_Read, sample_bytes, sizeof sample_bytes);
        }
        if (state == WAIT_DATA) {
            const ImuBus bus = {.read = cached};
            TimedImu sample = {.time_ms = last_check};
            if (imu_read_sample(&bus, &sample.imu) != IMU_SAMPLE) return false;
            shadow_input(&sample);
        }
        state = 0u;
    }
    if (last_check == now || !shadow_report.ready) return true;
    last_check = now;
    state = WAIT_STATUS;
    return begin(IMU_I2C_ADDRESS, 0x1eu, kLPI2C_Read, &ready_flags, 1u);
}
#endif

int main(void)
{
    BOARD_CommonSetting();
    BOARD_ConfigMPU();
    BOARD_InitBootClocks();
    outputs_off();
    SysTick->LOAD = SysTick_LOAD_RELOAD_Msk;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    if (!si24_bench_open(&radio)) {
        shadow_abort(SHADOW_RADIO, 0u);
    } else {
#if NRF_SHADOW_SENSORS
        if (!init_sensors()) {
            shadow_abort(SHADOW_SENSOR, millis());
        } else {
            /* Flush any pre-configuration packets. Never count them as a run. */
            uint8_t discard[HEAD_FRAME_SIZE];
            uint32_t time_ms;
            delay_ms(NULL, 3u);
            if (si24_poll(&radio, discard, &time_ms) != SI24_GAP) shadow_abort(SHADOW_RADIO, millis());
        }
#endif
        if (!shadow_report.reason) shadow_begin(millis());
        uint32_t last = millis() - 1u;
        while (shadow_report.ready) {
            const uint32_t now = millis();
#if NRF_SHADOW_SENSORS
            if (!service_imu(now)) {
                ++shadow_report.bus_errors;
                shadow_abort(SHADOW_SENSOR, now);
                break;
            }
#endif
            if (now == last) continue;
            last = now;
            shadow_poll(&radio, now);
            const uint32_t after = millis();
#if NRF_SHADOW_SENSORS
            uint32_t phase = 0u;
            const WheelEncoders counts = rt1186_encoders_sample(after, &phase);
            shadow_report.phase_errors |= phase;
            if (!counts.valid) shadow_abort(SHADOW_SENSOR, after);
            shadow_clock(after, &counts);
#else
            shadow_clock(after, NULL);
#endif
        }
#if NRF_SHADOW_SENSORS
        if (state != 0u) cancel();
#endif
        radio.bus.ce(radio.bus.context, false);
    }
    outputs_off();
    for (;;) __WFI();
}
