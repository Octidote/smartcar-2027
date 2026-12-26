#include "si24_bench_bus.h"
#include "fsl_clock.h"

#if defined(CPU_MCXA153VLH)
#include "fsl_port.h"
#include "fsl_reset.h"
#define RADIO_SPI LPSPI1
static const Si24Role role = SI24_HEAD;

static void csn(bool high)
{
    if (high) GPIO3->PSOR = 1u << 11;
    else GPIO3->PCOR = 1u << 11;
}

static void ce(void *context, bool high)
{
    (void)context;
    if (high) GPIO3->PSOR = 1u;
    else GPIO3->PCOR = 1u;
}

static uint32_t pins(void)
{
    CLOCK_EnableClock(kCLOCK_GatePORT3);
    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);
    ce(NULL, false);
    csn(true);
    GPIO3->PDDR |= 1u | (1u << 11);
    const port_pin_config_t io = {.mux = kPORT_MuxAsGpio, .inputBuffer = kPORT_InputBufferDisable};
    const port_pin_config_t out = {.mux = kPORT_MuxAlt2, .inputBuffer = kPORT_InputBufferDisable};
    const port_pin_config_t in = {.mux = kPORT_MuxAlt2, .inputBuffer = kPORT_InputBufferEnable};
    PORT_SetPinConfig(PORT3, 0u, &io);
    PORT_SetPinConfig(PORT3, 11u, &io);
    PORT_SetPinConfig(PORT3, 8u, &out);
    PORT_SetPinConfig(PORT3, 9u, &in);
    PORT_SetPinConfig(PORT3, 10u, &out);
    CLOCK_AttachClk(kFRO12M_to_LPSPI1);
    CLOCK_SetClockDiv(kCLOCK_DivLPSPI1, 1u);
    CLOCK_EnableClock(kCLOCK_GateLPSPI1);
    RESET_ReleasePeripheralReset(kLPSPI1_RST_SHIFT_RSTn);
    return CLOCK_GetLpspiClkFreq(1u);
}
#elif defined(CPU_MIMXRT1186CVJ8C_cm33)
#include "fsl_iomuxc.h"
#include "fsl_rgpio.h"
#define RADIO_SPI LPSPI4
static const Si24Role role = SI24_BODY;

static void csn(bool high) { RGPIO_PinWrite(RGPIO2, 25u, (uint8_t)high); }
static void ce(void *context, bool high)
{
    (void)context;
    RGPIO_PinWrite(RGPIO2, 17u, (uint8_t)high);
}

static uint32_t pins(void)
{
    CLOCK_EnableClock(kCLOCK_Iomuxc1);
    CLOCK_EnableClock(kCLOCK_Gpio2);
    const rgpio_pin_config_t low = {.pinDirection = kRGPIO_DigitalOutput, .outputLogic = 0u};
    const rgpio_pin_config_t high = {.pinDirection = kRGPIO_DigitalOutput, .outputLogic = 1u};
    RGPIO_PinInit(RGPIO2, 17u, &low);
    RGPIO_PinInit(RGPIO2, 25u, &high);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_17_GPIO2_IO17, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_25_GPIO2_IO25, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_22_LPSPI4_SCK, 0u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_23_LPSPI4_SIN, 1u);
    IOMUXC_SetPinMux(IOMUXC_GPIO_EMC_B1_24_LPSPI4_SOUT, 0u);
    CLOCK_EnableClock(kCLOCK_Lpspi4);
    return CLOCK_GetRootClockFreq(kCLOCK_Root_Lpspi0304);
}
#else
#error Unsupported Si24R1 bench target
#endif

static uint32_t tick, fractional, elapsed_ms;
static uint32_t elapsed(uint32_t start) { return (start - SysTick->VAL) & SysTick_LOAD_RELOAD_Msk; }

static uint32_t millis(void *context)
{
    (void)context;
    const uint32_t now = SysTick->VAL;
    fractional += (tick - now) & SysTick_LOAD_RELOAD_Msk;
    tick = now;
    const uint32_t period = SystemCoreClock / 1000u;
    elapsed_ms += fractional / period;
    fractional %= period;
    return elapsed_ms;
}

static void wait_us(void *context, uint32_t us)
{
    (void)context;
    const uint32_t cycles = ((SystemCoreClock + 999999u) / 1000000u) * us;
    const uint32_t start = SysTick->VAL;
    while (elapsed(start) < cycles) {}
}

static bool wait_flag(uint32_t start, uint32_t mask, uint32_t wanted)
{
    for (;;) {
        const uint32_t status = RADIO_SPI->SR;
        if ((status & (LPSPI_SR_TEF_MASK | LPSPI_SR_REF_MASK)) ||
            elapsed(start) >= SystemCoreClock / 5000u) return false;
        if ((status & mask) == wanted) return true;
    }
}

/* Software CSN stays asserted across the command and every 8-bit data frame.
 * SysTick counts down without interrupts even while the ADC DMA IRQ runs. */
static bool exchange(void *context, const uint8_t *tx, uint8_t *rx, size_t count)
{
    const uint32_t start = SysTick->VAL;
    csn(false);
    wait_us(context, 1u);
    bool ok = true;
    for (size_t i = 0; i < count; ++i) {
        if (!wait_flag(start, LPSPI_SR_TDF_MASK, LPSPI_SR_TDF_MASK)) { ok = false; break; }
        RADIO_SPI->TDR = tx[i];
        if (!wait_flag(start, LPSPI_SR_RDF_MASK, LPSPI_SR_RDF_MASK)) { ok = false; break; }
        rx[i] = (uint8_t)RADIO_SPI->RDR;
    }
    ok = ok && wait_flag(start, LPSPI_SR_MBF_MASK, 0u);
    wait_us(context, 1u);
    csn(true);
    wait_us(context, 1u);
    return ok;
}

bool si24_bench_open(Si24Link *link)
{
    const uint32_t hz = pins();
    const uint32_t divisor = (hz + 2999999u) / 3000000u;
    if (divisor < 2u || divisor > 257u || SystemCoreClock < 1000000u) return false;
    RADIO_SPI->CR = LPSPI_CR_RST_MASK;
    RADIO_SPI->CR = 0u;
    RADIO_SPI->CFGR1 = LPSPI_CFGR1_MASTER_MASK;
    RADIO_SPI->CCR = LPSPI_CCR_SCKDIV(divisor - 2u);
    RADIO_SPI->FCR = 0u;
    RADIO_SPI->CR = LPSPI_CR_MEN_MASK;
    RADIO_SPI->TCR = LPSPI_TCR_FRAMESZ(7u);
    tick = SysTick->VAL;
    fractional = elapsed_ms = 0;
    while (millis(NULL) < 105u) {}
    const Si24Bus bus = {NULL, exchange, ce, wait_us, millis};
#ifdef RADIO_NRF24L01
    static const uint8_t address[5] = {0xd3, 0x97, 0x4c, 0xb6, 0x2e};
#else
    static const uint8_t address[5] = {0xb3, 0xe2, 0x36, 0x6c, 0x91};
#endif
    return si24_init(link, bus, role, SI24_BENCH_CHANNEL, address);
}
