#ifndef HEAD_CLOCK_SETUP_H
#define HEAD_CLOCK_SETUP_H

static bool setup_clock(void)
{
    const spc_active_mode_core_ldo_option_t ldo = {
        .CoreLDOVoltage = kSPC_CoreLDO_NormalVoltage,
        .CoreLDODriveStrength = kSPC_CoreLDO_NormalDriveStrength,
    };
    if (SPC_SetActiveModeCoreLDORegulatorConfig(SPC0, &ldo) != kStatus_Success) {
        return false;
    }
    FMU0->FCTRL = (FMU0->FCTRL & ~FMU_FCTRL_RWSC_MASK) | FMU_FCTRL_RWSC(2u);
    spc_sram_voltage_config_t sram = {
        .operateVoltage = kSPC_sramOperateAt1P1V,
        .requestVoltageUpdate = true,
    };
    SPC_SetSRAMOperateVoltage(SPC0, &sram);
    if (CLOCK_SetupFRO12MClocking() != kStatus_Success ||
        CLOCK_SetupFROHFClocking(CORE_HZ) != kStatus_Success) {
        return false;
    }
    CLOCK_SetClockDiv(kCLOCK_DivAHBCLK, 1u);
    CLOCK_AttachClk(kFRO_HF_to_MAIN_CLK);
    SystemCoreClock = CLOCK_GetCoreSysClkFreq();
    return SystemCoreClock == CORE_HZ;
}

#endif
