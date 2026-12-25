























#include "clock_config.h"
#include "fsl_iomuxc.h"












void BOARD_InitBootClocks(void)
{
    BOARD_BootClockRUN();
}









































































const clock_sys_pll_config_t sysPllConfig_BOARD_BootClockRUN =
    {
        .loopDivider = 1,
        .numerator = 0,
        .denominator = 1,
        .src = 0,
    };
const clock_enet_pll_config_t enetPllConfig_BOARD_BootClockRUN =
    {
        .enableClkOutput = true,
        .enableClkOutput500M = true,
        .enableClkOutput25M = true,
        .loopDivider = 1,
        .src = 0,
    };



void BOARD_BootClockRUN(void)
{

    XTALOSC24M->OSC_CONFIG2 |= XTALOSC24M_OSC_CONFIG2_ENABLE_1M_MASK;

    XTALOSC24M->OSC_CONFIG2 &= ~XTALOSC24M_OSC_CONFIG2_MUX_1M_MASK;

    CLOCK_SetXtalFreq(24000000U);

    CLOCK_InitExternalClk(0);

    CLOCK_InitRcOsc24M();

    CLOCK_SwitchOsc(kCLOCK_XtalOsc);

    CCM->CCR = (CCM->CCR & (~CCM_CCR_OSCNT_MASK)) | CCM_CCR_OSCNT(127);

    CLOCK_SetMux(kCLOCK_PeriphClk2Mux, 1);
    CLOCK_SetMux(kCLOCK_PeriphMux, 1);

    DCDC->REG3 = (DCDC->REG3 & (~DCDC_REG3_TRG_MASK)) | DCDC_REG3_TRG(0x12);

    while (DCDC_REG0_STS_DC_OK_MASK != (DCDC_REG0_STS_DC_OK_MASK & DCDC->REG0))
    {
    }

    CLOCK_SetDiv(kCLOCK_AhbDiv, 0);

    CLOCK_DisableClock(kCLOCK_Adc1);
    CLOCK_DisableClock(kCLOCK_Adc2);
    CLOCK_DisableClock(kCLOCK_Xbar1);
    CLOCK_DisableClock(kCLOCK_Xbar2);

    CLOCK_SetDiv(kCLOCK_IpgDiv, 3);

    CLOCK_SetDiv(kCLOCK_ArmDiv, 0);

    CLOCK_SetDiv(kCLOCK_PeriphClk2Div, 0);

    CLOCK_DisableClock(kCLOCK_Gpt1);
    CLOCK_DisableClock(kCLOCK_Gpt1S);
    CLOCK_DisableClock(kCLOCK_Gpt2);
    CLOCK_DisableClock(kCLOCK_Gpt2S);
    CLOCK_DisableClock(kCLOCK_Pit);

    CLOCK_SetDiv(kCLOCK_PerclkDiv, 0);

    CLOCK_DisableClock(kCLOCK_Usdhc1);

    CLOCK_SetDiv(kCLOCK_Usdhc1Div, 1);

    CLOCK_SetMux(kCLOCK_Usdhc1Mux, 0);

    CLOCK_DisableClock(kCLOCK_Usdhc2);

    CLOCK_SetDiv(kCLOCK_Usdhc2Div, 1);

    CLOCK_SetMux(kCLOCK_Usdhc2Mux, 0);



#ifndef SKIP_SYSCLK_INIT

    CLOCK_DisableClock(kCLOCK_Semc);

    CLOCK_SetDiv(kCLOCK_SemcDiv, 4);

    CLOCK_SetMux(kCLOCK_SemcAltMux, 0);

    CLOCK_SetMux(kCLOCK_SemcMux, 0);
#endif



#if !(defined(XIP_EXTERNAL_FLASH) && (XIP_EXTERNAL_FLASH == 1))

    CLOCK_DisableClock(kCLOCK_FlexSpi);

    CLOCK_SetDiv(kCLOCK_FlexspiDiv, 1);

    CLOCK_SetMux(kCLOCK_FlexspiMux, 0);
#endif

    CLOCK_DisableClock(kCLOCK_Lpspi1);
    CLOCK_DisableClock(kCLOCK_Lpspi2);
    CLOCK_DisableClock(kCLOCK_Lpspi3);
    CLOCK_DisableClock(kCLOCK_Lpspi4);

    CLOCK_SetDiv(kCLOCK_LpspiDiv, 3);

    CLOCK_SetMux(kCLOCK_LpspiMux, 2);

    CLOCK_DisableClock(kCLOCK_Trace);

    CLOCK_SetDiv(kCLOCK_TraceDiv, 3);

    CLOCK_SetMux(kCLOCK_TraceMux, 0);

    CLOCK_DisableClock(kCLOCK_Sai1);

    CLOCK_SetDiv(kCLOCK_Sai1PreDiv, 3);

    CLOCK_SetDiv(kCLOCK_Sai1Div, 1);

    CLOCK_SetMux(kCLOCK_Sai1Mux, 0);

    CLOCK_DisableClock(kCLOCK_Sai2);

    CLOCK_SetDiv(kCLOCK_Sai2PreDiv, 3);

    CLOCK_SetDiv(kCLOCK_Sai2Div, 1);

    CLOCK_SetMux(kCLOCK_Sai2Mux, 0);

    CLOCK_DisableClock(kCLOCK_Sai3);

    CLOCK_SetDiv(kCLOCK_Sai3PreDiv, 3);

    CLOCK_SetDiv(kCLOCK_Sai3Div, 1);

    CLOCK_SetMux(kCLOCK_Sai3Mux, 0);

    CLOCK_DisableClock(kCLOCK_Lpi2c1);
    CLOCK_DisableClock(kCLOCK_Lpi2c2);
    CLOCK_DisableClock(kCLOCK_Lpi2c3);

    CLOCK_SetDiv(kCLOCK_Lpi2cDiv, 0);

    CLOCK_SetMux(kCLOCK_Lpi2cMux, 0);

    CLOCK_DisableClock(kCLOCK_Can1);
    CLOCK_DisableClock(kCLOCK_Can2);
    CLOCK_DisableClock(kCLOCK_Can1S);
    CLOCK_DisableClock(kCLOCK_Can2S);

    CLOCK_SetDiv(kCLOCK_CanDiv, 1);

    CLOCK_SetMux(kCLOCK_CanMux, 2);

    CLOCK_DisableClock(kCLOCK_Lpuart1);
    CLOCK_DisableClock(kCLOCK_Lpuart2);
    CLOCK_DisableClock(kCLOCK_Lpuart3);
    CLOCK_DisableClock(kCLOCK_Lpuart4);
    CLOCK_DisableClock(kCLOCK_Lpuart5);
    CLOCK_DisableClock(kCLOCK_Lpuart6);
    CLOCK_DisableClock(kCLOCK_Lpuart7);
    CLOCK_DisableClock(kCLOCK_Lpuart8);

    CLOCK_SetDiv(kCLOCK_UartDiv, 0);

    CLOCK_SetMux(kCLOCK_UartMux, 1);

    CLOCK_DisableClock(kCLOCK_Spdif);

    CLOCK_SetDiv(kCLOCK_Spdif0PreDiv, 1);

    CLOCK_SetDiv(kCLOCK_Spdif0Div, 7);

    CLOCK_SetMux(kCLOCK_SpdifMux, 3);

    CLOCK_DisableClock(kCLOCK_Flexio1);

    CLOCK_SetDiv(kCLOCK_Flexio1PreDiv, 0);

    CLOCK_SetDiv(kCLOCK_Flexio1Div, 0);

    CLOCK_SetMux(kCLOCK_Flexio1Mux, 1);

    CLOCK_SetMux(kCLOCK_Pll3SwMux, 0);



#ifndef SKIP_SYSCLK_INIT
#if defined(XIP_BOOT_HEADER_DCD_ENABLE) && (XIP_BOOT_HEADER_DCD_ENABLE == 1)
    #warning "SKIP_SYSCLK_INIT should be defined to keep system pll (selected to be SEMC source clock in SDK projects) unchanged."
#endif

    CLOCK_InitSysPll(&sysPllConfig_BOARD_BootClockRUN);

    CLOCK_InitSysPfd(kCLOCK_Pfd0, 27);

    CLOCK_InitSysPfd(kCLOCK_Pfd1, 16);

    CLOCK_InitSysPfd(kCLOCK_Pfd2, 24);

    CLOCK_InitSysPfd(kCLOCK_Pfd3, 16);
#endif



#if !(defined(XIP_EXTERNAL_FLASH) && (XIP_EXTERNAL_FLASH == 1))

    CLOCK_DeinitUsb1Pll();

    CCM_ANALOG->PLL_USB1 |= CCM_ANALOG_PLL_USB1_EN_USB_CLKS_MASK;

    CLOCK_SetPllBypass(CCM_ANALOG, kCLOCK_PllUsb1, 1);

    CCM_ANALOG->PLL_USB1 |= CCM_ANALOG_PLL_USB1_ENABLE_MASK;
#endif

    CLOCK_DeinitAudioPll();

    CLOCK_SetPllBypass(CCM_ANALOG, kCLOCK_PllAudio, 1);

    CCM_ANALOG->MISC2 &= ~CCM_ANALOG_MISC2_AUDIO_DIV_LSB_MASK;
    CCM_ANALOG->MISC2 &= ~CCM_ANALOG_MISC2_AUDIO_DIV_MSB_MASK;

    CCM_ANALOG->PLL_AUDIO |= CCM_ANALOG_PLL_AUDIO_ENABLE_MASK;

    CLOCK_InitEnetPll(&enetPllConfig_BOARD_BootClockRUN);

    CLOCK_SetMux(kCLOCK_PrePeriphMux, 3);

    CLOCK_SetMux(kCLOCK_PeriphMux, 0);

    CLOCK_SetMux(kCLOCK_PeriphClk2Mux, 0);

    CLOCK_SetMux(kCLOCK_PerclkMux, 1);

    CCM->CCOSR = (CCM->CCOSR & (~CCM_CCOSR_CLKO1_DIV_MASK)) | CCM_CCOSR_CLKO1_DIV(0);

    CCM->CCOSR = (CCM->CCOSR & (~CCM_CCOSR_CLKO1_SEL_MASK)) | CCM_CCOSR_CLKO1_SEL(1);

    CCM->CCOSR = (CCM->CCOSR & (~CCM_CCOSR_CLKO2_DIV_MASK)) | CCM_CCOSR_CLKO2_DIV(0);

    CCM->CCOSR = (CCM->CCOSR & (~CCM_CCOSR_CLKO2_SEL_MASK)) | CCM_CCOSR_CLKO2_SEL(3);

    CCM->CCOSR &= ~CCM_CCOSR_CLK_OUT_SEL_MASK;

    CCM->CCOSR &= ~CCM_CCOSR_CLKO1_EN_MASK;

    CCM->CCOSR &= ~CCM_CCOSR_CLKO2_EN_MASK;

    IOMUXC_SetSaiMClkClockSource(IOMUXC_GPR, kIOMUXC_GPR_SAI1MClk1Sel, 0);

    IOMUXC_SetSaiMClkClockSource(IOMUXC_GPR, kIOMUXC_GPR_SAI1MClk2Sel, 0);

    IOMUXC_SetSaiMClkClockSource(IOMUXC_GPR, kIOMUXC_GPR_SAI1MClk3Sel, 0);

    IOMUXC_SetSaiMClkClockSource(IOMUXC_GPR, kIOMUXC_GPR_SAI2MClk3Sel, 0);

    IOMUXC_SetSaiMClkClockSource(IOMUXC_GPR, kIOMUXC_GPR_SAI3MClk3Sel, 0);

    IOMUXC_MQSConfig(IOMUXC_GPR,kIOMUXC_MqsPwmOverSampleRate32, 0);

#if defined(IOMUXC_GPR_GPR1_ENET_REF_CLK_DIR_MASK)
    IOMUXC_GPR->GPR1 &= ~IOMUXC_GPR_GPR1_ENET_REF_CLK_DIR_MASK;
#elif defined(IOMUXC_GPR_GPR1_ENET1_TX_CLK_DIR_MASK)

    IOMUXC_GPR->GPR1 &= ~IOMUXC_GPR_GPR1_ENET1_TX_CLK_DIR_MASK;
#else
#error "Neither IOMUXC_GPR_GPR1_ENET_REF_CLK_DIR_MASK nor IOMUXC_GPR_GPR1_ENET1_TX_CLK_DIR_MASK is defined."
#endif

    IOMUXC_GPR->GPR5 &= ~IOMUXC_GPR_GPR5_VREF_1M_CLK_GPT1_MASK;

    IOMUXC_GPR->GPR5 &= ~IOMUXC_GPR_GPR5_VREF_1M_CLK_GPT2_MASK;

    SystemCoreClock = BOARD_BOOTCLOCKRUN_CORE_CLOCK;
}

