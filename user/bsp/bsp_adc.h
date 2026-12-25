#ifndef __bsp_adc_h
#define __bsp_adc_h

#include "main.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define ADC_THM_GPIO                                GPIO1
#define ADC_THM_PIN                                 15U
#define ADC_THM_GPIO_MUXC                           IOMUXC_GPIO_AD_B0_15_GPIO1_IO15
#define ADC_THM_SIOF                                0

#define ADC_THM_PORT                                ADC1
#define ADC_THM_CH                                  2
#define ADC_THM_GROUP                               0

void BspAdcInit();

#if defined(__cplusplus)
}
#endif

#endif
