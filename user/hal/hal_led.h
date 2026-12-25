











#ifndef __hal_led_h_
#define __hal_led_h_

#include "main.h"


#define LED_GPIO            GPIO2
#define LED_PIN             9U
#define LED_GPIO_MUXC       IOMUXC_GPIO_EMC_09_GPIO2_IO09
#define LED_SIOF            0
#define LED_GPIO_CONFGI     0x10B0U


#if defined(__cplusplus)
extern "C" {
#endif

void HalLedInit(void);
void HalLedOn(void);
void HalLedOff(void);
void HalLedTest(void);
void HalLedToggle(void);

#if defined(__cplusplus)
}
#endif

#endif
