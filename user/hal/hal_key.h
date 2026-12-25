











#ifndef __hal_key_h
#define __hal_key_h

#include "main.h"

#define KEY_GPIO            GPIO5
#define KEY_PIN             0U
#define KEY_GPIO_MUXC       IOMUXC_SNVS_WAKEUP_GPIO5_IO00
#define KEY_SIOF            0
#define KEY_GPIO_CONFGI     0x01F081U


void HalKeyInit(void);
uint32_t HalKeyRead(void);
void HalKeyTest(void);

#endif

