











#include "main.h"

#ifndef __hal_step_gpio_h
#define __hal_step_gpio_h

#define Z_STEP_GPIO             GPIO2
#define Z_STEP_PIN              30U
#define Z_STEP_GPIO_MUXC        IOMUXC_GPIO_EMC_30_GPIO2_IO30
#define Z_STEP_SIOF             0
#define Z_STEP_GPIO_CONFGI      0x10B0U

#define Z_DIR_GPIO              GPIO2
#define Z_DIR_PIN               31U
#define Z_DIR_GPIO_MUXC         IOMUXC_GPIO_EMC_31_GPIO2_IO31
#define Z_DIR_SIOF              0
#define Z_DIR_GPIO_CONFGI       0x10B0U

#define Z_EN_GPIO               GPIO3
#define Z_EN_PIN                2U
#define Z_EN_GPIO_MUXC          IOMUXC_GPIO_EMC_34_GPIO3_IO02
#define Z_EN_SIOF               0
#define Z_EN_GPIO_CONFGI        0x10B0U

#define Z_LIMIT_GPIO            GPIO3
#define Z_LIMIT_PIN             3U
#define Z_LIMIT_GPIO_MUXC       IOMUXC_GPIO_EMC_35_GPIO3_IO03
#define Z_LIMIT_SIOF            0
#define Z_LIMIT_GPIO_CONFGI     0x01F081U


#endif
