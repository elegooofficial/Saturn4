







































#ifndef __MAIN_H__
#define __MAIN_H__


#include "MIMXRT1021.h"
#include "fastio_dlp_board.h"







#define NULL_OUT_Pin       -1
#define NULL_OUT_GPIO_Port -1


#define USB_SW_GPIO_Port   	GPIO2
#define USB_SW_Pin          1U
#define USB_SW_GPIO_MUXC    IOMUXC_GPIO_EMC_01_GPIO2_IO01
#define USB_SW_SIOF         0
#define USB_SW_GPIO_CONFGI  0x10B0U

#define ZMIN_GPIO_Port    GPIO3
#define ZMIN_Pin          3U
#define ZMIN_GPIO_MUXC    IOMUXC_GPIO_EMC_35_GPIO3_IO03
#define ZMIN_SIOF         0
#define ZMIN_GPIO_CONFGI  0x01F081U

#define Z_DIR_GPIO_Port   	GPIO2
#define Z_DIR_Pin           30U
#define Z_DIR_GPIO_MUXC    IOMUXC_GPIO_EMC_30_GPIO2_IO30
#define Z_DIR_SIOF         0
#define Z_DIR_GPIO_CONFGI  0x10B0U

#define Z_STEP_GPIO_Port   GPIO2
#define Z_STEP_Pin         31U
#define Z_STEP_GPIO_MUXC    IOMUXC_GPIO_EMC_31_GPIO2_IO31
#define Z_STEP_SIOF         0
#define Z_STEP_GPIO_CONFGI  0x10B0U

#define Z_ENA_GPIO_Port    GPIO3
#define Z_ENA_Pin          2U
#define Z_ENA_GPIO_MUXC    IOMUXC_GPIO_EMC_34_GPIO3_IO02
#define Z_ENA_SIOF         0
#define Z_ENA_GPIO_CONFGI  0x10B0U

#define SPI1_CS_CPLD_GPIO_Port    GPIO1
#define SPI1_CS_CPLD_Pin          11U
#define SPI1_CS_CPLD_GPIO_MUXC    IOMUXC_GPIO_AD_B0_11_GPIO1_IO11
#define SPI1_CS_CPLD_SIOF         0
#define SPI1_CS_CPLD_GPIO_CONFGI  0x10B0U

#define SPI1_CRC_GPIO_Port    GPIO1
#define SPI1_CRC_Pin          9U
#define SPI1_CRC_GPIO_MUXC    IOMUXC_GPIO_AD_B0_09_GPIO1_IO09
#define SPI1_CRC_SIOF         0
#define SPI1_CRC_GPIO_CONFGI  0x01F081U

#define SPI1_WAIT_GPIO_Port    GPIO2
#define SPI1_WAIT_Pin          28U
#define SPI1_WAIT_GPIO_MUXC    IOMUXC_GPIO_EMC_28_GPIO2_IO28
#define SPI1_WAIT_SIOF         0
#define SPI1_WAIT_GPIO_CONFGI  0x01F081U


#define CPLD_CLR_GPIO_Port    GPIO2
#define CPLD_CLR_Pin          15U
#define CPLD_CLR_GPIO_MUXC    IOMUXC_GPIO_EMC_15_GPIO2_IO15
#define CPLD_CLR_CPLD_SIOF         0
#define CPLD_CLR_CPLD_GPIO_CONFGI  0x10B0U

#define FSMC_LIGHT_GPIO_Port    GPIO3
#define FSMC_LIGHT_Pin          8U
#define FSMC_LIGHT_GPIO_MUXC    IOMUXC_GPIO_EMC_40_GPIO3_IO08
#define FSMC_LIGHT_SIOF         0
#define FSMC_LIGHT_GPIO_CONFGI  0x10B0U

#define BEEPER_TFT_GPIO_Port    GPIO3
#define BEEPER_TFT_Pin          4U
#define BEEPER_TFT_GPIO_MUXC    IOMUXC_GPIO_EMC_36_GPIO3_IO04
#define BEEPER_TFT_SIOF         0
#define BEEPER_TFT_GPIO_CONFGI  0x10B0U

#define TH_CS_GPIO_Port    GPIO2
#define TH_CS_Pin          11U
#define TH_CS_GPIO_MUXC    IOMUXC_GPIO_EMC_11_GPIO2_IO11
#define TH_CS_SIOF         0
#define TH_CS_GPIO_CONFGI  0x10B0U

#define FSMC_RST_GPIO_Port    GPIO3
#define FSMC_RST_Pin          7U
#define FSMC_RST_GPIO_MUXC    IOMUXC_GPIO_EMC_39_GPIO3_IO07
#define FSMC_RST_SIOF         0
#define FSMC_RST_GPIO_CONFGI  0x10B0U


#define CPLD_MIPI_EN_1V8_GPIO_Port    GPIO2
#define CPLD_MIPI_EN_1V8_Pin          9U
#define CPLD_MIPI_EN_1V8_GPIO_MUXC    IOMUXC_GPIO_EMC_09_GPIO2_IO09
#define CPLD_MIPI_EN_1V8_SIOF         0
#define CPLD_MIPI_EN_1V8_GPIO_CONFGI  0x10B0U

#define FAN0_GPIO_Port    GPIO3
#define FAN0_Pin          5U
#define FAN0_GPIO_MUXC    IOMUXC_GPIO_EMC_37_GPIO3_IO05
#define FAN0_SIOF         0
#define FAN0_GPIO_CONFGI  0x10B0U

#define FAN1_GPIO_Port    GPIO3
#define FAN1_Pin          6U
#define FAN1_GPIO_MUXC    IOMUXC_GPIO_EMC_38_GPIO3_IO06
#define FAN1_SIOF         0
#define FAN1_GPIO_CONFGI  0x10B0U

#define FAN2_GPIO_Port    GPIO3
#define FAN2_Pin          19U
#define FAN2_GPIO_MUXC    IOMUXC_GPIO_SD_B0_06_GPIO3_IO19
#define FAN2_SIOF         0
#define FAN2_GPIO_CONFGI  0x10B0U


#define UVLED_GPIO_Port    GPIO2
#define UVLED_Pin          29U
#define UVLED_GPIO_MUXC    IOMUXC_GPIO_EMC_29_GPIO2_IO29
#define UVLED_SIOF         0
#define UVLED_GPIO_CONFGI  0x10B0U




































#ifdef __cplusplus
 extern "C" {
#endif

#ifdef __cplusplus
}
#endif

#endif



