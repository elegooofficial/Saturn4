#ifndef __bsp_spi_h
#define __bsp_spi_h


#include "main.h"

#if defined(__cplusplus)
extern "C" {
#endif


#define TOUCH_LPSPI_CLK                                 CLOCK_GetFreq(kCLOCK_SysPllPfd2Clk) / 3
#define LPSPI_TOUCH_PORT                                LPSPI2
#define LPSPI_MASTER_CLK_FREQ                           CLOCK_GetFreq(kCLOCK_SysPllPfd2Clk) / 3


#define TOUCH_CS_GPIO                                   GPIO1
#define TOUCH_CS_PIN                                    8U
#define TOUCH_CS_GPIO_MUXC                              IOMUXC_GPIO_AD_B0_08_GPIO1_IO08
#define TOUCH_CS_SIOF                                   0

#if 1
#define TOUCH_A_SCK_GPIO                                GPIO1
#define TOUCH_A_SCK_PIN                                 9U
#define TOUCH_A_SCK_GPIO_MUXC                           IOMUXC_GPIO_AD_B0_09_GPIO1_IO09
#define TOUCH_A_SCK_SIOF                                0
#else
#define TOUCH_A_SCK_GPIO                                GPIO1
#define TOUCH_A_SCK_PIN                                 15U
#define TOUCH_A_SCK_GPIO_MUXC                           IOMUXC_GPIO_AD_B0_15_GPIO1_IO15
#define TOUCH_A_SCK_SIOF                                0
#endif

#define TOUCH_A_MISO_GPIO                               GPIO1
#define TOUCH_A_MISO_PIN                                14U
#define TOUCH_A_MISO_GPIO_MUXC                          IOMUXC_GPIO_AD_B0_14_GPIO1_IO14
#define TOUCH_A_MISO_SIOF                               0

#define TOUCH_A_MOSI_GPIO                               GPIO1
#define TOUCH_A_MOSI_PIN                                7U
#define TOUCH_A_MOSI_GPIO_MUXC                          IOMUXC_GPIO_AD_B0_07_GPIO1_IO07
#define TOUCH_A_MOSI_SIOF                               0

#define TOUCH_A_INT_GPIO                               GPIO2
#define TOUCH_A_INT_PIN                                14U
#define TOUCH_A_INT_GPIO_MUXC                          IOMUXC_GPIO_EMC_14_GPIO2_IO14
#define TOUCH_A_INT_SIOF                               0







#define TOUCH_CS_GPIO_CONFGI              (SRE_0_SLOW_SLEW_RATE| \
                                          DSE_6_R0_6| \
                                          SPEED_0_LOW_50MHz| \
                                          ODE_0_OPEN_DRAIN_DISABLED| \
                                          PKE_1_PULL_KEEPER_ENABLED| \
                                          PUE_1_PULL_SELECTED| \
                                          PUS_1_47K_OHM_PULL_UP| \
                                          HYS_0_HYSTERESIS_DISABLED)

#define TOUCH_A_MOSI_GPIO_CONFGI          (SRE_0_SLOW_SLEW_RATE| \
                                          DSE_6_R0_6| \
                                          SPEED_0_LOW_50MHz| \
                                          ODE_0_OPEN_DRAIN_DISABLED| \
                                          PKE_1_PULL_KEEPER_ENABLED| \
                                          PUE_1_PULL_SELECTED| \
                                          PUS_1_47K_OHM_PULL_UP| \
                                          HYS_0_HYSTERESIS_DISABLED)

#define TOUCH_A_SCK_GPIO_CONFGI           (SRE_0_SLOW_SLEW_RATE| \
                                          DSE_6_R0_6| \
                                          SPEED_0_LOW_50MHz| \
                                          ODE_0_OPEN_DRAIN_DISABLED| \
                                          PKE_1_PULL_KEEPER_ENABLED| \
                                          PUE_1_PULL_SELECTED| \
                                          PUS_1_47K_OHM_PULL_UP| \
                                          HYS_0_HYSTERESIS_DISABLED)

#define TOUCH_A_MISO_GPIO_CONFGI          (SRE_0_SLOW_SLEW_RATE| \
                                          DSE_6_R0_6| \
                                          SPEED_0_LOW_50MHz| \
                                          ODE_0_OPEN_DRAIN_DISABLED| \
                                          PKE_0_PULL_KEEPER_DISABLED| \
                                          PUE_1_PULL_SELECTED| \
                                          PUS_1_47K_OHM_PULL_UP| \
                                          HYS_0_HYSTERESIS_DISABLED)

#define TOUCH_A_INT_GPIO_CONFGI           (SRE_0_SLOW_SLEW_RATE| \
                                          DSE_6_R0_6| \
                                          SPEED_0_LOW_50MHz| \
                                          ODE_0_OPEN_DRAIN_DISABLED| \
                                          PKE_1_PULL_KEEPER_ENABLED| \
                                          PUE_1_PULL_SELECTED| \
                                          PUS_3_22K_OHM_PULL_UP| \
                                          HYS_0_HYSTERESIS_DISABLED)

#define FPGA_LPSPI_CLK                                  CLOCK_GetFreq(kCLOCK_SysPllPfd2Clk) / 3
#define FPGA_LPSPI_PORT                                 LPSPI1
#define FPGA_LPSPI_MASTER_DMA_MUX_BASE                  (DMAMUX)
#define FPGA_LPSPI_MASTER_DMA_RX_REQUEST_SOURCE         kDmaRequestMuxLPSPI1Rx
#define FPGA_LPSPI_MASTER_DMA_TX_REQUEST_SOURCE         kDmaRequestMuxLPSPI1Tx
#define FPGA_LPSPI_MASTER_DMA_BASE                      (DMA0)
#define FPGA_LPSPI_MASTER_DMA_RX_CHANNEL                0U
#define FPGA_LPSPI_MASTER_DMA_TX_CHANNEL                1U

#define FPGA_CS_GPIO                                    GPIO1
#define FPGA_CS_PIN                                     11U
#define FPGA_CS_GPIO_MUXC                               IOMUXC_GPIO_AD_B0_11_GPIO1_IO11
#define FPGA_CS_SIOF                                    0

#define FPGA_CS_GPIO_CONFGI               (SRE_0_SLOW_SLEW_RATE| \
                                          DSE_6_R0_6| \
                                          SPEED_1_MEDIUM_100MHz| \
                                          ODE_0_OPEN_DRAIN_DISABLED| \
                                          PKE_1_PULL_KEEPER_ENABLED| \
                                          PUE_1_PULL_SELECTED| \
                                          PUS_1_47K_OHM_PULL_UP| \
                                          HYS_0_HYSTERESIS_DISABLED)                          
                                          
extern uint8_t FPGA_TRANS_FINISH;








  






void BspTouchSpiInit(void);
void BspTouchSpiPinInit(void);
void BspTouchSpiInitAll(void);
void touchWriteEnable(void);
void touchWriteDisable(void);
void Touch_lpspiTransReviceBuff(uint8_t *writeDate, uint8_t *readDate, uint32_t size);
uint8_t Touch_lpspiTransReviceByte(uint8_t writeDate);
uint8_t Touch_ReadWriteByte(uint8_t Txdate);

uint16_t Touch_ReadWrite2Byte(uint8_t cmd);


void BspLpSpieDmaInit(void);
void FPGA_LpspiDmaEnable(void);
void FPGA_LpspiDmaDisable(void);
void FPGA_LpspiEDmaTrans(uint8_t *buff, uint16_t buffSize);

void BspFpgaSpiInit(uint32_t bit_wide);
void BspFpgaSpiInit_change(uint32_t bit_wide,uint16_t baud);
void BspFpgaSpiPinInit(void);
void BspFpgaSpiInitAll(void);
uint8_t FPGA_LpspiTransReviceByte(uint8_t writeDate);
void FPGA_LpspiTransReviceBuff(uint8_t *writeDate, uint8_t *readDate, uint32_t numByteSend);
void FPGA_LpspiTransReviceBuff2(uint8_t *writeDate, uint32_t numByteSend);
void fpgaWriteEnable(void);
void fpgaWriteDisable(void);


void Wait_FPGA_trans(void);
uint8_t SPI1_ReadWriteByte(uint8_t Txdate);


void analogSpiGpioInit(void);
void analogSpiWrite(uint8_t data);
uint8_t analogSpiRead(uint8_t data);
uint16_t analogSpiRead2Byte(uint8_t data);

uint8_t dwt_init();
void dwt_delay_us(volatile uint32_t au32_milliseconds);

#if defined(__cplusplus)
  }
#endif

#endif

