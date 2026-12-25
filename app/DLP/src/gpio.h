




 
#include "main.h"

#if defined(__cplusplus)
extern "C" {
#endif


typedef unsigned int u32;
typedef unsigned char u8;













#define NEW_SET   1

#if NEW_SET
#define DLP_JTAG_SCK_GPIO                                   GPIO1
#define DLP_JTAG_SCK_PIN                                    15U
#define DLP_JTAG_SCK_GPIO_MUXC                              IOMUXC_GPIO_AD_B0_15_GPIO1_IO15
#define DLP_JTAG_SCK_SIOF                                   0

#define DLP_JTAG_MOSI_GPIO                                  GPIO1	
#define DLP_JTAG_MOSI_PIN                                   7U		
#define DLP_JTAG_MOSI_GPIO_MUXC                             IOMUXC_GPIO_AD_B0_07_GPIO1_IO07
#define DLP_JTAG_MOSI_SIOF                                  0

#define DLP_JTAG_MISO_GPIO                                  GPIO1		
#define DLP_JTAG_MISO_PIN                                   14U			
#define DLP_JTAG_MISO_GPIO_MUXC                             IOMUXC_GPIO_AD_B0_14_GPIO1_IO14
#define DLP_JTAG_MISO_SIOF                                  0

#define DLP_JTAG_TMS_GPIO                                   GPIO1
#define DLP_JTAG_TMS_PIN                                    8U
#define DLP_JTAG_TMS_GPIO_MUXC                              IOMUXC_GPIO_AD_B0_08_GPIO1_IO08
#define DLP_JTAG_TMS_SIOF                                   0
#else
#define DLP_JTAG_SCK_GPIO                                   GPIO2
#define DLP_JTAG_SCK_PIN                                    19U
#define DLP_JTAG_SCK_GPIO_MUXC                              IOMUXC_GPIO_EMC_19_GPIO2_IO19
#define DLP_JTAG_SCK_SIOF                                   0

#define DLP_JTAG_MOSI_GPIO                                  GPIO2
#define DLP_JTAG_MOSI_PIN                                   22U
#define DLP_JTAG_MOSI_GPIO_MUXC                             IOMUXC_GPIO_EMC_22_GPIO2_IO22
#define DLP_JTAG_MOSI_SIOF                                  0

#define DLP_JTAG_MISO_GPIO                                  GPIO2
#define DLP_JTAG_MISO_PIN                                   20U
#define DLP_JTAG_MISO_GPIO_MUXC                             IOMUXC_GPIO_EMC_20_GPIO2_IO20
#define DLP_JTAG_MISO_SIOF                                  0

#define DLP_JTAG_TMS_GPIO                                   GPIO2
#define DLP_JTAG_TMS_PIN                                    21U
#define DLP_JTAG_TMS_GPIO_MUXC                              IOMUXC_GPIO_EMC_20_GPIO2_IO20
#define DLP_JTAG_TMS_SIOF                                   0

#endif


void Print_Logo(void);


void GPIO_SetDir(volatile u32 *Gpio_Baseaddr, volatile u32 Value);
void Anlogic_Calibration(void);
void TMS_Wr(u8 value);
void TCK_Wr(u8 value);
u8 TDO_Rd(void);
void TDI_Wr(u8 value);
void Cfg_UIO(void);
void UIO_RESET();

#if defined(__cplusplus)
}
#endif

