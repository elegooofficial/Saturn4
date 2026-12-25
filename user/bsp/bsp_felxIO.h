











#ifndef __bsp_flexIO_h
#define __bsp_flexIO_h

#if defined(__cplusplus)
extern "C" {
#endif

#include "main.h"
#include "fsl_flexio_mculcd.h"


#define FLEXIO_CLOCK_SELECT (3U)

#define FLEXIO_CLOCK_PRE_DIVIDER (1U)

#define FLEXIO_CLOCK_DIVIDER (1U)
#define FLEXIO_CLOCK_FREQUENCY \
    (CLOCK_GetFreq(kCLOCK_Usb1PllClk) / (FLEXIO_CLOCK_PRE_DIVIDER + 1U) / (FLEXIO_CLOCK_DIVIDER + 1U))

#define BEAT_RATE       10000000
#define RS_GPIO         GPIO2
#define RS_PIN          7U
#define CS_GPIO         GPIO2
#define CS_PIN          8U
#define RST_GPIO        GPIO3
#define RST_PIN         7U
#define RD_GPIO         GPIO2
#define RD_PIN          4U
#define WR_GPIO         GPIO2
#define WR_PIN          5U

void FLEXIO_InitPins(void);
void BspLcd_8080_Init(void);
void BspLcdWriteData(uint16_t data);
void BspLcdWriteCmd(uint16_t cmd);
void BspLcdWriteDataBuff(uint16_t *buffer, uint32_t size);
uint16_t BspLcdReadData(void);

void BOARD_SetCSPin(bool set);
void BOARD_SetRSPin(bool set);
void BOARD_SetRSTPin(bool set);
void BOARD_SetRDPin(bool set);
void BOARD_SetWRPin(bool set);

#if defined(__cplusplus)
}
#endif


#endif

