#ifndef _MKS_TOUCH_SCREEN_H_
#define _MKS_TOUCH_SCREEN_H_

#include "main.h"

#ifdef __cplusplus
extern "C"{
#endif

#define  PEN_NONE  	0
#define  PEN_DOWN  	1
#define  PEN_UP   	2
#define  PEN_KEEP  	3

typedef struct
{
	uint16_t  x;
	uint16_t  y;
	int8_t  state;
	int32_t time;
} TOUCH_EVENT;


typedef struct {

	bool hw_or_soft;

	void (*spi_driver_init)(void);

	uint8_t (*spi_driver_read_write_byte)(uint8_t);

	void (*spi_driver_write_byte)(uint8_t);
	uint16_t (*spi_driver_read2byte)(uint8_t);

}xpt2046_t;
extern xpt2046_t dev_touch;

void XPT2046_Init(xpt2046_t *dev, bool hw_or_soft);
void getTouchEvent(TOUCH_EVENT *pTE);

#ifdef __cplusplus
}
#endif


#endif

