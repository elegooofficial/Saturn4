#ifndef __bsp_IO_8080_h
#define __bsp_IO_8080_h

#include "main.h"


#if defined(__cplusplus)
extern "C" {
#endif



void lcd_io_init(void);
void lcd_io_write(uint16_t data);

#if defined(__cplusplus)
}
#endif


#endif