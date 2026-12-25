#ifndef __AT24CXX_H_
#define __AT24CXX_H_
#ifdef __cplusplus
 extern "C" {
#endif
#include "main.h"

#define AT24C01		127
#define AT24C02		255
#define AT24C04		511
#define AT24C08		1023
#define AT24C16		2047
#define AT24C32		4095
#define AT24C64	    8191
#define AT24C128	16383
#define AT24C256	32767  

#define AT24CXX_TYPE		AT24C16
#define AT24CXX_ADDRESS		0XA0
#define AT24CXX_PAGE_SIZE	16


#if 1


void AT24CXX_Init(void);
uint8_t AT24CXX_PageWrite(uint16_t MemAddress, uint8_t* pBuffer, uint32_t BufferSize);
uint8_t AT24CXX_Write(uint16_t MemAddress, uint8_t* pBuffer, uint32_t BufferSize);
uint8_t AT24CXX_Read(uint16_t MemAddress, uint8_t* pBuffer, uint32_t BufferSize);

#endif

#ifdef __cplusplus
}
#endif

#endif












