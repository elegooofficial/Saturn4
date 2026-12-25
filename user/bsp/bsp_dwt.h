











#include "main.h"


#if defined(__cplusplus)
extern "C" {
#endif

#ifndef F_CPU
    #define F_CPU   500000000
#endif


uint8_t BspDwtInit(void);
void dwt_delay_us(volatile uint32_t us);
void dwt_delay_ms(volatile uint32_t ms);

#if defined(__cplusplus)
}
#endif
