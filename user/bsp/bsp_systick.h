










#ifndef _SYSTICK_H_
#define _SYSTICK_H_
#include "main.h"

#if defined(__cplusplus)
extern "C" {
#endif

void SysTick_Handler(void);

void BspSystickInit(void);
void HAL_Delay(volatile uint32_t ms);

void testTickStar(void);
uint32_t testTickGet(void);
extern unsigned long HAL_GetTick();
extern unsigned int   getTick();
extern unsigned int  getTickDiff(unsigned int curTick, unsigned int  lastTick);

#if defined(__cplusplus)
}
#endif

#endif
