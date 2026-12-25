




































  

#ifndef __RT1021_3DPRINTER_MISC_H
#define __RT1021_3DPRINTER_MISC_H

#ifdef __cplusplus
 extern "C" {
#endif


#include "MIMXRT1021.h" 

#if defined(MKS_DLP_BOARD)
#define TICK_TIMER_PRESCALER  (42)
#endif  

   

extern GPIO_Type* gArrayGpioPort[];
extern uint16_t gArrayGpioPin[];


void BSP_MiscErrorHandler(uint16_t error);   

#ifdef __cplusplus
}
#endif

#endif



