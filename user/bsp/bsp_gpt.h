











#include "main.h"

#define UVLED_TIM	GPT2->OCR[0]

#if defined(__cplusplus)
extern "C" {
#endif

void BspGptInit(GPT_Type *base, uint32_t div, gpt_output_compare_channel_t channel, uint32_t value);
void BspGptEnableIRQ(IRQn_Type interrupt);
void GPT1_IRQHandler(void);
void GPT2_IRQHandler(void);


__WEAK void GPT1_IRQHandlerCallback(void);
__WEAK void GPT2_IRQHandlerCallback(void);

#if defined(__cplusplus)
}
#endif

