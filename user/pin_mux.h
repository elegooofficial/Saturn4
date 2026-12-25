











#ifndef _PIN_MUX_H_
#define _PIN_MUX_H_






typedef enum _pin_mux_direction
{
  kPIN_MUX_DirectionInput = 0U,
  kPIN_MUX_DirectionOutput = 1U,
  kPIN_MUX_DirectionInputOrOutput = 2U
} pin_mux_direction_t;










#if defined(__cplusplus)
extern "C" {
#endif





void BOARD_InitBootPins(void);



#define BOARD_UART1_RXD_PERIPHERAL                                       LPUART1
#define BOARD_UART1_RXD_SIGNAL                                                RX



#define BOARD_UART1_TXD_PERIPHERAL                                       LPUART1
#define BOARD_UART1_TXD_SIGNAL                                                TX



#define BOARD_ENET_CRS_DV_PERIPHERAL                                         ARM
#define BOARD_ENET_CRS_DV_SIGNAL                                   arm_trace_swo






void BOARD_InitPins(void);

#if defined(__cplusplus)
}
#endif




#endif




