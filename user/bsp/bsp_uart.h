#ifndef __bsp_uart_h
#define __bsp_uart_h

#include "main.h"

#if defined(__cplusplus)
extern "C" {
#endif


#define DEBUG_UART                      LPUART6
#define DEBUG_UART_CLK_FREQ             BOARD_DebugConsoleSrcFreq()

#define DEBUG_UART_TX_IOMUX             IOMUXC_GPIO_SD_B1_00_LPUART6_TX
#define DEBUG_UART_RX_IOMUX             IOMUXC_GPIO_SD_B1_01_LPUART6_RX
#define DEBUG_UART_TX_IOCONFIG          0x10B0U
#define DEBUG_UART_RX_IOCONFIG          0x10B0U

typedef struct {

    LPUART_Type UART_PORT;
    uint32_t baud;
    uint8_t tx_bit:1;
    uint8_t rx_bit:1;

}dev_uart_t;



void BspUartInit(void);
void uart_test(void);


#define DEBUG_PRINTF  DbgConsole_Printf
#define DEBUG_SCANF   DbgConsole_Scanf
#define DEBUG_PUTCHAR DbgConsole_Putchar
#define DEBUG_GETCHAR DbgConsole_Getchar


#if defined(__cplusplus)
  }
#endif

#endif