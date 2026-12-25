











#ifndef __main_h
#define __main_h

#define Dummy_Byte                      0xFF

#define SPI_RETRY_TIMES                 0xFFFFFFFF

#include "stdio.h"
#include "stdlib.h"
#include "stdbool.h"

#include "MIMXRT1021.h"
#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "board.h"

#include "fsl_common.h"
#include "fsl_iomuxc.h"
#include "fsl_usdhc.h"
#include "fsl_sd_disk.h"
#include "fsl_gpt.h"
#include "fsl_lpi2c.h"
#include "fsl_lpspi.h"
#include "fsl_lpspi_edma.h"
#include "fsl_dmamux.h"
#include "fsl_adc.h"
#include "fsl_lpuart.h"

#include "sdmmc_config.h"
#include "bsp_gpio.h"
#include "bsp_systick.h"
#include "bsp_sdcard.h"
#include "bsp_gpt.h"
#include "bsp_i2c.h"
#include "bsp_usb_app.h"
#include "bsp_spi.h"



#include "host_msd_fatfs.h"
#include "pad_config.h"
#include "bsp_IO_8080.h"
#include "bsp_felxIO.h"
#include "bsp_dwt.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "bsp_uart.h"



#include "ff.h"
#include "diskio.h"

#include "main_dlp_board.h"
#include "gpio_dlp_board.h"
#include "at24cxx.h"
#include "ili9320.h"
#include "spi_flash.h"
#include "CS1237_SO.h"


typedef enum {
	SLICE_ID_OVER = 0,
	SLICE_ID_READ_SUCCEED,
	SLICE_ID_HAD_WRITE,
	SLICE_ID_FAIL,
	SLICE_ID_FILE_OPEN_FAIL,
	SLICE_ID_OFFSET_ERROR,
}id_state;

#endif
