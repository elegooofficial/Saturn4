#ifndef _MKS_FASTIO_H_
#define _MKS_FASTIO_H_

#include "main.h"

#define SWD_Debug_enable	1

#define NULL_PIN_OUT	
#define NULL_PIN_IN		

#define	VUSB_ENA_OP(x)	BspGpioSet(USB_SW_GPIO_Port, USB_SW_Pin, x)


#define	ZSTEP_OP(x)  BspGpioSet(Z_STEP_GPIO_Port, Z_STEP_Pin, x)
#define	ZDIR_OP(x)  BspGpioSet(Z_DIR_GPIO_Port, Z_DIR_Pin, x)
#define	ZENA_OP(x)  BspGpioSet(Z_ENA_GPIO_Port, Z_ENA_Pin, x)


#define ZMIN_OP   BspGpioRead(ZMIN_GPIO_Port,ZMIN_Pin)
#define ZMAX_OP   



#define BEEPER_OP(x)			BspGpioSet(BEEPER_TFT_GPIO_Port, BEEPER_TFT_Pin, x)
#define LED_BACK_LIGHT_OP(x)	BspGpioSet(FSMC_LIGHT_GPIO_Port, FSMC_LIGHT_Pin, x)

#define LED_F_OP
#define MB_F_OP



#define CPLD_RST_OP(x) 		BspGpioSet(CPLD_CLR_GPIO_Port, CPLD_CLR_Pin, x)

#define CPLD_CRC_IP(x)	 		BspGpioSet(SPI1_CRC_GPIO_Port,SPI1_CRC_Pin,x)

#if defined(SOFT_SPI_CS)
#define CPLD_SPI_CS_OP(x) 		BspGpioSet(SPI1_CS_CPLD_GPIO_Port,SPI1_CS_CPLD_Pin,x)
#else
#define CPLD_SPI_CS_OP(x)
#endif

#define TOUCH_CS(x)		BspGpioSet(TOUCH_CS_GPIO, TOUCH_CS_PIN, x)











#define	XSTEP_OP  NULL_PIN_OUT
#define	YSTEP_OP  NULL_PIN_OUT
#define	E0STEP_OP NULL_PIN_OUT
#define	E1STEP_OP NULL_PIN_OUT


#define	XDIR_OP  NULL_PIN_OUT
#define	YDIR_OP  NULL_PIN_OUT
#define	E0DIR_OP NULL_PIN_OUT
#define	E1DIR_OP NULL_PIN_OUT


#define	XENA_OP  NULL_PIN_OUT
#define	YENA_OP  NULL_PIN_OUT
#define	E0ENA_OP NULL_PIN_OUT
#define	E1ENA_OP NULL_PIN_OUT


#define XMIN_OP   NULL_PIN_IN              
#define XMAX_OP   NULL_PIN_IN     
#define YMIN_OP   NULL_PIN_IN     
#define YMAX_OP   NULL_PIN_IN      
#define Z_PROBE_OP	NULL_PIN_IN


#define FALA_ON         1
#define FALA_OFF        0
#define EXT3V3_ON       0
#define EXT3V3_OFF      1

#define FALA_5V_CTRL NULL_PIN_OUT
#define EXT_3V3_CTRL NULL_PIN_OUT


#define SD_DET_IP   	true	

#define HEATER1_OP   NULL_PIN_OUT
#define HEATER2_OP   NULL_PIN_OUT
#define BED_OP   	 NULL_PIN_OUT	
#define FAN_OP   	 NULL_PIN_OUT	


#define	MKS_PW_DET_OP       NULL_PIN_OUT
#define	MKS_PW_OFF_OP       NULL_PIN_OUT
#define	MKS_MT_DET1_OP      NULL_PIN_OUT
#define	MKS_MT_DET2_OP      NULL_PIN_OUT







#define	TC1_CS_OP 	NULL_PIN_OUT
#define	TC2_CS_OP	NULL_PIN_OUT

#define MAX31855_T1_CS 	NULL_PIN_OUT
#define MAX31855_T2_CS 	NULL_PIN_OUT


#define MKS_REV_PWM  NULL_PIN_OUT
#define MKS_REV_ADC  NULL_PIN_OUT



#define PROGRAMN_OP(x)	 BspGpioSet(GPIO3, 1, x) 
#define JTAG_TMS_OP(x)	 BspGpioSet(GPIO2, 11, x) 

#endif

