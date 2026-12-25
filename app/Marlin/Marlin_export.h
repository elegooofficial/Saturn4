#ifndef MARLIN_EXPORT_H
#define MARLIN_EXPORT_H

#include <inttypes.h>
#include "main.h"
#ifdef __cplusplus
 extern "C" {
#endif 

void setup(void);
void loop(void);
void IsrStepperHandler(void);
void IsrTemperatureHandler(void);
void TimerStService(void);

#ifndef M_PI
#define M_PI 3.141592653589793238462643
#endif

#ifndef PGM_P
#define PGM_P  const char *
#endif

#define pgm_read_byte(addr) (*(const unsigned char *)(addr))
#define pgm_read_word_near(addr) (*(const uint16_t *)(addr))

typedef uint8_t  boolean;
typedef uint8_t  byte;

#define LOW   0
#define HIGH  1
#define _delay_ms(x)     HAL_Delay(x)   
#define delay(x)      	 HAL_Delay(x)   
#define millis()         HAL_GetTick()
#define WRITE(x,y) 		 BspGpioSet(gArrayGpioPort[x],gArrayGpioPin[x],y)
#define READ(x) 		 BspGpioRead(gArrayGpioPort[x],gArrayGpioPin[x])
#define INPUT   (0)
#define OUTPUT  (1)
#define pinMode(x,y)    {}
#define OUT_WRITE(IO, v) { SET_OUTPUT(IO); WRITE(IO, v); }

#define digitalWrite(x,y) ((x) > (-1))?(BspGpioSet(gArrayGpioPort[x],gArrayGpioPin[x],y)):(BspGpioSet(0,0,y))
#define digitalRead(x)   ((x) > (-1))?(BspGpioRead(gArrayGpioPort[x], gArrayGpioPin[x])):0
#define constrain(x, a, b)  ((x) < (a))?(a):(((x) > (b))? (b) : (x))
#define SET_OUTPUT(x)
#define SET_INPUT(x)
#define SET_INPUT_PULLUP(x)
#define PROGMEM
#define MCUSR 0
#define strcpy_P strcpy
#define strstr_P strstr
#define sprintf_P sprintf
#define min(a,b) (((a)<(b))?(a):(b))
#define max(a,b) (((a)>(b))?(a):(b))
#define sq(x)  pow(x,2)
#define _BV(bit) (1<<(bit))

#define square(x) ((x) * (x))
#define cli()
#define sei()
#define OCR1A  GPT1->OCR[0]
#define TCNT1  GPT1->CNT

#if defined(MKS_DLP_BOARD)
 #define F_CPU()   500000000
#endif  

#define map(x,in_min,in_max,out_min,out_max) ((long)(((long)(x) - (long)(in_min)) * ((long)(out_max) - (long)(out_min)) / ((long)(in_max) - (long)(in_min)) + (long)(out_min)))

#define clockCyclesPerMicrosecond() ( F_CPU() / 1000000L )

#ifdef __cplusplus
}
#endif

#endif
