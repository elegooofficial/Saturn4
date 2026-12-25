#include "serial.h"

const char errormagic[] PROGMEM = "Error:";
const char echomagic[] PROGMEM = "echo:";

void serial_echopair_P(const char* s_P, const char *v)   { serialprintPGM(s_P); SERIAL_ECHO(v); }
void serial_echopair_P(const char* s_P, char v)          { serialprintPGM(s_P); SERIAL_CHAR(v); }
void serial_echopair_P(const char* s_P, int v)           { serialprintPGM(s_P); SERIAL_ECHO(v); }
void serial_echopair_P(const char* s_P, unsigned int v)  { serialprintPGM(s_P); SERIAL_ECHO(v); }

void serial_echopair_P(const char* s_P, long v)          { serialprintPGM(s_P); SERIAL_ECHO(v); }
void serial_echopair_P(const char* s_P, float v)         { serialprintPGM(s_P); SERIAL_ECHO(v); }
void serial_echopair_P(const char* s_P, double v)        { serialprintPGM(s_P); SERIAL_ECHO(v); }
void serial_echopair_P(const char* s_P, unsigned long v) { serialprintPGM(s_P); SERIAL_ECHO(v); }

void serial_spaces(uint8_t count) { count *= (PROPORTIONAL_FONT_RATIO); while (count--) MYSERIAL.write(' '); }

#include "USARTClass.h"
#include <math.h>

RingBuffer rx_buffer6;
RingBuffer rx_buffer1;
uint32_t s1=0,s6=1;
USARTClass Serial6(&s6, LPUART6_IRQn, id_serial6, &rx_buffer6);		 
USARTClass Serial1(&s1, LPUART1_IRQn, id_serial1, &rx_buffer1);
