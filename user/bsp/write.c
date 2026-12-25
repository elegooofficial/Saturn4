





















#include <LowLevelIOInterface.h>
#include "bsp_uart.h"

#pragma module_name = "?__write"

int MyLowLevelPutchar(int x);


int MyLowLevelPutchar(int x) {



  uint8_t temp = x; 
  while (0U == (DEBUG_UART->STAT & LPUART_STAT_TDRE_MASK))
  LPUART_WriteByte(DEBUG_UART, temp);

  return x;
}







size_t __write(int handle, const unsigned char * buffer, size_t size)
{

#if 1

  size_t nChars = 0;

  if (buffer == 0)
  {





    return 0;
  }



  if (handle != _LLIO_STDOUT && handle != _LLIO_STDERR)
  {
    return _LLIO_ERROR;
  }

  for ( ; size != 0; --size)
  {
    if (MyLowLevelPutchar(*buffer++) < 0)
    {
      return _LLIO_ERROR;
    }

    ++nChars;
  }

  return nChars;

#else


  return _LLIO_ERROR;

#endif

}
