#ifndef __UTILITY_H__
#define __UTILITY_H__

void safe_delay(millis_t ms);

#if ENABLED(EEPROM_SETTINGS)
  void crc16(uint16_t *crc, const void * const data, uint16_t cnt);
#endif

#if ENABLED(ULTRA_LCD)

  char* i8tostr3(const uint8_t x);

  char* itostr3(const int x);

  char* itostr3left(const int xx);

  char *itostr4sign(const int x);

  char* ftostr12ns(const float &x);

  char* ftostr32(const float &x);

  char* ftostr41sign(const float &x);

  char* ftostr43sign(const float &x, char plus=' ');

  char* ftostr5rj(const float &x);

  char* ftostr51sign(const float &x);

  char* ftostr52sp(const float &x);

  char* ftostr52sign(const float &x);

  char* ftostr62rj(const float &x);

  FORCE_INLINE char *ftostr3(const float &x) { return itostr3((int)x); }

  #if ENABLED(LCD_DECIMAL_SMALL_XY)
    char *ftostr4sign(const float &fx);
  #else
    FORCE_INLINE char *ftostr4sign(const float &x) { return itostr4sign((int)x); }
  #endif

#endif

#endif

/**
 * Marlin 3D Printer Firmware
 * Copyright (C) 2016 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (C) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */
