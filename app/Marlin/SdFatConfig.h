#ifndef _SDFATCONFIG_H_
#define _SDFATCONFIG_H_

#include "MarlinConfig.h"

#define USE_MULTIPLE_CARDS 0

#define ENDL_CALLS_FLUSH 0

#define ALLOW_DEPRECATED_FUNCTIONS 1

#define FAT12_SUPPORT 0

#define SPI_SD_INIT_RATE 3

#define SET_SPI_SS_HIGH 1

#define MEGA_SOFT_SPI 0

#define USE_SOFTWARE_SPI 0

#define SOFT_SPI_CS_PIN   10
#define SOFT_SPI_MOSI_PIN 11
#define SOFT_SPI_MISO_PIN 12
#define SOFT_SPI_SCK_PIN  13

#define USE_CXA_PURE_VIRTUAL 1

#define FILENAME_LENGTH 13

#define LONG_FILENAME_LENGTH (FILENAME_LENGTH * MAX_VFAT_ENTRIES + 1)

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

/**
 * SdFatConfig.h
 * Arduino SdFat Library
 * Copyright (C) 2009 by William Greiman
 *
 * This file is part of the Arduino Sd2Card Library
 */
