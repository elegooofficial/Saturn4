#ifndef __NOZZLE_H__
#define __NOZZLE_H__

#include "Marlin.h"
#include "point_t.h"

class Nozzle {
  private:

  #if ENABLED(NOZZLE_CLEAN_FEATURE)

#pragma pack(1)
			static void stroke(
		 point_t const &start,
		 point_t const &end,
		 uint8_t const &strokes
			); 
#pragma pack()

#pragma pack(1) 	
			static void zigzag(
			point_t const &start,
			point_t const &end,
			uint8_t const &strokes,
			uint8_t const &objects
			);	
#pragma pack()

#pragma pack(1)
		static void circle(
		point_t const &start,
		point_t const &middle,
		uint8_t const &strokes,
		float const &radius
		);	
#pragma pack()

  #endif

  public:

  #if ENABLED(NOZZLE_CLEAN_FEATURE)

#pragma pack(1)
			static void clean(
		uint8_t const &pattern,
		uint8_t const &strokes,
		float const &radius,
		uint8_t const &objects = 0
		);	
#pragma pack()

  #endif

  #if ENABLED(NOZZLE_PARK_FEATURE)

#pragma pack(1)
		static void park(
		uint8_t const &z_action
		);	
#pragma pack()

  #endif
};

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
