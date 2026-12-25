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
