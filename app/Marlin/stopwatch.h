#ifndef STOPWATCH_H
#define STOPWATCH_H

#include "macros.h"

class Stopwatch {
  private:
    enum State {
      STOPPED,
      RUNNING,
      PAUSED
    };

    Stopwatch::State state;
    millis_t accumulator;
    millis_t startTimestamp;
    millis_t stopTimestamp;

  public:
    Stopwatch();

    bool stop();

    bool pause();

    bool start();

    void reset();

    bool isRunning();

    bool isPaused();

    millis_t duration();
		void getTime(millis_t *accu,millis_t *startTime,millis_t *stopTime);

		void setTime(millis_t accu,millis_t startTime,millis_t stopTime);

    #if ENABLED(DEBUG_STOPWATCH)

      static void debug(const char func[]);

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
