#ifndef PRINTCOUNTER_H
#define PRINTCOUNTER_H

#include "macros.h"
#include "language.h"
#include "stopwatch.h"

struct printStatistics {
  uint16_t totalPrints;
  uint16_t finishedPrints;
  uint32_t printTime;
  uint32_t longestPrint;
  double   filamentUsed;
};

class PrintCounter: public Stopwatch {
  private:
    typedef Stopwatch super;

    printStatistics data;

    const uint16_t address = 0x32;

    const uint16_t updateInterval = 10;

    const uint16_t saveInterval = 3600;

    millis_t lastDuration;

		bool loaded;

  protected:
    millis_t deltaDuration();

  public:
    PrintCounter();

    bool isLoaded();

    void incFilamentUsed(double const &amount);

    void initStats();

    void loadStats();

    void saveStats();

    void showStats();

    printStatistics getStats() { return this->data; }

    void tick();

    bool start();
    bool stop();
    void reset();

    #if ENABLED(DEBUG_PRINTCOUNTER)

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
