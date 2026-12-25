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
