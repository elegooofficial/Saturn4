#include "MarlinConfig.h"

#if ENABLED(BLINKM)

#include "blinkm.h"
#include "leds.h"
#include <Wire.h>

void blinkm_set_led_color(const LEDColor &color) {
  Wire.begin();
  Wire.beginTransmission(0x09);
  Wire.write('o');
  Wire.write('n');
  Wire.write(color.r);
  Wire.write(color.g);
  Wire.write(color.b);
  Wire.endTransmission();
}

#endif
