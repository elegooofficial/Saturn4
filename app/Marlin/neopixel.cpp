#include "MarlinConfig.h"

#if ENABLED(NEOPIXEL_LED)

#include "neopixel.h"

Adafruit_NeoPixel pixels(NEOPIXEL_PIXELS, NEOPIXEL_PIN, NEOPIXEL_TYPE + NEO_KHZ800);

void set_neopixel_color(const uint32_t color) {
  for (uint16_t i = 0; i < pixels.numPixels(); ++i)
    pixels.setPixelColor(i, color);
  pixels.show();
}

void setup_neopixel() {
  SET_OUTPUT(NEOPIXEL_PIN);
  pixels.setBrightness(NEOPIXEL_BRIGHTNESS);
  pixels.begin();
  pixels.show();

  #if ENABLED(NEOPIXEL_STARTUP_TEST)
    safe_delay(1000);
    set_neopixel_color(pixels.Color(255, 0, 0, 0));
    safe_delay(1000);
    set_neopixel_color(pixels.Color(0, 255, 0, 0));
    safe_delay(1000);
    set_neopixel_color(pixels.Color(0, 0, 255, 0));
    safe_delay(1000);
  #endif
  set_neopixel_color(pixels.Color(NEO_WHITE));
}

#endif
