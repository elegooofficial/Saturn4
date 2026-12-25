#ifndef __PCA9632_H__
#define __PCA9632_H__

struct LEDColor;
typedef LEDColor LEDColor;

void pca9632_set_led_color(const LEDColor &color);

#endif
