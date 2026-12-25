











#ifndef __bsp_gpio_h
#define __bsp_gpio_h

#include "main.h"

#if defined(__cplusplus)
extern "C" {
#endif






#define GPIO_OUT_CONFIG(X)          {                                                   \
                                        .direction = kGPIO_DigitalOutput,               \
                                        .outputLogic = 0,     \
                                        .interruptMode = (gpio_interrupt_mode_t)X,                               \
                                    }                                                   \

#define GPIO_IN_CONFIG(X)           {                                                   \
                                        .direction = kGPIO_DigitalInput,                \
                                        .outputLogic = 0,      \
                                        .interruptMode = (gpio_interrupt_mode_t)X,                              \
                                    }                                                   \
                                    








void        BspGpioInit(
                        GPIO_Type *base, 
                        uint32_t pin,
                        gpio_pin_config_t *Config,
                        uint32_t muxRegister,
                        uint32_t muxMode,
                        uint32_t inputRegister,
                        uint32_t inputDaisy,
                        uint32_t configRegister,
                        uint32_t inputOnfield, 
                        uint32_t configValue);

void        BspGpioSet(GPIO_Type *base, uint32_t pin, uint8_t output);
uint32_t    BspGpioRead(GPIO_Type *base, uint32_t pin);

void BspStepGpioInit(void);
void BspSetGpioDirState(uint8_t axis);
void BspSetGpioStepEnable(uint8_t axis);
void BspSetGpioStepState(uint8_t axis);
uint8_t BspGetStepDirMask(uint8_t axis);
uint8_t BspGetStepGpioMask(uint8_t axis);


void BspLimitGpioInit(void);
void BspLimitGpioIrqEnable(void);
void BspLimitGpioIrqDisable(void);
uint8_t BspLimitGetAllState(uint8_t axis);
uint8_t BspLimitGetState(uint8_t axis);

#if defined(__cplusplus)
}
#endif

#endif
