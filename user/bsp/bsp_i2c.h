











#ifndef __bsp_i2c_h
#define __bsp_i2c_h

#include "main.h"
#if defined(__cplusplus)
extern "C" {
#endif


#define TOUCH_USE_CAP	0


#define DEFAULT_I2C_SETTINGS(X)          {                                          \
                                            .baudRate_Hz = X,                       \
                                            .busIdleTimeout_ns = 0,                 \
                                            .debugEnable = false,                   \
                                            .enableDoze = true,                     \
                                            .enableMaster = true,                   \
                                            .hostRequest.enable = false,            \
                                            .hostRequest.polarity = kLPI2C_HostRequestPinActiveHigh,    \
                                            .hostRequest.source = kLPI2C_HostRequestExternalPin,        \
                                            .ignoreAck = false,                     \
                                            .pinConfig = kLPI2C_2PinOpenDrain,      \
                                            .pinLowTimeout_ns = 0U,                 \
                                            .sclGlitchFilterWidth_ns = 0U,          \
                                            .sdaGlitchFilterWidth_ns = 0U,          \
                                        }  


#define EEPROM_I2C_SPEED                100000

#define LPI2C_CLOCK_SOURCE_SELECT       (0U)
#define LPI2C_CLOCK_SOURCE_DIVIDER      (5U)
#define LPI2C_CLOCK_FREQUENCY           ((CLOCK_GetFreq(kCLOCK_Usb1PllClk) / 8) / (LPI2C_CLOCK_SOURCE_DIVIDER + 1U))
#define LPI2C_MASTER_CLOCK_FREQUENCY    LPI2C_CLOCK_FREQUENCY


#define LPI2C3_CLOCK_SOURCE_SELECT       (0U)
#define LPI2C3_CLOCK_SOURCE_DIVIDER      (5U)
#define LPI2C3_CLOCK_FREQUENCY           ((CLOCK_GetFreq(kCLOCK_Usb1PllClk) / 8) / (LPI2C_CLOCK_SOURCE_DIVIDER + 1U))
#define LPI2C3_MASTER_CLOCK_FREQUENCY    LPI2C3_CLOCK_FREQUENCY









typedef struct {
    
    uint8_t x_h;
    uint8_t x_l;
    uint8_t y_h;
    uint8_t y_l;
    
    bool is_press;
    uint16_t x_pos;
    uint16_t y_pos;

}AXS_TOUCH_t;

extern AXS_TOUCH_t axs_touch;

void BspI2cInit(LPI2C_Type *base, lpi2c_master_config_t *masterConfig);
uint8_t BspI2cTransBuff(LPI2C_Type *base, uint32_t slaveAddr, uint8_t slaveAddrSize, uint32_t writeAddr, uint8_t *buff, uint32_t numByteToWrite);
uint8_t BspI2cReadBuff(LPI2C_Type *base, uint32_t slaveAddr, uint8_t slaveAddrSize, uint32_t readAddr, uint8_t *buff, uint32_t numByteToRead);


void axst_touch_init(void);
void axst_touch_read(void);
void axst_touch_decode(AXS_TOUCH_t *axs, uint8_t *read_buff);
bool axs_get_pos(uint16_t *xpos, uint16_t *ypos);

#if defined(__cplusplus)
}
#endif

#endif
