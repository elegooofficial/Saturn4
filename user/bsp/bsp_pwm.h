










#ifndef bsp_pwm_h
#define bsp_pwm_h

#include "main.h"
#include "fsl_pwm.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {

    PWM_Type*       _pwm_port;
    pwm_submodule_t _pwm_submoudle;
    pwm_channels_t  _pwm_channal;
    pwm_module_control_t _pwm_ch_ctrl;

    pwm_clock_prescale_t _pwm_prescale;
    pwm_level_select_t  _pwm_level;
    uint8_t             _duty_cycle;
    uint32_t            _pwm_freq;
}rt_pwm_t;


void BpsPwmSetPrescale(rt_pwm_t *pwm, pwm_clock_prescale_t pre);
void BspPwmSetLevel(rt_pwm_t *pwm, pwm_level_select_t level);
void BspPwmSetDuty(rt_pwm_t *pwm, uint16_t duty);
void BspPwmSetFreq(rt_pwm_t *pwm, uint32_t freq);
void BspPwmInit(rt_pwm_t *pwm, PWM_Type *base, pwm_submodule_t submoudle, pwm_channels_t pwmChannel);

void BspLedInit(void);
void BspLedSetDuty(uint16_t duty);
void pwm_test(void);

#if defined(__cplusplus)
}
#endif


#endif