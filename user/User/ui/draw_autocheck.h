#ifndef _AUTOCHECK_H_
#define _AUTOCHECK_H_

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct
{
	uint8_t Is_Lcd_Connect;
	uint8_t Is_Motor_Connect;
	uint8_t Is_uv_Led_Connect;
	uint8_t Is_Temperature_Connect;
	uint8_t Is_Fan_Connect;
	uint8_t Is_Force_detection_Connect;

} Connect_state;


extern uint8_t  temperature_too_high_had_tip;
extern uint8_t  error_confirm_had_hit;

extern uint8_t check_cnt;

extern uint8_t check_device_flg;
extern uint32_t check_device_time_cnt;
extern uint8_t check_device_time_up_flg;
extern uint8_t motor_check_flg;

extern void draw_AutoCheck();
extern void Clear_AutoCheck();
extern void autocheck_display();
extern void temperature_monitor();
extern void autocheck_before_print();

#if defined(__cplusplus)
}
#endif

#endif
