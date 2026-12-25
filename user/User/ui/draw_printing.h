#ifndef _DRAW_PRINTING_H_
#define _DRAW_PRINTING_H_
#include "stdint.h"


#if defined(__cplusplus)
extern "C" {
#endif
extern int once_flag;

extern void display_print_times();
extern void display_print_statue();
extern void draw_printing();
extern void Clear_printing();
extern void setProBarValue(int added);
extern void disp_print_time();
extern void disp_printing_speed();
extern void disp_sprayer_tem_printing();
extern void disp_bed_temp_printing();
extern void disp_fan_speed_printing();
extern void disp_printing_speed();
extern void reset_print_time();

extern void draw_status_clear();
extern void pasue_display();

#if tan_mask
extern void setProBarRate(int rate);
#else
extern void setProBarRate();
#endif

extern void disp_fan_move_printing();
extern void start_print_time();
extern void stop_print_time();
extern void print_time_run();
extern void reset_file_info();
extern void diplay_enter_pause();

extern void print_finish_tip();
extern void printing_state_tips_display(uint8_t sel);
extern void display_print_layer();
extern void display_pre_print_process();

#if defined(__cplusplus)
}
#endif

#endif

