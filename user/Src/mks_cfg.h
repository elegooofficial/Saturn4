#ifndef __MKS_CFG_H_
#define __MKS_CFG_H_
#if 0
#endif

#ifdef __cplusplus
 extern "C" {
#endif









   
#include "stdint.h"
#include "macros.h"
#include "ff.h"

#define FALA_CTRL	PFout(10)
#define EXT_CTRL	PAout(0)

#define MIN_EXT_SPEED_PERCENT		10
#define MAX_EXT_SPEED_PERCENT		999

#define CMD_CODE_LEN	200
#define CFG_BUF_LEN		1024
#define DST_BUF_LEN 	50

#define BAK_INF_VALID_FLAG			0x76343032



















#define MKS_REPRINT_EEPROM_OFFSET	1000
#define EPR_SAV_FLAG			MKS_REPRINT_EEPROM_OFFSET


#define EPR_SAV_LEDONTIME		EPR_SAV_FLAG + 1
#define EPR_SAV_LEDOFFTIME		EPR_SAV_LEDONTIME + 4
#define EPR_SAV_B_LEDONTIME		EPR_SAV_LEDOFFTIME + 4
#define EPR_SAV_B_LAYER			EPR_SAV_B_LEDONTIME + 4

#define EPR_SAV_CUR_Z			EPR_SAV_B_LAYER + 2
#define EPR_SAV_HOUR			EPR_SAV_CUR_Z+4
#define EPR_SAV_MINUTE			EPR_SAV_HOUR+2
#define EPR_SAV_SECOND			EPR_SAV_MINUTE+1

#define EPR_SAV_SDPOS			EPR_SAV_SECOND + 1
#define EPR_SAV_C_LAYER			EPR_SAV_SDPOS + 4

#define EPR_SAV_ISMOVING		EPR_SAV_C_LAYER + 2

#define POWEROFF_RESUME_ADDR	EPR_SAV_ISMOVING + 8

#define EPR_BUF_SDPOS_1			POWEROFF_RESUME_ADDR
#define EPR_BUF_LAYER_1			EPR_BUF_SDPOS_1 + 4			
#define EPR_BUF_ENA_1			EPR_BUF_LAYER_1 + 2			

#define EPR_BUF_SDPOS_2			EPR_BUF_ENA_1 + 1
#define EPR_BUF_LAYER_2			EPR_BUF_SDPOS_2 + 4			
#define EPR_BUF_ENA_2			EPR_BUF_LAYER_2 + 2			

#define EPR_BUF_SDPOS_3			EPR_BUF_ENA_2 + 1
#define EPR_BUF_LAYER_3			EPR_BUF_SDPOS_3 + 4			
#define EPR_BUF_ENA_3			EPR_BUF_LAYER_3 + 2			

#define MKS_REPRINT_EEPROM_TMP 		EPR_BUF_ENA_3 + 220

#define EPR_SAV_LIFT_HIGHT			MKS_REPRINT_EEPROM_TMP + 4
#define EPR_SAV_BOTTOM_LIFT_SPEED	EPR_SAV_LIFT_HIGHT + 4
#define EPR_SAV_NORMAL_LIFT_SPEED	EPR_SAV_BOTTOM_LIFT_SPEED + 4
#define EPR_SAV_RECTRACT_SPEED		EPR_SAV_NORMAL_LIFT_SPEED + 4
#define EPR_SAV_SECOND_LIFT_HIGHT   EPR_SAV_RECTRACT_SPEED + 4

#define EPR_SAV_FILENAME		EPR_SAV_SECOND_LIFT_HIGHT + 4

#define MKS_REPRINT_EEPROM_END		EPR_SAV_FILENAME + 96
#if MKS_REPRINT_EEPROM_END > 1450
  #error "MKS_REPRINT_EEPROM_END IS OVERFLOW!"
#endif
 

#define EPR_INF_VALID_FLAG				1450
#define MKS_EEPROM_OFFSET				EPR_INF_VALID_FLAG+4
#define EPR_INVERT_Z_DIR				MKS_EEPROM_OFFSET + 1
#define EPR_Z_HOME_DIR					EPR_INVERT_Z_DIR + 1
#define EPR_Z_MIN_POS					EPR_Z_HOME_DIR + 1
#define EPR_Z_MAX_POS					EPR_Z_MIN_POS + 4
#define EPR_MIN_SOFTWARE_ENDSTOPS		EPR_Z_MAX_POS + 4
#define EPR_MAX_SOFTWARE_ENDSTOPS		EPR_MIN_SOFTWARE_ENDSTOPS + 1
#define EPR_HOMING_FEEDRATE_Z	        EPR_MAX_SOFTWARE_ENDSTOPS + 1
#define EPR_Z_MIN_ENDSTOP_INVERTING     EPR_HOMING_FEEDRATE_Z + 4 
#define EPR_Z_MAX_ENDSTOP_INVERTING     EPR_Z_MIN_ENDSTOP_INVERTING + 1


#define  EPR_SCREEN_BKCOLOR					EPR_Z_MAX_ENDSTOP_INVERTING+4
#define  EPR_TITIL_COLOR					EPR_SCREEN_BKCOLOR + 4
#define  EPR_STATE_BKCOLOR					EPR_TITIL_COLOR + 4
#define  EPR_STATE_TEXTCOLOR				EPR_STATE_BKCOLOR + 4
#define  EPR_FILENAME_BKCOLOR				EPR_STATE_TEXTCOLOR + 4
#define  EPR_FILENAME_TEXTCOLOR				EPR_FILENAME_BKCOLOR + 4
#define  EPR_BTN_BKCOLOR					EPR_FILENAME_TEXTCOLOR + 4	
#define  EPR_BTN_TEXTCOLOR					EPR_BTN_BKCOLOR + 4
#define  EPR_STATE_BTN_BKCOLOR				EPR_BTN_TEXTCOLOR + 4
#define  EPR_STATE_BTN_TEXTCOLOR			EPR_STATE_BTN_BKCOLOR + 4
#define  EPR_BACK_BTN_BKCOLOR				EPR_STATE_BTN_TEXTCOLOR + 4
#define  EPR_BACK_BTN_TEXTCOLOR				EPR_BACK_BTN_BKCOLOR + 4
#define  EPR_SEL_BTN_BKCOLOR				EPR_BACK_BTN_TEXTCOLOR + 4
#define  EPR_SEL_BTN_TEXTCOLOR				EPR_SEL_BTN_BKCOLOR + 4
#define  EPR_DIALOG_BTN_BKCOLOR				EPR_SEL_BTN_TEXTCOLOR + 4
#define  EPR_DIALOG_BTN_TEXTCOLOR			EPR_DIALOG_BTN_BKCOLOR + 4

#define  EPR_MUTIL_LANGUAGE_FLG				EPR_DIALOG_BTN_TEXTCOLOR + 4
#define  EPR_LANGUAGE						EPR_MUTIL_LANGUAGE_FLG + 1

#define EPR_PREVIEW_FROM_FLASH 				EPR_LANGUAGE+4

#define EPR_ENABLE_CLOUD					EPR_PREVIEW_FROM_FLASH+1
#define EPR_BUZZER_ENABLE					EPR_ENABLE_CLOUD + 4

#define EPR_BTN_TEXT_BKCOLOR				EPR_BUZZER_ENABLE+1
#define EPR_MSG_AREA_BKCOLOR				EPR_BTN_TEXT_BKCOLOR+4
#define EPR_STATE_MSG_BKCOLOR				EPR_MSG_AREA_BKCOLOR+4
#define EPR_STATE_MSG_TEXTCOLOR				EPR_STATE_MSG_BKCOLOR+4
#define EPR_SEL_BTN_TEXT_BKCOLOR			EPR_STATE_MSG_TEXTCOLOR+4
#define EPR_DIALOG_BKCOLOR					EPR_SEL_BTN_TEXT_BKCOLOR+4
#define EPR_DIALOG_MSG_TEXT_COLOR			EPR_DIALOG_BKCOLOR+4
#define EPR_LAYER_AREA_BKCOLOR				EPR_DIALOG_MSG_TEXT_COLOR+4
#define EPR_PRINTING_STATE_BKCOLOR			EPR_LAYER_AREA_BKCOLOR+4
#define EPR_PRINTING_STATE_TEXTCOLOR		EPR_PRINTING_STATE_BKCOLOR+4

#define EPR_Z_PAUSE_POS				EPR_PRINTING_STATE_TEXTCOLOR + 4
#define EPR_VERSION_NUMBER_CUSTOM	EPR_Z_PAUSE_POS+4

#define EPR_DISABLE_WIFI			EPR_VERSION_NUMBER_CUSTOM+4
#define EPR_ENABLE_WIFI_SCAN		EPR_DISABLE_WIFI+1

#define EPR_Z_MIN_PLUG				EPR_ENABLE_WIFI_SCAN + 1
#define EPR_Z_MAX_PLUG				EPR_Z_MIN_PLUG + 1

#define EPR_HOMING_BUMP_FEEDRATE_Z	EPR_Z_MAX_PLUG + 1
#define EPR_FAN_CONTRL	        	EPR_HOMING_BUMP_FEEDRATE_Z + 4

#define EPR_Z_0_MAX_DISTANCE		EPR_FAN_CONTRL + 4

#define EPR_PAUSE_Z1_RISE_POS		EPR_Z_0_MAX_DISTANCE+4
#define EPR_PAUSE_Z2_RISE_POS		EPR_PAUSE_Z1_RISE_POS+4
#define EPR_PAUSE_Z1_RISE_SPEED		EPR_PAUSE_Z2_RISE_POS+4
#define EPR_PAUSE_Z2_RISE_SPEED		EPR_PAUSE_Z1_RISE_SPEED+4
#define EPR_PAUSE_Z1_RETRACT_POS	EPR_PAUSE_Z2_RISE_SPEED+4
#define EPR_PAUSE_Z2_RETRACT_POS	EPR_PAUSE_Z1_RETRACT_POS+4
#define EPR_PAUSE_Z1_RETRACT_SPEED	EPR_PAUSE_Z2_RETRACT_POS+4
#define EPR_PAUSE_Z2_RETRACT_SPEED	EPR_PAUSE_Z1_RETRACT_SPEED+4

#define EPR_STOP_Z1_RISE_POS		EPR_PAUSE_Z2_RETRACT_SPEED+4
#define EPR_STOP_Z2_RISE_POS		EPR_STOP_Z1_RISE_POS+4
#define EPR_STOP_Z1_RISE_SPEED		EPR_STOP_Z2_RISE_POS+4
#define EPR_STOP_Z2_RISE_SPEED		EPR_STOP_Z1_RISE_SPEED+4
#define EPR_STOP_Z1_RETRACT_POS		EPR_STOP_Z2_RISE_SPEED+4
#define EPR_STOP_Z2_RETRACT_POS		EPR_STOP_Z1_RETRACT_POS+4
#define EPR_STOP_Z1_RETRACT_SPEED	EPR_STOP_Z2_RETRACT_POS+4
#define EPR_STOP_Z2_RETRACT_SPEED	EPR_STOP_Z1_RETRACT_SPEED+4

#define EPR_MANUAL_Z_MOVE_SPEED		EPR_STOP_Z2_RETRACT_SPEED+4


#define EPR_SLICE_ID_SAVE_FLAG		EPR_MANUAL_Z_MOVE_SPEED+4
#define EPR_SLICE_ID				EPR_SLICE_ID_SAVE_FLAG+1
#define EPR_STOP_PRINT_Z_POS		EPR_SLICE_ID + 10
#define EPR_STOP_PRINT_Z_SPEED		EPR_STOP_PRINT_Z_POS + 4

#define EPR_LCD_SYSTEM_TYPE			EPR_STOP_PRINT_Z_SPEED + 4
#define EPR_FACEBOOK				EPR_LCD_SYSTEM_TYPE + 50
#define EPR_WEBSITE					EPR_FACEBOOK+50
#define EPR_EMAIL					EPR_WEBSITE+50

#define EPR_RESIN_TANK_AREA			EPR_EMAIL+50
#define EPR_RESIN_THRESHOLD			EPR_RESIN_TANK_AREA+4
#define EPR_CORRECTION_THRESHOLD	EPR_RESIN_THRESHOLD+4
#define EPR_BLOCKING_THRESHOLD		EPR_CORRECTION_THRESHOLD+4

#define ERP_PRESS_SENSOR_TEST		EPR_BLOCKING_THRESHOLD+4

#define EPR_WARMING_TEMPERATURE_VALUE	ERP_PRESS_SENSOR_TEST+4
#define EPR_OUT_RANGE_TEMPERATURE_VALUE	EPR_WARMING_TEMPERATURE_VALUE+4

#define EPR_BLOCKING_END_POSITON		EPR_OUT_RANGE_TEMPERATURE_VALUE+4
#define EPR_BLOCKING_MOVE_SPEED			EPR_BLOCKING_END_POSITON+4
#define EPR_RESIN_SURFACE_END_POSITION	EPR_BLOCKING_MOVE_SPEED+4
#define EPR_RESIN_SURFACE_MOVE_SPEED	EPR_RESIN_SURFACE_END_POSITION+4
#define EPR_LEVELING_END_POSITION		EPR_RESIN_SURFACE_MOVE_SPEED+4
#define EPR_LEVELING_MOVE_SPEED			EPR_LEVELING_END_POSITION+4
#define EPR_LED_ON_COUNT				EPR_LEVELING_MOVE_SPEED+4
#define EPR_EXPOSURE_TOTAL_NUM			EPR_LED_ON_COUNT + 4
#define EPR_EXPOSURE_WARN_NUM			EPR_EXPOSURE_TOTAL_NUM + 4
#define EPR_RESIN_TANK_HEIGHT_MAX		EPR_EXPOSURE_WARN_NUM + 4
#define EPR_RESIN_TANK_HEIGHT_MIN		EPR_RESIN_TANK_HEIGHT_MAX + 4

#define EPR_MOVE_AFTER_HOME				EPR_RESIN_TANK_HEIGHT_MIN + 4

#define EPR_SENSOR_STATIC_TIME			EPR_MOVE_AFTER_HOME + 4
#define EPR_SENSOR_STATIC_THRESHOLD_SET	EPR_SENSOR_STATIC_TIME +4
#define EPR_STEP_VAL_OF_RESIN_DETDC		EPR_SENSOR_STATIC_THRESHOLD_SET + 4
#define EPR_STEP_VAL_OF_AUTO_LEVEL		EPR_STEP_VAL_OF_RESIN_DETDC + 4
#define EPR_STEP_VOL_COMPENSATION_VAL	EPR_STEP_VAL_OF_AUTO_LEVEL + 4
#define EPR_AUTO_LEVEL_STEP_TIME		EPR_STEP_VOL_COMPENSATION_VAL + 4
#define EPR_RESIN_INTERNAL_MOVE_SPEED	EPR_AUTO_LEVEL_STEP_TIME + 4
#define EPR_GET_AD_INTERVAL_TIME		EPR_RESIN_INTERNAL_MOVE_SPEED + 4


#define EPR_TEMP_SWITCH					EPR_GET_AD_INTERVAL_TIME + 4

#define EPR_END_ADDR					EPR_TEMP_SWITCH + 4			
#if EPR_END_ADDR > 4096
  #error "EPR_END_ADDR IS OVERFLOW!"
#endif

typedef struct
{
	uint8_t invert_z_dir;
	int8_t z_home_dir;
	float  z_min_pos;
	float  z_max_pos;
	uint8_t min_software_endstops;
	uint8_t max_software_endstops;
	float	homing_feedrate_z;
	float	homing_bump_feedrate_z;
	uint8_t z_min_endstop_inverting;
	uint8_t z_max_endstop_inverting;
	int16_t current_vref_z;
	float	z_pause_pos;
	
	uint8_t use_zmin_plug;
	uint8_t use_zmax_plug;
	
#ifdef USE_MKS_WIFI  
	char wifi_ap[32];
	char wifi_key[64];
	uint8_t wifi_mode_sel;

	char cloud_enable;	
	char cloud_hostUrl[64];
	int cloud_port;
#endif	
}CFG_PRINTER_ITMES;

typedef struct
{
	float min_probe_x;
	float max_probe_x;
	float min_probe_y;
	float max_probe_y;

	uint8_t core_axis_1;
	uint8_t core_axis_2;
	uint8_t normal_axis;

	uint8_t cfg_hardware_test_enable;
	uint32_t erase_eeprom;
	
}TMP_PRINTER_ITMES;

typedef struct
{
	volatile int8_t custom_pic_flag;
	
		int32_t background_color;
		int32_t title_bk_color;
		int32_t title_textcolor;
		int32_t text_color;

		int32_t btn_color;
		int32_t btn_sel_color;
		int32_t btn_text_bkcolor;
		int32_t btn_textcolor;
		int32_t btn_sel_textcolor;





		int32_t msg_area_bkcolor;
		int32_t state_msg_bkcolor;
		int32_t state_msg_textcolor;

		int32_t btn_state_sel_color;
		int32_t btn_state_sel_text_bkcolor;
		int32_t btn_state_sel_textcolor;

		int32_t printing_bar_color_left;
		int32_t printing_bar_color_right;
		int32_t printing_bar_text_color_left;
		int32_t printing_bar_text_color_right;

		int32_t dialog_color;
		int32_t dialog_text_color;
		int32_t dialog_btn_color;
		int32_t dialog_btn_textcolor;
		int32_t dialog_cancel_btn_color;
		int32_t dialog_confirm_btn_color;
		int32_t dialog_cancel_btn_textcolor;
		int32_t dialog_confirm_btn_textcolor;

		int32_t layer_area_bkcolor;
		int32_t printing_state_bkcolor;
		int32_t printing_state_text_color;

		int32_t state_background_color;
		int32_t state_text_color;
		int32_t filename_color;
		int32_t filename_sel_color;
		int32_t filename_background_color;
		int32_t printingstate_word_background_color;
		int32_t printingstate_word_color;


		int32_t btn_state_color;
		int32_t btn_state_textcolor;


		int32_t back_btn_color;
		int32_t back_btn_textcolor;









		volatile float curPos[3];
		volatile float curSprayerTemp[2];
		volatile float curBedTemp;
		volatile float desireSprayerTemp[2];
		volatile float desireBedTemp;
		volatile float desireSprayerTempBak_1[2];
	
		volatile float preheat_desireSprayerTemp[2];
		volatile float preheat_desireBedTemp;
	
	
		volatile int8_t curSprayerChoose;
		volatile int8_t curSprayerChoose_bak;
		volatile int8_t curTempType;
		volatile int8_t stepHeat;
		volatile int8_t fanOnoff;
		volatile uint8_t fanSpeed;
		volatile int8_t sprayerNum;
		volatile int8_t machineType;
		volatile uint16_t printSpeed;
		volatile uint16_t printExtSpeed0;
		volatile uint16_t printExtSpeed1;
		volatile uint8_t stepPrintSpeed;
		volatile int8_t extruStep;
		volatile int8_t extruSpeed;
		volatile int16_t moveSpeed;
		volatile int8_t extruSpeed_bak;
		volatile int16_t moveSpeed_bak;
		volatile float move_dist;
		volatile int8_t language;
		volatile int8_t baud;
		
		volatile int8_t fileSysType;
		volatile uint8_t touch_adj_flag;
		volatile int32_t touch_adj_xMin;
		volatile int32_t touch_adj_xMax;
		volatile int32_t touch_adj_yMin;
		volatile int32_t touch_adj_yMax;
	
		volatile uint8_t button_3d_effect_flag;
		volatile uint8_t have_ups;
		
		volatile int16_t pause_xpos;
		volatile int16_t pause_ypos;
		volatile int16_t pause_zpos;
	
		uint8_t MoreItem_pic_cnt;
	
		uint8_t func_btn1_display_flag;
		volatile uint8_t func_btn2_display_flag;
		volatile uint8_t func_btn3_display_flag;
	
		volatile uint8_t extern_chinese_flg;
	
		volatile uint8_t print_finish_close_machine_flg;	
	



		
		uint8_t morefunc_cnt;
#if 0
		uint32_t filamentchange_load_speed;
		uint32_t filamentchange_unload_speed;
		uint32_t filamentchange_load_length;
		uint32_t filamentchange_unload_length;
		uint32_t filament_load_limit_temper;
		uint32_t filament_unload_limit_temper;
		uint32_t filament_loading_time;
		uint32_t filament_unloading_time;
#endif		

#if 0	
		volatile uint8_t leveling_mode;
		volatile uint8_t leveling_point_number;
		
		volatile int16_t leveling_point1_x;
		volatile int16_t leveling_point1_y;
		volatile int16_t leveling_point2_x;
		volatile int16_t leveling_point2_y;
		volatile int16_t leveling_point3_x;
		volatile int16_t leveling_point3_y;
		volatile int16_t leveling_point4_x;
		volatile int16_t leveling_point4_y;
		volatile int16_t leveling_point5_x;
		volatile int16_t leveling_point5_y; 	
		
		volatile int32_t leveling_z_speed;
		volatile int32_t leveling_xy_speed;
#endif	

		volatile uint8_t temperature_ctrl_err;
	
		volatile uint8_t language_bak;
		volatile uint8_t sd_save_flg;

		volatile uint8_t rePrintFlag;
		volatile uint8_t pwrdn_mtrdn_level_flg;
		volatile int16_t Pause_ZADD;
		volatile int16_t Pause_XPOS;
		volatile int16_t Pause_YPOS;
		volatile uint8_t pre_fanSpeed;

		volatile uint8_t custom_bed_flag;
		volatile uint8_t firmware_type;
		volatile float preheat_max_desireSprayerTemp;
		volatile float preheat_max_desireBedTemp;
		volatile float curSprayerTempBak[2];
		volatile float desireSprayerTempBak;
		volatile float curBedTempBak;
		volatile float desireBedTempBak;
		volatile uint8_t breakpoint_reprint_flg;
		volatile float breakpoint_z_error;
	
		volatile uint8_t findpoint_start;
		volatile float	z_current_position;
		volatile float	find_z_current_position;
		volatile unsigned char z_display_pos[21];
		volatile unsigned char z_display_pos_bak[21];
		unsigned char F_speed[21];
		volatile unsigned char pwroff_save_mode;
		volatile unsigned char sd_saving;
		volatile uint8_t getzpos_flg;
		volatile uint8_t getzpos_enable;
		volatile float zpos;
		volatile unsigned char move_z_coordinate[20];
	
		volatile uint8_t insert_det_module;
	
		volatile uint8_t filament_det0_level_flg;
		volatile uint8_t filament_det1_level_flg;
		volatile uint8_t multiple_language;

		volatile float Zoffset;
		volatile float stepZoffset;
		volatile uint8_t zoffset_display_flg;
		volatile uint8_t quickstop_display_flg;	
    volatile uint8_t mask_det_Function;

		volatile char wifi_ap[32];
		volatile char wifi_key[64];
		volatile uint8_t wifi_mode_sel;		
    volatile uint8_t wifi_type;
		volatile char cloud_enable; 
		volatile char cloud_hostUrl[96];
		volatile int cloud_port;

		volatile uint8_t btn_text_offset;
		volatile uint8_t display_style;

		volatile float breakpoint_z_pos;
		volatile uint8_t beeper_on;
		volatile uint8_t temp_swtich;
		volatile int16_t clean_time;
		volatile int16_t clean_time_bak;

		volatile uint8_t version_number_custom;
		
		volatile uint8_t wifi_scan;
		volatile uint8_t wifi_btn_state;

		volatile uint8_t fan_ctrl;
		volatile float Transition_interval;
		volatile float Transition_expo_time;
		float zoffset_max;
		int16_t  print_finish_zpos;
		int16_t  print_finish_zspeed;
		uint8_t change_id_flg;
		uint8_t release_verion[32];


		uint32_t z_test_distance;
		uint32_t z_test_speed;
		uint32_t z_test_time;
		int16_t manual_move_speed;	

		int16_t pause_z1_rise_pos;
		int16_t pause_z2_rise_pos;
		int16_t pause_z1_rise_speed;
		int16_t pause_z2_rise_speed;
		int16_t pause_z1_retract_pos;
		int16_t pause_z2_retract_pos;		
		int16_t pause_z1_retract_speed;
		int16_t pause_z2_retract_speed;	

		int16_t stop_z1_rise_pos;
		int16_t stop_z2_rise_pos;
		int16_t stop_z1_rise_speed;
		int16_t stop_z2_rise_speed;
		int16_t stop_z1_retract_pos;
		int16_t stop_z2_retract_pos;		
		int16_t stop_z1_retract_speed;
		int16_t stop_z2_retract_speed;	

		int16_t manual_move_z_speed;

		int16_t warming_temperature;
		int16_t out_of_range_temperature;

		uint32_t total_num;
		uint32_t exposure_total_num;
		uint32_t exposure_warn_num;
		uint32_t manual_set_total_num;
		uint8_t total_num_manual_set_en;
		uint8_t move_enable_after_home;
}CFG_ITMES;

typedef struct
{
	FIL curFile;
	uint32_t fileSize;
	uint16_t bytesHaveRead;
	uint32_t totalRead;
	uint32_t totalSend;

	uint16_t bufPoint;
	uint8_t file_open_flag;
	
} FILE_PRINT_STATE;

extern FILE_PRINT_STATE gCurFileState;

extern CFG_PRINTER_ITMES mksCfg;
extern TMP_PRINTER_ITMES mksTmp;
extern CFG_ITMES gCfgItems;

extern float home_bump_mm_P[XYZ];
extern signed char home_dir_P[XYZ];
extern float base_min_pos_P[XYZ];
extern float base_max_pos_P[XYZ];
extern float soft_endstop_min[XYZ],soft_endstop_max[XYZ];
extern float max_length_P[XYZ];
extern float base_home_pos_P[XYZ];
extern float homing_feedrate_mm_s[4];
extern float  z_homing_bump_feedrate_mm_s;
extern int16_t heater_maxtemp[2];
extern int16_t heater_mintemp[2];

extern unsigned char status_screen0_bmp[];
extern unsigned char status_screen1_bmp[];

extern char lcd_status_message[];

extern float xy_probe_feedrate_mm_s;
extern float manual_feedrate_mm_m[4];

extern uint8_t total_probe_points;


void epr_write_data(uint16_t pos, const uint8_t* value, uint16_t size);
void epr_read_data(int pos, uint8_t* value, uint16_t size);
void epr_read_string(int pos, uint8_t* value);





#ifdef __cplusplus
}
#endif

#endif   
