#ifndef _CS1237_H_
#define _CS1237_H_



#define Dout_GPIO_Port    		GPIO3
#define Dout_Pin          		18U
#define Dout_GPIO_MUXC    		IOMUXC_GPIO_SD_B0_05_GPIO3_IO18
#define Dout_SIOF         		0
#define Dout_GPIO_OUT_CONFGI  	0x10B0U
#define Dout_GPIO_IN_CONFGI  	0x1F081U

#define CLK_GPIO_Port    		GPIO3
#define CLK_Pin          		24U
#define CLK_GPIO_MUXC    		IOMUXC_GPIO_SD_B1_04_GPIO3_IO24
#define CLK_SIOF         		0
#define CLK_GPIO_CONFGI  		0x10B1U
#define CLK_GPIO_IN_CONFGI		0x1F081U



typedef struct _cs1237_para_def
{
	uint8_t press_sensor_test_display;
	uint8_t press_sensor_test_flg;
	
	int32_t Resin_tank_area;
	int32_t Resin_tank_height_max;
	int32_t Resin_tank_height_min;

	int32_t init_adc;
	int32_t cur_adc;
	int32_t cur_press_adc;
	uint8_t test_cnt;
	int32_t first_get_init_adc;
	int32_t second_get_init_adc;

	uint8_t effective_count;

	int32_t resin_surface_press_threshold;
	int32_t Correction_threshold;
	int32_t Detachment_threshold;
	int32_t Blocking_threshold;

	int32_t blocking_check_end_position;
	int32_t blocking_check_speed;
	int32_t resin_surface_check_end_position;
	int32_t resin_surface_check_speed;
	int32_t resin_internal_check_speed;
	int32_t leveling_check_end_position;
	int32_t leveling_check_speed;

	uint8_t sensor_static_time;
	int32_t sensor_static_threshold_set;
	int32_t resin_vol_compensation_val;
	float step_val_of_resin_detection;
	float step_val_of_auto_leveling;
	float auto_level_step_times;
	float get_ad_interval_time;
}cs1237_para_def;

extern cs1237_para_def cs1237_para;

extern uint8_t cs1237_check();
extern void CS1237_GPIO_Init();
extern int32_t CS1237_ReadADC();
extern void CS1237_Init();
extern int32_t get_cs1237_initia_ad_val();
extern int32_t get_current_press_value();
extern int32_t get_cs1237_current_adc();

#endif
