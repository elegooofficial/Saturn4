
#ifndef __MKS_DLP_MAIN_H_
#define __MKS_DLP_MAIN_H_
#ifdef __cplusplus
 extern "C" {
#endif

#include "ff.h"

#define TRUE_HIGHT			(mksCfg.z_max_pos - 5)
#define STATIC_TIME			500
#define TEN_DATA  			10
#define SPEED_LIMIT			20
#define CONTINUOUS_TIMES	9

#define FPGA_CMD_RESET		1


#define MAX_RESIN_CAPACITY	(cs1237_para.Resin_tank_height_max * cs1237_para.Resin_tank_area)
#define MIN_RESIN_CAPACITY	(cs1237_para.Resin_tank_height_min * cs1237_para.Resin_tank_area)


#define UV_LED  	1
#define LED_FAN    	2
#define MB_FAN    	3

#define UV_LED_OFF		BspLedSetDuty(0)
#define UV_LED_ON(X)	BspLedSetDuty(X)
#if 1
#define LED_FAN_OFF		BspGpioSet(FAN0_GPIO_Port, FAN0_Pin, 0);
#define LED_FAN_ON(X)	BspGpioSet(FAN0_GPIO_Port, FAN0_Pin, 1);
#define MB_FAN_OFF		BspGpioSet(FAN1_GPIO_Port, FAN1_Pin, 0);
#define MB_FAN_ON(X)	BspGpioSet(FAN1_GPIO_Port, FAN1_Pin, 1);
#define AIR_FAN_OFF		BspGpioSet(FAN2_GPIO_Port, FAN2_Pin, 0);
#define AIR_FAN_ON(X)	BspGpioSet(FAN2_GPIO_Port, FAN2_Pin, 1);

#else
#define LED_FAN_OFF		
#define LED_FAN_ON(X)	
#define MB_FAN_OFF		
#define MB_FAN_ON(X)	

#endif

typedef enum
{
   Exposure_idle,
   Exposure_test,
   Exposure_buttomlayer,
   Exposure_generallayer
}led_exposure;

extern led_exposure led_state;











#define USE_DMA_IRQ	0



#define USE_GOO_FILE










#define def_mipi_101_12k


#if defined(def_mipi_101_12k)
#define def_8_bit 1
#else
#define def_8_bit 1
#endif

#if defined(def_lvds_91_6k_3000)
	#if def_8_bit
		#define  X_RATIO 3000
		#define  Y_RATIO 5760 

		#define  DATA_LEN_V4		(5760)
		#define  DATA_CRC_LEN_V4	(5764)
		#define  TXDATA_LEN_V4		(5768)

		#define  DATA_CRC32_LEN_V4	(1441)

	#else
		#define  X_RATIO 3000
		#define  Y_RATIO 5760 

		#define  DATA_LEN_V4		(2880)
		#define  DATA_CRC_LEN_V4	(2884)
		#define  TXDATA_LEN_V4		(2888)

		#define  DATA_CRC32_LEN_V4	(721)
    #endif
#elif defined(def_lvds_91_6k_3600)
	#if def_8_bit
		#define  X_RATIO 3600
		#define  Y_RATIO 5760 
	
		#define  DATA_LEN_V4		(5760)
		#define  DATA_CRC_LEN_V4	(5764)
		#define  TXDATA_LEN_V4		(5768)
	
		#define  DATA_CRC32_LEN_V4	(1441)
	
	#else
		#define  X_RATIO 3600
		#define  Y_RATIO 5760 
	
		#define  DATA_LEN_V4		(2880)
		#define  DATA_CRC_LEN_V4	(2884)
		#define  TXDATA_LEN_V4		(2888)
	
		#define  DATA_CRC32_LEN_V4	(721)
    #endif


#elif defined(def_89_4k)

	#if def_8_bit
	#define  X_RATIO 2400
	#define  Y_RATIO 3840
				
	#define  DATA_LEN_V4		(3840)
	#define  DATA_CRC_LEN_V4	(3844)
	#define  TXDATA_LEN_V4		(3848)
				
	#define  DATA_CRC32_LEN_V4	(961)
				
	#else
	#define  X_RATIO 2400
	#define  Y_RATIO 3840
				
	#define  DATA_LEN_V4		(1920)
	#define  DATA_CRC_LEN_V4	(1924)
	#define  TXDATA_LEN_V4		(1928)
				
	#define  DATA_CRC32_LEN_V4	(481)
	#endif

#elif defined(def_66_91_4k)
	#if def_8_bit
	#define  X_RATIO 2560
	#define  Y_RATIO 4096 

	#define  DATA_LEN_V4		(4096)
	#define  DATA_CRC_LEN_V4	(4100)
	#define  TXDATA_LEN_V4		(4104)

	#define  DATA_CRC32_LEN_V4	(1025)

	#else
	#define  X_RATIO 2560
	#define  Y_RATIO 4096 

	#define  DATA_LEN_V4		(2048)
	#define  DATA_CRC_LEN_V4	(2052)
	#define  TXDATA_LEN_V4		(2056)

	#define  DATA_CRC32_LEN_V4	(513)
	#endif


#elif defined(def_70_8k)
	#if def_8_bit
		#define  X_RATIO 3240
		#define  Y_RATIO 7500

		#define  FILLCODE_1_V4 		(90)
		#define  FILLCODE_2_V4		(16)
		#define  DATA_LEN_V4		(7680)
		#define  DATA_CRC_LEN_V4	(7684)
		#define  TXDATA_LEN_V4		(7688)

		#define  DATA_CRC32_LEN_V4	(1921)	
	#else
		#define  X_RATIO 3240
		#define  Y_RATIO 7500

		#define  FILLCODE_1_V4 		(90)
		#define  FILLCODE_2_V4		(16)
		#define  DATA_LEN_V4		(3840)
		#define  DATA_CRC_LEN_V4	(3844)
		#define  TXDATA_LEN_V4		(3848)

		#define  DATA_CRC32_LEN_V4	(961)
	#endif
#elif defined(def_101_8k)
	#define  X_RATIO 4096
	#define  Y_RATIO 7680		

	#define  DATA_LEN_V4		(3840)
	#define  DATA_CRC_LEN_V4	(3844)
	#define  TXDATA_LEN_V4		(3848)

	#define  DATA_CRC32_LEN_V4	(961)
#elif defined(def_mipi_101_12k)
	#define  X_RATIO 5120
	#define  Y_RATIO 11520		

	#define  DATA_LEN_V4		(1440)
	#define  DATA_CRC_LEN_V4	(1444)
	#define  TXDATA_LEN_V4		(1448)

	#define  DATA_CRC32_LEN_V4	(361)

#endif

#define BANK_USED_ID0 0
#define BANK_USED_ID1 1
#define BANK_USED_ID2 2
#define BANK_USED_ID3 3

#define WORK_USED_BANK	BANK_USED_ID0
#define TEST_USED_BANK	BANK_USED_ID1
#define CLEAN_USED_BANK	BANK_USED_ID2

#define THICKNESS_RATION	1
#define MAX_RETRAN_TIMES	5

#define BUZZER_MAX_CYCLE	5



#define POWEROFF_RESUME_BUF_LEN	20
#define POWEROFF_RESUME_BLOCK	11


#if defined(def_lvds_91_6k_3000)
#define REDUCE_RATION	20
#define X_RATIO_TFT	(X_RATIO/REDUCE_RATION)
#define Y_RATIO_TFT	(Y_RATIO/REDUCE_RATION)
#define DATA_LEN_TFT 36
#elif defined(def_lvds_91_6k_3600)
#define REDUCE_RATION	24
#define X_RATIO_TFT	(X_RATIO/REDUCE_RATION)
#define Y_RATIO_TFT	(Y_RATIO/REDUCE_RATION)
#define DATA_LEN_TFT 30

#elif defined(def_89_4k)
#define REDUCE_RATION	16
#define X_RATIO_TFT	(X_RATIO/REDUCE_RATION)
#define Y_RATIO_TFT	(Y_RATIO/REDUCE_RATION)
#define DATA_LEN_TFT 30

#elif defined(def_66_91_4k)
#define REDUCE_RATION	16
#define X_RATIO_TFT	(X_RATIO/REDUCE_RATION)
#define Y_RATIO_TFT	(Y_RATIO/REDUCE_RATION)
#define DATA_LEN_TFT 32

#elif defined(def_70_8k)
#define REDUCE_RATION	24
#define X_RATIO_TFT	(X_RATIO/REDUCE_RATION)
#define Y_RATIO_TFT	(Y_RATIO/REDUCE_RATION)
#define DATA_LEN_TFT 39

#elif defined(def_101_8k)
#define REDUCE_RATION	24
#define X_RATIO_TFT	(X_RATIO/REDUCE_RATION)
#define Y_RATIO_TFT	(Y_RATIO/REDUCE_RATION)
#define DATA_LEN_TFT 40
#elif defined(def_mipi_101_12k)
#define REDUCE_RATION	45
#define X_RATIO_TFT	160
#define Y_RATIO_TFT	256
#define DATA_LEN_TFT 32

#endif


struct DLP_Screen_set
{
	uint16_t	Bottomlayers;
	uint32_t	LedOffTime;
	uint32_t	BottomLedOnTime;
	uint32_t	LedOnTime;
	
	uint16_t BottomRise_len;
	uint16_t BottomRise_feedrate;
	uint16_t GeneralRise_len;
	uint16_t GeneralRise_feedrate;
	uint16_t Fall_feedrate;
	uint16_t BottomLight_pwm;
	uint16_t GeneralLight_pwm;
};


struct Print_file_para_set
{
	uint8_t bottomlayer_change_flg;
	uint8_t LedOffTime_change_flg;
	uint8_t BottomLedOnTime_change_flg;
	uint8_t LedOnTime_change_flg;
};


struct DLP_HEAD
{

		uint8_t 	Version[4];
		uint8_t 	identifier[8];
		uint8_t 	software_info[32];

		uint8_t		software_version[24];

		uint8_t		file_time[24];

		uint8_t     printer_name[32];
		uint8_t     printer_type[32];
		uint8_t     profile_name[32];
		uint16_t    Anti_aliasing_level;
		uint16_t	grey_level;
		uint16_t	blur_level;
		
		uint32_t	totalLayers;
		uint16_t	XResolution;
		uint16_t	YResolution;

		uint8_t     X_mirror;
		uint8_t		Y_mirror;
		
		float		PlatformXLength;
		float		PlatformYLength;
		float		PlatformZLength;		

		float		LayerThickness;

		uint32_t	ExposureTime;
		uint8_t 	Exposure_delay_mode;
		
		uint32_t	TurnOffTime;

		uint32_t	btm_Before_lift_static_time;
		uint32_t	btm_After_lift_static_time;
		uint32_t	btm_After_retract_static_time;

		uint32_t 	Before_lift_static_time;
		uint32_t	After_lift_static_time;
		uint32_t	After_retract_static_time;
		
		uint32_t	BottomExposureTime;
		uint32_t	Bottomlayers;
		uint32_t	Bottomlayers_bak;
		uint32_t	ExposureTime_bak;		
		uint32_t	BottomExposureTime_bak; 

		float 		BottomLiftDist;
		float 		BottomLiftSpeed;
		float 		LiftDist;
		float 		LiftSpeed;
		float 		BottomRetractDist;
		float 		BottomRetractSpeed;
		float 		RetractDist;
		float 		RetractSpeed;
		
		float 		BottomLift_second_Dist;
		float 		BottomLift_second_Speed;
		float 		Lift_second_Dist;
		float 		Lift_second_Speed;
		float 		BottomRetract_second_Dist;
		float 		BottomRetract_second_Speed;
		float 		Retract_second_Dist;
		float 		Retract_second_Speed;
		
		uint16_t 	BottomLigthPwm;
		uint16_t 	LigthPwm;

		uint8_t 	Advance_Mode;
		uint32_t 	PrintTimes;
		float   	TotalVolume;
		float   	TotalWeight;
		float   	TotalPrice;
		uint8_t		PriceUnit[8];
		
		uint32_t    LayerContent_position_offset;
		uint8_t		Grayscale_level;
		uint8_t		transition_layers;
		uint8_t 	cur_PauseFlag;
		float 		cur_PausePositonZ;
		float 		cur_layerPositionZ;
		float 		cur_layerExposureTime;
		float 		cur_layerOffTime;
		float 		cur_layer_Before_lift_static_time;
		float 		cur_layer_After_lift_static_time;
		float 		cur_layer_After_retract_static_time;
		float 		cur_layer_LiftDist;
		float 		cur_layer_LiftSpeed;
		float 		cur_layer_Lift_Second_Dist;
		float 		cur_layer_Lift_Second_Speed;
		float 		cur_layer_RetractDist;
		float 		cur_layer_RetractSpeed;
		float 		cur_layer_Retract_Second_Dist;
		float 		cur_layer_Retract_Second_Speed;
		uint16_t 	cur_layer_LigthPwm;
		

};


struct CPLD_DATA_FRAME
{
#pragma pack(1)  





	uint8_t mark1;		


	uint8_t mark2;

	uint8_t data[DATA_LEN_V4];
	uint8_t fillcode_16bit[2];


	uint32_t CRC32;

#pragma pack()        
};


struct CPLD_CMD_FRAME
{
#pragma pack(1)


	uint8_t mark;



	uint8_t data1;




	uint8_t data2;

#pragma pack()
};


struct DLP_BMP_LINE
{




		
#pragma pack(1)                  
	CPLD_DATA_FRAME d_frame;


#pragma pack()                  
		
};


struct DLP_BMP
{


	uint32_t totalPoint;
	uint32_t currentPoint;

	uint16_t coordinate_X;
	uint16_t current_line;

	DLP_BMP_LINE line;
};



struct DLP_STATUS
{

	uint16_t currentLayer;
	uint8_t curBottomlayers;

	bool exposure;
	bool transferComplete;
	
	uint32_t test_exposure_time;
	bool led_status;
	bool pause_ledStatus;
	bool quickStop_status;
	uint32_t release_time;

	bool Before_lift_status;
	bool After_lift_status;
	bool After_retract_status;
};

typedef enum
{
	DLP_MOVING = 0xa6,
	DLP_STOPED,
} DLP_MOVE_STATUS;


struct DLP_POWEROFF_RESUME
{

	uint32_t sdpos[POWEROFF_RESUME_BUF_LEN];
	uint16_t layer[POWEROFF_RESUME_BUF_LEN];
	DLP_MOVE_STATUS status[POWEROFF_RESUME_BUF_LEN];
	uint32_t seconds[POWEROFF_RESUME_BUF_LEN];
	uint16_t addr;

};


typedef enum
{
	check_idle,	
	check_get_sensor_init_val,
	check_blocking,
	check_second_blocking,
	check_ignore_blocking,
	check_resin_enough,
	check_ignore_resin_enough,
	check_resin_empty,
	check_comfirm_level_position,
	check_leveling_position,
	check_error,
	check_quit,
	check_ok_print_start,
} press_check_state;

typedef enum
{
	exposure_normal,
	exposure_pause
}expose_exec_state;
	
typedef struct _exposure_para
{
	int32_t exposure_remain_time;
	int32_t exposure_test_time_bak;
	uint8_t expos_pause_restart;
	
}exposure_para;

extern exposure_para exposure_test;

class MKS_DLP {
	private:
	
	DLP_HEAD head;
	DLP_BMP bmp;
	DLP_STATUS status;
	CPLD_CMD_FRAME cmd;
	char displayInTFT_ON;
	char displayInTFT_OFF;
	DLP_POWEROFF_RESUME poweroff_resume;
		
	public:
	volatile uint32_t tick_ms;
	uint16_t buzzer_buffer[BUZZER_MAX_CYCLE][2];
	uint8_t buzzer_ena;
	
	bool quick_stop_ena;

	bool Expo_time_flg;
	uint32_t Expo_time_cnt;
	uint32_t Expo_time_max;
	uint32_t Expo_time_over_cnt;
	uint8_t print_file_type;

	uint32_t BottomExposueTime_bak;
	uint32_t NormalExposueTime_bak;
	uint32_t ExposueOffTime_bak;

	uint8_t BottomExposueTime_change_flg;
	uint8_t NormalExposueTime_change_flg;
	uint8_t ExposueOffTime_change_flg;

	uint32_t Correction_ok_flg;
	press_check_state print_process;
	float  Resin_tank_area;
	
#if defined(MKS_DLP_WRITE_FILE)	|| defined(MKS_DLP_WRITE_TFT_FILE)
	FIL	file;
#endif		
	MKS_DLP();
	void status_init_for_display();
	void status_init();
	void reset_status();
	void getHead1();
	void getHead2();
	void getHead3();
	int8_t get_layer_definition();
	bool startFileprint();

	void moveMax_Z();
	void moveRelative_Z(float Z,float feedrate);
	void moveRelative_Z_Nowait(float Z,float feedrate);

	uint8_t bank2disp_read();
	uint8_t bank2disp_enable(uint8_t bank_used_id,uint8_t scan_en,uint8_t rd_sdram_en,uint8_t clear_en);
	uint8_t bank2disp_full_display_enable(uint8_t full_en);
	uint8_t bank2disp_Test_display_enable(uint8_t test_en);
	void MCU2FPGA_pwm_enable(uint8_t ctl_type,uint8_t test_en,uint8_t pwm);

	void line_gen_data_V2_4k(uint16_t line,uint8_t bank_used_id);
	void line_gen_data_TFT_V2(uint16_t line);
	void line_gen_logo_data_TFT_V2(uint16_t line);

	void send_zip_date_to_FPGA(uint8_t *data);
	void send_same_zip_date_to_FPGA(uint8_t data,uint16_t count);
    int8_t get_sdcard_bmps_goo();	
	void get_available_bmps();

	void bottomLayerPrint_V2();
	void GeneralLayersPrint_V2();
	void printingHasFinished();
	
	void ExposureDataTrans_square_lvds_6k();
	void ExposureDataTrans_square_mipi_12k();
	void CleanDataTrans();
	void ExposureTest();
	uint8_t get_logo_expo_bmps_goo();

	void led_on();
	void led_off();
	void power_on();
	void power_off();
	void dlp_start();
	

	void set_LedOnTime(uint16_t value);
	void set_LedOnTime(float value);
	void set_LedOffTime(uint16_t value);
	void set_LedOffTime(float value);
	void set_Bottomlayers(uint16_t value);
	void set_BottomLedOnTime(uint16_t value);
	void set_BottomLedOnTime(float value);
	void set_btm_BLS_Time(float value);
	void set_btm_ALS_Time(float value);
	void set_btm_ARS_Time(float value);	
	void set_BLS_Time(float value);
	void set_ALS_Time(float value);
	void set_ARS_Time(float value);
	void set_test_exposure_time(uint16_t value);
	void set_Zoffset();
	uint8_t get_mode();
	float get_BLS_Time();
	float get_ALS_Time();
	float get_ARS_Time();
	uint32_t get_LedOnTime_ms();
	uint32_t get_LedOffTime_ms();
	uint32_t get_BottomLedOnTime_ms();

	float get_ALL_Lift_Hight();
	void  set_All_Lift_Hight(float value);
		
	float get_Lift_Hight();	
	float get_Bottom_Lift_Hight();
	float get_Bottom_Lift_second_Hight();
	float get_Normal_Lift_Hight();
	float get_Normal_Lift_second_Hight();
    float get_Bottom_Rectract_Hight();
	float get_Bottom_Rectract_second_Hight();
    float get_Rectract_Hight();
	float get_Rectract_second_Hight();	
	float get_Bottom_Lift_Speed();
	float get_Bottom_Lift_second_Speed();
	float get_Normal_Lift_Speed();
	float get_Normal_Lift_second_Speed();
	float get_Bottom_Rectract_Speed();
	float get_Bottom_Rectract_second_Speed();
	float get_Rectract_Speed();
	float get_Rectract_second_Speed();
	

	void set_Bottom_Lift_Hight(float value);	
	void set_Bottom_Second_Lift_Hight(float value);
	void set_Lift_Hight(float value);
	void set_Lift_Second_Hight(float value);	
	void set_BottomRectract_Hight(float value);
	void set_BottomRectract_Second_Hight(float value);
	void set_Rectract_Hight(float value);	
	void set_Rectract_Second_Hight(float value);
	void set_Bottom_Lift_Speed(float value);
	void set_Bottom_Lift_Second_Speed(float value);
	void set_Normal_Lift_Speed(float value);
	void set_Normal_Lift_Second_Speed(float value);
	void set_BottomRectract_Speed(float value);
	void set_BottomRectract_Second_Speed(float value);	
	void set_Rectract_Speed(float value);
	void set_Rectract_Second_Speed(float value);

	
	uint16_t get_totalLayers();
	uint16_t get_currentLayer();
	uint32_t get_totalPrintTime();
	uint8_t get_Exposure_delay_Mode();
	uint8_t get_cpld_ver();
	
	bool get_led_status();
	uint32_t get_LayerContent_position_offset();
	uint8_t get_status_curBottomlayers();

	void buzzer_enable(uint8_t status);
	void buzzer_tone(uint16_t buzzer_duration,uint16_t quiet_duration,uint8_t cycle);
	void buzzer_polling();
	uint8_t get_buzzer_status();

	void PrintStatePolling();
	bool pausePrint();
	void resumePrint();
	void stopPrint();
	void write_Information_paused();

	void quick_stop();
	void quick_stop_and_clear_queue(uint8_t sel_voice);

	float get_LedOnTime();
	float get_LedOffTime();
	uint16_t get_Bottomlayers();
	float get_BottomLedOnTime();
	bool get_quickStop_status();
	void set_quickStop_status(bool sta);	

	void quit_print();
	void Pause_before_expo();
	void Sensor_polling();
	void press_sensor_calc_handle();
	void enter_printing();
	void Printing_Check_Udisk_Disconnect();

	void draw_return_printing_ui();
	void draw_print();

	 void ExposureTest_wifi(uint32_t expo_time);
	 void ExposureAll_on();
	 void ExposureAll_on(uint32_t expo_time);
	 void ExposureAll_off();
	 void Expos_exe_over();
	 void Set_ExposureTest_time(uint32_t t);
	 uint32_t Get_ExposureTest_time();	 
};

extern MKS_DLP mksdlp;



#ifdef __cplusplus
}
#endif

#endif
