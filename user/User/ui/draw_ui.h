#ifndef _DRAW_UI_
#define _DRAW_UI_
#include "stdint.h"

#include "main.h"

#include "gui.h"
#include "button.h"
#include "PROGBAR.h"
#include "LISTBOX.h"
#include "text.h"
#include "string_deal.h"

#include "mks_cfg.h"
#include "id_manage.h"

#include "mks_dlp_main.h"
#include "string_deal.h"
#include "pic.h"
#include "Multi_language.h"
#include "mks_test.h"
#include "pic_manager.h"
#include "mks_reprint.h"

#include "draw_ready_print.h"
#include "draw_tool.h"
#include "draw_set.h"
#include "draw_print_file.h"
#include "draw_detection.h"
#include "draw_ExposureTest.h"
#include "draw_clean.h"
#include "draw_service.h"
#include "draw_info.h"
#include "draw_operate.h"
#include "draw_preview.h"
#include "draw_language.h"
#include "draw_printing.h"
#include "draw_move_motor.h"
#include "draw_zero.h"
#include "draw_dialog.h"
#include "draw_keyboard.h"
#include "draw_autocheck.h"

typedef enum
{
	dialog_idle,
    dialog_languge,
	dialog_unhome,
	dialog_setZ0,
	dialog_stop_print,
	dialog_print_finish,
}_dialog_type;

extern _dialog_type dialog_type;


extern char value_test;
#if 0
typedef struct Screen_size
{
	uint8_t display_style;
	uint8_t firstpage_gap;

	uint8_t gap_h;
	uint8_t gap_v;
	
	uint16_t width;
	uint16_t high;
	
	uint16_t btn_x_pixel;
	uint16_t btn_y_pixel;
	
	uint16_t title_xpos;
	uint16_t title_ypos;
	uint16_t title_high;

	
}Screen;

extern Screen TFT_screen;
#endif



#define VERSION_WITH_PIC	1
extern uint32_t To_pre_view;
extern uint8_t gcode_preview_over;
extern uint8_t flash_preview_begin;
extern uint8_t default_preview_flg;

extern uint32_t row;



#define PREVIEW_LITTLE_PIC_SIZE		40910
#define PREVIEW_SIZE			202720

#define LCD_WIDTH		320
#define LCD_HEIGHT		480

#define titleHeight	0

#define imgHeight		LCD_HEIGHT

#define TITLE_XPOS
#define TITLE_YPOS

#define MARGIN_PIXEL  3

#define INTERVAL_H	15
#define INTERVAL_V	33

#define MAIN_MENU_X_GAP 15

#define BTN_TEXT_X_PIXEL 140
#define BTN_TEXT_Y_PIXEL 30

#define BTN_X_PIXEL	140
#define BTN_Y_PIXEL	116

#define BTN_PIC_X_PIXEL	140
#define BTN_PIC_Y_PIXEL	116

#define BTN_PIC_X_OFFSET		0
#define BTN_PIC_Y_OFFSET		0

#define BTN_TEXT_OFFSET		8

#define OTHER_BTN_XPIEL		117
#define OTHER_BTN_YPIEL		92

#define STATE_PIC_X_PIXEL	45
#define STATE_PIC_Y_PIXEL	45

#define FILE_PRE_PIC_X_OFFSET	12
#define FILE_PRE_PIC_Y_OFFSET	0


#define GUI_PURPLE			0x300018



#define GUI_RET_BUTTON_COLOR			GUI_BLACK
#define GUI_STATE_COLOR        			GUI_BLACK
#define GUI_BK_CLOLOR					GUI_BLACK
#define GUI_TITLE_TEXT_COLOR			GUI_WHITE
#define GUI_STATE_TEXT_COLOR			GUI_WHITE
#define GUI_FILE_NAME_TEXT_COLOR		GUI_WHITE
#define GUI_FILE_NAME_BK_COLOR			GUI_BLACK
#define GUI_PRINTING_STATE_BK_COLOR		GUI_BLACK
#define GUI_PRINTING_STATE_TEXT_COLOR		GUI_WHITE


#define GUI_BUTTON_COLOR		GUI_BLACK
#define GUI_FOCUS_CLOLOR		GUI_RET_BUTTON_COLOR


#define GUI_DARKGREEN2         GUI_DARKGREEN



extern char BMP_PIC_X ;
extern char BMP_PIC_Y;

#define BMP_PIC_X_H		0
#define BMP_PIC_Y_H    0


#define FILE_SYS_USB	0
#define FILE_SYS_SD	1


struct PressEvt
{
 int x;
 int y;
 unsigned char pressed;
};

typedef struct
{
	
	int16_t  	days;
	uint16_t    hours;
	uint8_t    	minutes;
	volatile int8_t    seconds;
	int8_t    	ms_10;
	int8_t		start;
	
} PRINT_TIME;

extern PRINT_TIME  print_time;



typedef enum
{
	MAIN_UI,
	PRINT_READY_UI,
	PRINT_FILE_UI,
	PRINTING_UI,
	MOVE_MOTOR_UI,
	OPERATE_UI,
	PAUSE_UI,
	EXTRUSION_UI,
	FAN_UI,
	PRE_HEAT_UI,
	CHANGE_SPEED_UI,
	TEMP_UI,
	SET_UI,
	ZERO_UI,
	SPRAYER_UI,
	MACHINE_UI,
	LANGUAGE_UI,
	ABOUT_UI,
	LOG_UI,
	DISK_UI,
	CALIBRATE_UI,
	DIALOG_UI,
	WIFI_UI,
	MORE_UI,
	FILETRANSFER_UI,
	FILETRANSFERSTATE_UI,
	PRINT_MORE_UI,
	FILAMENTCHANGE_UI,
	LEVELING_UI,
	MESHLEVELING_UI,
	BIND_UI,
	ZOFFSET_UI,
	TOOL_UI,
	TOOL2_UI,
	WIFI_LIST_UI,
	KEYBOARD_UI,
	TIPS_UI,
	DETECTION_UI,
	EXPOSURE_UI,
	SERVICE_UI,
	INFO_UI,
	PREVIEW_UI,
	CLEAN_UI,
	KEY_BOARD_UI,
	HARDWARE_TEST_UI,
	AUTOCHECK_UI
} DISP_STATE;

typedef struct
{
	DISP_STATE _disp_state[100];
	char       _disp_index;
	
} DISP_STATE_STACK;

#define  CB_EVENT_DEPTH	20
typedef struct
{	
	int16_t event[CB_EVENT_DEPTH];
	int8_t  r_idx;
	int8_t  w_idx;
	
} CB_EVENT_STACK;


typedef enum
{
	SD_NOT_INIT = 1,
	SD_INIT_OK,
	SD_FILE_RET_BEGIN,
	SD_FILE_RET_END,
	SD_SEL_FILE
	
} SD_STATE;





typedef struct
{
	BUTTON_Handle btnHandle;
	GUI_BITMAP btnPic;
	
} BUTTON_STRUCT;


#if defined(__cplusplus)
extern "C" {
#endif

extern uint8_t logo_send_ok;

extern CFG_ITMES gCfgItems;

extern uint8_t temperature_change_frequency;





extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_song16;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_song20;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_HANSANS_M20;

extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_HarmonyOS_M20;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_HarmonyOS_M030;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_HarmonyOS_M30;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_HarmonyOS_M38;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_HarmonyOS_R30;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_HarmonyOS_R40;

extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_Alieron_M22;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_Alieron_M24;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_Alieron_M26;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_Alieron_M30;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_Alieron_R26;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_Alieron_R30;
extern GUI_CONST_STORAGE GUI_FONT GUI_Fontfont_Alieron_R40;






extern DISP_STATE disp_state;
extern DISP_STATE last_disp_state;
extern DISP_STATE_STACK disp_state_stack;

#if _LFN_UNICODE
extern TCHAR curFileName[150];
#else
extern char curFileName[150];
#endif


extern void DRAW_LOGO();
extern int8_t get_printing_rate(FIL *fileHandle);
extern void disp_sel_lang(void);
extern void draw_return_ui();

extern void clear_cur_ui(void);
extern char *creat_title_text(void);
extern void gui_view_init(void);
extern void push_cb_stack(int16_t event_id);
extern void GUI_callback(void);

extern void GUI_RefreshPage(void);
extern void save_preview_to_flash(char *path,int xpos_pixel,int ypos_pixel);
extern void disp_pre_gcode(int xpos_pixel,int ypos_pixel);
extern void preview_gcode_prehandle(char *path);

extern uint8_t have_pre_pic(char *path,uint32_t *print_time);

extern void layer_pic_display(uint8_t *display_buf,int xstart,int ystart,int x_size,int y_size);
extern void layer_pic_clean(int xstart,int ystart,int x_size,int y_size,int color);




#if defined(__cplusplus)
}
#endif


#endif
