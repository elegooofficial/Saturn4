#ifndef _DRAW_WIFI_KEYBOARD_H_
#define _DRAW_WIFI_KEYBOARD_H_


#if defined(__cplusplus)
extern "C" {
#endif

void draw_Keyboard();
void Clear_Keyboard();
void update_keyboard_disp(void);
void update_password_disp(void);
void update_join_state_disp(void);


typedef enum
{
	UPPER_CASE_LETTER,
	LOWER_CASE_LETTER,
	DIGITLA,
	SYMBOL
}KEYBOARD_STYPE;
extern KEYBOARD_STYPE keyboard_stype;


#define  NUMBER_OF_PASSWORD 16
typedef struct
{
	uint8_t cnt;
	uint8_t password_value[NUMBER_OF_PASSWORD+2];
	uint8_t password_disp[NUMBER_OF_PASSWORD+2];
	uint8_t timer;
	uint32_t timer_count;
}KEY_VALUE_CALC;
extern KEY_VALUE_CALC key_value_calc;

#define TIMER_START 1
#define TIMER_STOP 0

#define NUMBER_OF_DIGITS 20

#define TEXT_PIONT_BOLD '`'

#define BUTTON_PRESS_BK_COLOR  0x00e0e1
#define BUTTON_PRESS_TEXT_COLOR  0x000000

















#if defined(__cplusplus)
}
#endif


#endif





