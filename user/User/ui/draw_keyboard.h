#ifndef _DRAW_KEYBOARD_H_
#define _DRAW_KEYBOARD_H_

#if defined(__cplusplus)
extern "C" {
#endif
extern void draw_keyboard();
extern void Clear_keyboard();

extern float key_set_value;
extern char key_value[16];
extern uint8_t key_value_digits;

typedef struct print_value_change
{
	uint8_t bottomlayer_change_flg;
	uint8_t Exposure_off_change_flg;
	uint8_t bottom_expo_change_flg;
	uint8_t normal_expo_change_flg;
	uint8_t lift_dis_change_flg;
	uint8_t bottom_lift_spe_change_flg;
	uint8_t normal_lift_spe_change_flg;
	uint8_t rectract_spe_change_flg;
}print_value_change_flg;

extern print_value_change_flg para_value_flg;

typedef struct print_value_option
{
    uint32_t BottomLayer;
    float ExposureOff;
    float BottomExposure;
    float NormalExposure;
	float NormalExposure_bak;

	float Lift_hight;
	float BottomLift_speed;
	float NormalLift_speed;
	float rectract_speed;
}value_option;

extern value_option  para_value;
typedef enum
{
    BottomLayer_edit,
    ExpoOff_edit,
    BottomExpo_edit,
    NormalExpo_edit,
    DetectionExpo_edit,

	Clean_edit,

	Lift_hight_edit,
	BottomLift_speed_edit,
	NormalLift_speed_edit,
	rectract_speed_edit	
}para_edit;

extern para_edit text_edit; 


#if defined(__cplusplus)
}
#endif
#endif
