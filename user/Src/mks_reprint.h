#ifndef __MKS_REPRINT_H_
#define __MKS_REPRINT_H_

#include "cardreader.h"


#ifdef __cplusplus
 extern "C" {
#endif



#define MIN_FILE_PRINTED	3000


#define MKS_RETROVERSION  -2.0

typedef enum
{
	MKS_RESUME_IDLE	= 0,
	MKS_RESUME_PAUSE,
	MKS_RESUME_PWDWN,
	
} MKS_RESUME_STATE;

typedef enum
{
	MKS_IDLE=0xa6,
	MKS_WORKING,
	MKS_RESUMING,
	MKS_PAUSING,
	MKS_PAUSED,
	MKS_REPRINTING,
	MKS_REPRINTED,
	MKS_STOP,
} MKS_PRINTER_STATE;



typedef struct
{
	char dirname[20];
	char filename[100];



	float mks_pausePrint_z;



	float current_position[4];
	float destination[4];
	MKS_PRINTER_STATE mks_printer_state;	

	uint32_t sdpos;
	uint32_t sdpos_bak;
	uint32_t sdpos_from_epr;



#if 0
	uint16_t target_temperature_0;
	uint16_t target_temperature_1;
#endif	
	uint16_t target_temperature_bed;


	float feedrate_mm_s;
	uint8_t fanSpeeds_0;







	uint16_t sdprinting;

	char command_queue[MAX_CMD_SIZE];
	




	
	MKS_RESUME_STATE resume;

}DATA_REPRINT_ITMES;


extern DATA_REPRINT_ITMES mksReprint;


void mks_G28(char *g_command);
void mks_pausePrint();
void mks_initPrint();
void mks_PrintStatePolling();
void mks_resumePrint();

void mks_ReadFromEpr();
void mks_contiuePrintPause();
void mks_contiuePrintPwdwn();
void mks_contiuePrintDelta();

void mks_rePrintCheck();
void mks_contiuePrint_UI();

void mks_WriteToFile();
bool mks_ReadFromFile();
void mks_clearFile();
void Get_SerialNum(); 
void mks_preExtrude(float e);
void mks_clearDir();


void mks_setPositionZ();

void mks_moveXY(float X,float Y);
void mks_moveZ(float Z);
void mks_saveFileName(char *name);
void mks_getPositionXYZE();

extern void mkstft_ui_load();
extern void mkstft_ui_init();
extern void mks_manual_leveling(int16_t x,int16_t y);

#ifdef __cplusplus
}
#endif

#endif   
