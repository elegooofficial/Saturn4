










#include "main.h"

extern FATFS myFile; 
extern FIL myFileObj;


#define SD_PATH             "2:/"
#define testFileName        "2:/exp_logo_2k.bin"



void BspSdFatfsInit(void);
status_t sdcardWaitCardInsert(void);
void BspSdList(void);

