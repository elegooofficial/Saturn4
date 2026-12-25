






















#ifndef  GUI_X_H
#define  GUI_X_H

#include "GUI.h"

#if defined(__cplusplus)
extern "C" {
#endif



















void GUI_X_Init(void);


void GUI_X_ExecIdle(void);


int  GUI_X_GetTime(void);
void GUI_X_Delay(int Period);


void GUI_X_Unlock(void);
void GUI_X_Lock(void);
U32  GUI_X_GetTaskId(void);
void GUI_X_InitOS(void);


void GUI_X_WaitEvent(void);
void GUI_X_SignalEvent(void);

void GUI_X_Log(const char *s);
void GUI_X_Warn(const char *s);
void GUI_X_ErrorOut(const char *s); 

#if defined(__cplusplus)
  }
#endif
#endif


