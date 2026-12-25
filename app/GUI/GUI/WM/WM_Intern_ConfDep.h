


















#ifndef WM_INTERN_CONFDEP_H
#define WM_INTERN_CONFDEP_H

#include "WM_Intern.h"

#if GUI_WINSUPPORT


#ifdef WM_C
  #define GUI_EXTERN
#else
  #define GUI_EXTERN extern
#endif

GUI_EXTERN WM_HWIN   WM__ahDesktopWin[GUI_NUM_LAYERS];
GUI_EXTERN GUI_COLOR WM__aBkColor[GUI_NUM_LAYERS];

#undef GUI_EXTERN

#endif

#endif


