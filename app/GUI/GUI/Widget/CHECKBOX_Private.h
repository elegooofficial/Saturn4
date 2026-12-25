


















#ifndef CHECKBOX_PRIVATE_H
#define CHECKBOX_PRIVATE_H

#include "WM.h"
#include "WIDGET.h"
#include "CHECKBOX.h"

#if GUI_WINSUPPORT







#ifndef CHECKBOX_BKCOLOR0_DEFAULT
  #define CHECKBOX_BKCOLOR0_DEFAULT 0x808080
#endif

#ifndef CHECKBOX_BKCOLOR1_DEFAULT
  #define CHECKBOX_BKCOLOR1_DEFAULT GUI_WHITE
#endif

#ifndef CHECKBOX_FGCOLOR0_DEFAULT
  #define CHECKBOX_FGCOLOR0_DEFAULT 0x101010
#endif

#ifndef CHECKBOX_FGCOLOR1_DEFAULT
  #define CHECKBOX_FGCOLOR1_DEFAULT GUI_BLACK
#endif







typedef struct {
  const GUI_FONT GUI_UNI_PTR * pFont;
  GUI_COLOR aBkColorBox[2];
  GUI_COLOR BkColor;
  GUI_COLOR TextColor;
  I16 Align;
  U8  Spacing;
  const GUI_BITMAP * apBm[4];
} CHECKBOX_PROPS;

typedef struct {
  WIDGET Widget;
  CHECKBOX_PROPS Props;
  U8 NumStates;
  U8 CurrentState;
  WM_HMEM hpText;
  #if GUI_DEBUG_LEVEL > 1
    int DebugId;
  #endif  
} CHECKBOX_Obj;







#define CHECKBOX_H2P(h) (CHECKBOX_Obj*) GUI_ALLOC_h2p(h)







extern CHECKBOX_PROPS CHECKBOX__DefaultProps;







extern const GUI_BITMAP   CHECKBOX__abmCheck[2];

#endif
#endif
