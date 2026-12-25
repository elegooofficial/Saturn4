



















#if GUI_WINSUPPORT

#include "WIDGET.h"








#define EDIT_REALLOC_SIZE  16








typedef struct EDIT_Obj_struct EDIT_Obj;

typedef struct {
  int                          Align;
  int                          Border;
  const GUI_FONT GUI_UNI_PTR * pFont;
  GUI_COLOR                    aTextColor[2];
  GUI_COLOR                    aBkColor[2];
} EDIT_PROPS;

struct EDIT_Obj_struct {
  WIDGET Widget;
  WM_HMEM hpText;
  I16 MaxLen;
  U16 BufferSize;
  I32 Min, Max;
  U8 NumDecs;
  U32 CurrentValue;
  int CursorPos;
  unsigned SelSize;
  U8 EditMode;
  U8 XSizeCursor;
  U8 Flags;
  tEDIT_AddKeyEx     * pfAddKeyEx;
  tEDIT_UpdateBuffer * pfUpdateBuffer;
  EDIT_PROPS Props;
  #if GUI_DEBUG_LEVEL >= GUI_DEBUG_LEVEL_CHECK_ALL
    int DebugId;
  #endif
  int CurrsorShow;
};

#if GUI_DEBUG_LEVEL >= GUI_DEBUG_LEVEL_CHECK_ALL
  EDIT_Obj* EDIT_h2p(EDIT_Handle h);
  #define EDIT_H2P(h) EDIT_h2p(h)
#else
  #define EDIT_H2P(h) ((EDIT_Obj*)GUI_ALLOC_h2p(h))
#endif








extern EDIT_PROPS EDIT__DefaultProps;








void EDIT__SetCursorPos   (EDIT_Obj* pObj, int CursorPos);
U16  EDIT__GetCurrentChar (EDIT_Obj* pObj);

#endif
