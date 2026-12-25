














#include "GUI.h"










#define HAVE_UNSIGNED_CHAR






#ifdef CHAR_IS_UNSIGNED
  #undef CHAR_IS_UNSIGNED
#endif
#define HAVE_STDDEF_H
#define HAVE_STDLIB_H
#ifdef NEED_BSD_STRINGS
  #undef NEED_BSD_STRINGS
#endif





#ifdef NEED_SYS_TYPES_H
  #undef NEED_SYS_TYPES_H
#endif







#ifdef NEED_SYS_TYPES_H
  #undef NEED_FAR_POINTERS
#endif









#ifdef INCOMPLETE_TYPES_BROKEN
  #undef INCOMPLETE_TYPES_BROKEN
#endif









#ifdef JPEG_INTERNALS





#ifdef RIGHT_SHIFT_IS_UNSIGNED
  #undef RIGHT_SHIFT_IS_UNSIGNED
#endif


#endif

#ifndef GUI_USE_PARA
  #define GUI_USE_PARA(x)
#endif




