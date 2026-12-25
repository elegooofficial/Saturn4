#ifndef _DRAW_PRINT_FILE_H_
#define _DRAW_PRINT_FILE_H_

typedef struct 
{
	int cur_page_first_offset;
	int cur_page_last_offset;
	int curPage;
} DIR_OFFSET;

#if defined(__cplusplus)
extern "C" {
#endif
#include "type_define.h"

extern void draw_print_file(uint8_t usb_ok);
extern void search_files();
extern void disp_udisk_files(int seq);
extern void Clear_print_file();

#if defined(__cplusplus)
}
#endif

#endif

