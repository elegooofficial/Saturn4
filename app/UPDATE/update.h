#ifndef _update_h
#define _update_h

#include "main.h"

#if defined(__cplusplus)
extern "C" {
#endif


typedef enum{

	check_fpga_file,
	wr_acti_key,
	check_fpga_idcode,
	enabel_program_mode,
	erase_fpga,
	disable_program_mode,
	check_spi_flash_id,
	erase_spi_flash,
	program_spi_flash,
	spi_flash_write_disable,
	verify_spi_flash,
	reboot_new_bit,
	status_err
}_upate_status;

typedef enum {
	READ_4_BIT,
	READ_ALL,
}_fpga_program_t;



typedef struct {
    void (spi_init)(void);
    void (spi_read_write_byte)(uint8_t);
}update_t;


void update_fpga(void);

#if defined(__cplusplus)
  }
#endif

#endif
