#include "main.h"


#include "Marlin.h"
#include "Marlin_export.h"
#include "mks_test.h"
#include "mks_reprint.h"

#include "cardreader.h"

#include "serial.h"

#include "gui.h"

#include "draw_ui.h"
#include "draw_ready_print.h"
#include "draw_printing.h"
#include "mks_dlp_main.h"
#include "mks_fastio.h"

#include "gpio.h"
#include "opcode.h"

#include "mks_touch_screen.h"
#include "update.h"

void Error_Handler(void);

extern "C" uint16_t DeviceCode;
extern "C" int Anlogic_AjeToVec(const char *aje_file);
extern "C" int Anlogic_AjeRdbkValue(unsigned int *len, char ***val_list);

extern void Anlogic_Calibration(void);

uint32_t logo_tick1, logo_tick2;
uint32_t z_test_tim = 0;
uint8_t z_run_finish = 0;
uint8_t z_run_release_flg = 0;

extern "C" void setTouchBound(int x0, int x1, int y0, int y1);

char *aje_file = "1:/AL_Firmware.aje";
char *aje_file_cur = "1:/AL_FIRMWARE.CUR";

extern "C" FIL g_aje_file;


unsigned int val_len = 0;
char **val_list = NULL;

#if 1

#define DWT_CR *(uint32_t *)0xE0001000
#define DWT_CYCCNT *(uint32_t *)0xE0001004
#define DEM_CR *(uint32_t *)0xE000EDFC


#define DEM_CR_TRCENA (1 << 24)
#define DWT_CR_CYCCNTENA (1 << 0)


void DWT_init(void)
{
	DEM_CR |= (uint32_t)DEM_CR_TRCENA;
	DWT_CYCCNT = (uint32_t)0u;
	DWT_CR |= (uint32_t)DWT_CR_CYCCNTENA;
}

uint32_t DWT_TS_GET(void)
{
	return ((uint32_t)DWT_CYCCNT);
}

#endif


#define SLICE_ID_SAVED 0xAA
#define SLICE_ID_FILE_PATH "1:/slice_id.csv"


char *slice_file = SLICE_ID_FILE_PATH;
uint8_t slice_id_buf[20] = {0};
uint8_t slice_id_buf_com[20] = {0};

uint8_t slice_id_had_save_flg = 0x00;
uint8_t id_file_offset_buf[12] = {0};
uint8_t id_file_offset_buf_bak[12] = {0};
uint32_t id_file_offset;
id_state id_statue;
extern uint32_t total_num;

id_state get_slicer_software_id()
{
#if 1
	char re;
	UINT read, write;
	FIL fp_file;
	uint8_t i_ofs = 0, j_ofs = 0;
	uint8_t id_strlen = 0;

	if (gCfgItems.change_id_flg != 0)
	{
		slice_id_had_save_flg = 0;
		AT24CXX_Write(EPR_SLICE_ID_SAVE_FLAG, &slice_id_had_save_flg, 1);
	}

	AT24CXX_Read((uint16_t)EPR_SLICE_ID_SAVE_FLAG, &slice_id_had_save_flg, 1);
	if (slice_id_had_save_flg != SLICE_ID_SAVED)
	{
		re = f_open(&fp_file, slice_file, FA_OPEN_EXISTING | FA_READ | FA_WRITE);
		if (re == FR_OK)
		{
			f_read(&fp_file, &slice_id_buf[0], 12, &read);
			i_ofs = 0;

			if (slice_id_buf[0] == 'S')
			{
				i_ofs = 1;
				while (slice_id_buf[i_ofs] == '0')
				{
					i_ofs++;
					if (i_ofs > 8)
					{
						memset((char *)slice_id_buf, 0, sizeof(slice_id_buf));
						f_close(&fp_file);
						return SLICE_ID_OFFSET_ERROR;
					}
				}
			}
			else
			{
				memset((char *)slice_id_buf, 0, sizeof(slice_id_buf));
				f_close(&fp_file);
				return SLICE_ID_OFFSET_ERROR;
			}

			j_ofs = 0;
			while ((slice_id_buf[i_ofs] != '\r') && (slice_id_buf[i_ofs] != '\n') && i_ofs < 12)
			{
				id_file_offset_buf[j_ofs] = slice_id_buf[i_ofs];
				i_ofs++;
				j_ofs++;
			}
			id_file_offset_buf[j_ofs] = 0;
			id_file_offset = atoi((char *)id_file_offset_buf);
			if (id_file_offset >= f_size(&fp_file))
			{
				memset((char *)slice_id_buf, 0, sizeof(slice_id_buf));
				f_close(&fp_file);
				return SLICE_ID_OVER;
			}
			f_lseek(&fp_file, id_file_offset);
			f_read(&fp_file, &slice_id_buf[0], 12, &read);
			slice_id_buf[10] = 0;
			slice_id_buf[11] = 0;

			AT24CXX_Write(EPR_SLICE_ID, slice_id_buf, 10);
			memcpy(slice_id_buf_com, slice_id_buf, 10);

			slice_id_had_save_flg = 0xaa;
			AT24CXX_Write(EPR_SLICE_ID_SAVE_FLAG, &slice_id_had_save_flg, 1);

			id_file_offset = f_tell(&fp_file);
			sprintf((char *)&id_file_offset_buf[0], "%d", id_file_offset);
			id_strlen = strlen((char *)&id_file_offset_buf[0]);
			if (id_strlen <= 10)
			{
				id_file_offset_buf_bak[0] = 'S';
				for (uint8_t ix = 1; ix < (10 - id_strlen); ix++)
				{
					id_file_offset_buf_bak[ix] = '0';
				}
				strcat((char *)id_file_offset_buf_bak, (char *)id_file_offset_buf);
			}
			id_file_offset_buf_bak[10] = '\r';
			id_file_offset_buf_bak[11] = '\n';
			f_lseek(&fp_file, 0);
			f_write(&fp_file, &id_file_offset_buf_bak[0], 12, &write);

			f_close(&fp_file);



			slice_id_had_save_flg = 0x00;
			memset(slice_id_buf, 0, sizeof(slice_id_buf));

			AT24CXX_Read((uint16_t)EPR_SLICE_ID_SAVE_FLAG, &slice_id_had_save_flg, 1);
			AT24CXX_Read(EPR_SLICE_ID, slice_id_buf, 10);

			if (slice_id_had_save_flg != SLICE_ID_SAVED)
			{

				return SLICE_ID_FAIL;
			}

			if (strcmp((char *)slice_id_buf, (char *)slice_id_buf_com))
			{

				return SLICE_ID_FAIL;
			}

			return SLICE_ID_READ_SUCCEED;
		}
		else
		{
			return SLICE_ID_FILE_OPEN_FAIL;
		}
	}
	else
	{
		AT24CXX_Read(EPR_SLICE_ID, slice_id_buf, 10);
		return SLICE_ID_HAD_WRITE;
	}
#endif
}


#if defined(def_mipi_101_12k)
void update_fpga()
{
#if 0
	FIL *fil;
	uint8_t rc_buf[4+256]={0};
	uint8_t tx_buf_tmp[4+256]={0xaa};
	uint32_t idcode_temp=0;
	UINT * br;
	uint16_t page_cnt=0;
	uint32_t page_offset=0;
	
	while(1)
	{
		switch(upadte_sta)
		{

			

		case check_fpga_file:
			if(f_open(fil, bit_file, FA_READ)==FR_OK)
			{
				upadte_sta = wr_acti_key;
			}
			else
			{
				return;
			}
			break;
		case wr_acti_key:
			PROGRAMN_OP = 0;
			HAL_Delay(10);
			JTAG_TMS_OP = 0;
			SPI3_ReadWriteNByte(act_key,rc_buf,4);
			JTAG_TMS_OP = 1;
			PROGRAMN_OP = 1;
			HAL_Delay(10);

			upadte_sta = check_fpga_idcode;
			
			break;
		case check_fpga_idcode:
			JTAG_TMS_OP = 0;
			SPI3_ReadWriteNByte(check_idcode_cmd,rc_buf,4);
			idcode_temp = rc_buf[0]<<24|rc_buf[1]<<16|rc_buf[2]<<8|rc_buf[3];
			JTAG_TMS_OP = 1;
			HAL_Delay(1);
			if(idcode_temp == LATTIC_IDCODE)
			{
				upadte_sta = enabel_program_mode;
			}
			else
			{
				upadte_sta = status_err;
			}
			
			break;
		case enabel_program_mode:
			JTAG_TMS_OP = 0;
			SPI3_ReadWriteNByte(enable_program_mode_cmd,rc_buf,4);
			JTAG_TMS_OP = 1;
			HAL_Delay(1);
			upadte_sta = erase_fpga;
			break;
		case erase_fpga:
			JTAG_TMS_OP = 0;
			SPI3_ReadWriteNByte(erase_fpga_cmd,rc_buf,4);
			JTAG_TMS_OP = 1;
			HAL_Delay(2000);
			upadte_sta = disable_program_mode;
			break;
		case disable_program_mode:
			JTAG_TMS_OP = 0;
			SPI3_ReadWriteNByte(disable_program_mode_cmd,rc_buf,4);
			JTAG_TMS_OP = 1;
			HAL_Delay(1000);
			upadte_sta = check_spi_flash_id;			
			break;
		case check_spi_flash_id:
			JTAG_TMS_OP = 0;
			SPI3_ReadWriteNByte(check_spi_flash_id_cmd1,rc_buf,4);
			SPI3_ReadWriteNByte(check_spi_flash_id_cmd2,rc_buf,4);
			SPI3_ReadWriteNByte(tx_buf_tmp,rc_buf,1);
			JTAG_TMS_OP = 1;	
			HAL_Delay(1);
			upadte_sta = erase_spi_flash;
			break;
		case erase_spi_flash:
			spi_flash_write_enable();
			
			for(int16_t i=0;i<256;i++)
			{
				JTAG_TMS_OP = 0;
				SPI3_ReadWriteNByte(erase_spi_flash_cmd,rc_buf,4);			
				tx_buf_tmp[0] = 0xD8;
				tx_buf_tmp[1] = i;
				tx_buf_tmp[2] = 0x00;
				tx_buf_tmp[3] = 0x00;
				SPI3_ReadWriteNByte(tx_buf_tmp,rc_buf,4);
				JTAG_TMS_OP = 1;
				read_spi_flash_status_wait();
			}
			
			upadte_sta = program_spi_flash;
			
			break;
		case program_spi_flash:
			spi_flash_write_enable();
			if(f_size(fil)%256==0)
			{
				page_cnt = f_size(fil)/256;
			}
			else
			{
				page_cnt = f_size(fil)/256+1;
			}
			for(int16_t j=0;j<page_cnt;j++)
			{
				page_offset = j*256;
				JTAG_TMS_OP = 0;
				SPI3_ReadWriteNByte(write_spi_flash_cmd,rc_buf,4);	
				tx_buf_tmp[0] = 0x02;
				tx_buf_tmp[1] = (page_offset&0x00ff0000)>>16;
				tx_buf_tmp[2] = (page_offset&0x0000ff00)>>8;
				tx_buf_tmp[3] = (page_offset&0x000000ff)>>0;
				if(f_read(fil, &tx_buf_tmp[4],256,br)!=FR_OK)
				{
					upadte_sta = status_err;
					break;
				}
				else
				{
					SPI3_ReadWriteNByte(tx_buf_tmp,rc_buf,4+(*br));	
					JTAG_TMS_OP = 1;
					read_spi_flash_status_wait();
				}
				if(*br<256)
				{
					upadte_sta = reboot_new_bit;
					break;
				}
				
			}
			break;
		case spi_flash_write_disable:
			
			break;
		case verify_spi_flash:
			
			break;
		case reboot_new_bit:
			PROGRAMN_OP = 0;
			HAL_Delay(1);
			PROGRAMN_OP = 1;
			break;
		case status_err:
			JTAG_TMS_OP = 1;
			PROGRAMN_OP = 1;
			f_close(fil);
			return;
			break;
		}
	}
#endif
}

#else


void Anlogic_ReportError(int rtn_val)
{
	switch (rtn_val)
	{
	case AJE_FILE_OPEN_FAIL:
		SERIAL_PROTOCOLLNPGM("Error: can not open the file\n");
		break;
	case AJE_INVALID_COMMAND:
		SERIAL_PROTOCOLLNPGM("Error: invalid command appear\n");
		break;
	case AJE_INVALID_VALUE:
		SERIAL_PROTOCOLLNPGM("Error: invalid data appear\n");
		break;
	case AJE_INVALID_TAP_STATE:
		SERIAL_PROTOCOLLNPGM("Error: invalid tap state appear\n");
		break;
	case AJE_CHIP_VALIDATION_FAIL:
		SERIAL_PROTOCOLLNPGM("Error: chip validation failed, please check the connnection\n");
		break;
	case AJE_TRANSFER_FAIL:
		SERIAL_PROTOCOLLNPGM("Error: data tranfer failed\n");
		break;
	case AJE_VERIFY_FAIL:
		SERIAL_PROTOCOLLNPGM("Error: data verify failed\n");
		break;
	default:
		SERIAL_PROTOCOLLNPGM("Unknown Error\n");
		break;
	}
}

void Anlogic_PrintRdbkValue(void)
{
	unsigned int id = 0;
	if (val_len == 0 || val_list == NULL)
	{
		return;
	}

	SERIAL_PROTOCOLLNPGM("RECEIVED TDO \n");
	for (; id < val_len; ++id)
	{


	}
	SERIAL_PROTOCOLLNPGM("\n");
}

int update_AJE()
{
	int rtn_code;

	if (f_open(&g_aje_file, aje_file, FA_READ) != FR_OK)
		return;
	f_close(&g_aje_file);

	SERIAL_PROTOCOLLNPGM("<!Init UIO\n");
	Cfg_UIO();

	SERIAL_PROTOCOLLNPGM("<!Anlogic_Calibration()\n");
	Anlogic_Calibration();



	SERIAL_PROTOCOLLNPGM("<!Anlogic_AjeToVec()\n");
	rtn_code = Anlogic_AjeToVec(aje_file);
	if (rtn_code != AJE_OK)
	{
		Anlogic_ReportError(rtn_code);
		f_close(&g_aje_file);
	}
	else
	{

		Anlogic_AjeRdbkValue(&val_len, &val_list);


		Anlogic_PrintRdbkValue();

		SERIAL_PROTOCOLLNPGM("<!FPGA exit \n");
 
		f_unlink(aje_file_cur);
		f_rename(aje_file, aje_file_cur);
		GUI_DispStringAt((char *)"update FPGA firmware ok!", 180, 240);
	}

	return rtn_code;
}
#endif

int main(void)
{
	volatile uint32_t ix = 0;


	BOARD_ConfigMPU();
	BOARD_InitPins();
	BOARD_BootClockRUN();
	BOARD_InitDebugConsole();

	BspSystickInit();
	if (!BspDwtInit())
	{
	}

	BspUartInit();

	RT_GPIO_Init();

#if TOUCH_USE_CAP
	axst_touch_init();
	axst_touch_read();
#else
	XPT2046_Init(&dev_touch, false);
#endif
	BspAdcInit();

	BspGpioSet(CPLD_MIPI_EN_1V8_GPIO_Port, CPLD_MIPI_EN_1V8_Pin, 1);
	BspFpgaSpiInitAll();
	BspLpSpieDmaInit();
	FPGA_LpspiDmaEnable();

	BspLedInit();

	CS1237_GPIO_Init();

	lcd_io_init();

	AT24CXX_Init();

	VUSB_ENA_OP(1);

	GUI_Init();

	DRAW_LOGO();
	Lcd_Light_ON;

	logo_tick1 = getTick();
	gui_view_init();


	BspGptInit(GPT1, 12, kGPT_OutputCompare_Channel1, 2000);
	BspGptEnableIRQ(GPT1_IRQn);
	BspGptInit(GPT2, 12, kGPT_OutputCompare_Channel1, 2000);
	BspGptEnableIRQ(GPT2_IRQn);

	mkstft_ui_init();

	USB_HostApplicationInit();

#if 1

	if (Appli_state == APPLICATION_START)
	{
		for (ix = 0; ix < 5000000; ix++)
		{
			USB_HostTaskFn(g_HostHandle);
			USB_HostMsdTask(&g_MsdFatfsInstance);
			if (Appli_state == APPLICATION_READY)
			{
				break;
			}
		}
	}

#endif

	id_statue = get_slicer_software_id();



	if (mksTmp.cfg_hardware_test_enable)
	{
		draw_Hardwaretest();
	}

	GUI_SetFont(&FONT_TITLE);



	SERIAL_PROTOCOLLNPGM("begin Fpga check\n");





	update_fpga();

	setup();

	CS1237_Init();





	mksdlp.dlp_start();
#if TEST_DEGUG
	mksdlp.ExposureTest();
#endif

	disp_language_init();

	GUI_UC_SetEncodeUTF8();

	setTouchBound(gCfgItems.touch_adj_xMin, gCfgItems.touch_adj_xMax, gCfgItems.touch_adj_yMax, gCfgItems.touch_adj_yMin);

	mks_initPrint();



	mks_rePrintCheck();


	if ((gCfgItems.z_test_distance != 0) && (gCfgItems.z_test_speed != 0) && (gCfgItems.z_test_time != 0))
	{
		GUI_SetBkColor(0x242624);
		GUI_SetColor(gCfgItems.text_color);
		GUI_Clear();
		GUI_DispStringAt(" Z_axis test", 0, 20);
		sprintf((char *)bmp_public_buf, " move distance: %d mm;\n move speed: %dmm/min;\n move time: %d min", gCfgItems.z_test_distance, gCfgItems.z_test_speed, gCfgItems.z_test_time);
		GUI_DispStringAt((char *)bmp_public_buf, 0, 60);
		enqueue_and_echo_commands_P(PSTR("G28 Z0"));
		logo_tick1 = getTick();
	}



	while (1)
	{
		if (mksTmp.cfg_hardware_test_enable == 1)
		{
			mksHardwareTest();
			mksdlp.Set_ExposureTest_time(60000);
			mksdlp.ExposureTest();
		}

		if ((gCfgItems.z_test_distance != 0) && (gCfgItems.z_test_speed != 0) && (gCfgItems.z_test_time != 0) )
		{
			if((gCfgItems.z_test_time * 60 - z_test_tim) > 0)
			{
				if (axis_unhomed_error() != true)
				{
					do_blocking_move_to_z(0, gCfgItems.z_test_speed / 60.0);
					do_blocking_move_to_z(gCfgItems.z_test_distance, gCfgItems.z_test_speed / 60.0);
				}
			}
			else
			{
				quickstop_stepper();
			}
		}
		loop();
		card.udiskState_Polling();
	}

}

volatile unsigned long BeeperFreq = 0;
volatile unsigned char BeeperCnt = 0;
volatile unsigned char mksBpAlrmEn = 0;

static uint8_t beeper_cnt;
static uint8_t check_beeper_cnt;

extern uint8_t from_flash_pic;
__IO uint32_t delaycnt = 0;
__IO uint8_t beeper_flg = 0;

uint8_t beep_pwdet = 0;
uint8_t beep_mtdet1 = 0;
uint8_t beep_mtdet2 = 0;


void Error_Handler(void)
{
	while (1)
	{
	}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{




}
#endif


