#include "Marlin.h"
#include "MarlinConfig.h"
#include "mks_cfg.h"
#include "mks_reprint.h"
#include "usb_host.h"

#include "draw_ui.h"

#if ENABLED(SDSUPPORT)

#include "cardreader.h"

CardReader::CardReader() {
    sdmode = 0;			
	sdprinting = false;
	cardOK = false;	
	usbOK = false;
    savetosd = false;
	udisk_start_tick = 0;
}

void CardReader::automount()	{}
void CardReader::checkautostart(bool force)
{
#if 0
  if(usbOK == false)
  {
    if (SD_DET_IP != SD_DETECT_INVERTED)    
    {
        if(cardOK || sdprinting)
        {
			SERIAL_ECHO_START();
			SERIAL_ECHOLNPGM("SD card removed");

            FATFS_UnLinkDriver(SD_Path); 
            unmount();
        }
    }
    else
    {
        if(!cardOK)
        {
			SERIAL_ECHO_START();
			SERIAL_ECHOLNPGM("SD card inserted");

            FATFS_LinkDriver(&SD_Driver, SD_Path);
            initsd();
        }
    }
  }

  if (SD_DET_IP != SD_DETECT_INVERTED)
  {
    if((usbOK == false)&& (Appli_state == APPLICATION_READY))
    {
		SERIAL_ECHO_START();
		SERIAL_ECHOLNPGM("USB inserted");

        FATFS_LinkDriver(&USBH_Driver, USBH_Path);

        f_mount(&fs, (TCHAR const*)USBH_Path, 0);
		usbOK = true;
        Appli_state = APPLICATION_IDLE;

    }
  } 

  if((Appli_state == APPLICATION_DISCONNECT) &&(usbOK == true))
  {
    sdprinting = false;
	usbOK = false;
	SERIAL_ECHO_START();
	SERIAL_ECHOLNPGM("USB removed");

    FATFS_UnLinkDriver(USBH_Path);
  }
#endif
}

#if 0
void CardReader::checkFilesys(unsigned char filesys)
{

	switch(filesys)
	{
	case FILE_SYS_SD:
	  {
	      if (SD_DET_IP != SD_DETECT_INVERTED)    
	      {
	        if(cardOK || sdprinting)
	        {
				SERIAL_ECHO_START();
				SERIAL_ECHOLNPGM("SD card removed");

	            FATFS_UnLinkDriver(SD_Path); 
	            unmount();
	        }
	      }
	      else
	      {
	        if(!cardOK)
	        {
				SERIAL_ECHO_START();
				SERIAL_ECHOLNPGM("Select SD file system");
	            FATFS_LinkDriver_sd(&SD_Driver, SD_Path);
	            initsd();
				usbOK = false;
	        }
	      }
	  }
	 break;
	 case FILE_SYS_USB:
		  {
		    if((usbOK == false)&& (Appli_state == APPLICATION_READY))
		    {
				SERIAL_ECHO_START();
				SERIAL_ECHOLNPGM("Select USB file system");
		        FATFS_LinkDriver_usb(&USBH_Driver, USBH_Path);

		        f_mount(&fs, (TCHAR const*)USBH_Path, 0);
				usbOK = true;
				cardOK = false;
		        Appli_state = APPLICATION_IDLE;

		    }
		  } 
	  	  if((Appli_state == APPLICATION_DISCONNECT) &&(usbOK == true))
		  {
		    sdprinting = false;
			usbOK = false;
			SERIAL_ECHO_START();
			SERIAL_ECHOLNPGM("USB removed");

		    FATFS_UnLinkDriver(USBH_Path);
		  }
	  break;
	  default:break;
	}
}
#else
void CardReader::udiskReset()
{
#if 1
	card.usbOK = false;
#if 1
	VUSB_ENA_OP(0);
	HAL_Delay(500);
	VUSB_ENA_OP(1);
	USB_HostApplicationInit();
	HAL_Delay(500);	
#else
	MX_USB_HOST_Init();
	HAL_Delay(200);
#endif

#if 0
for(int i=0;i<5000;i++)
	{
	MX_USB_HOST_Process();
	card.checkFilesys(FILE_SYS_USB);
	if(card.usbOK) 
		break;
	HAL_Delay(1);
	}
if(card.usbOK)
	{
	card.initusb();
	}
#endif
	cli();
	udisk_start_tick = 0;
	sei();

#endif	
}

extern uint8_t usb_test_flg;
extern uint8_t usb_error_flg;

void CardReader::udiskState_Polling()
{
	#if 0
	if((udisk_start_tick > 3000)||(usb_test_flg==1))
	{
		usb_test_flg = 0;
		cli();
		udisk_start_tick = 0;
		sei();
		udiskReset();
	}
	#else
	if(usb_error_flg == 1)
	{
		clear_cur_ui();
		draw_dialog(DIALOG_TYPE_USB_ERROR);

		usb_error_flg = 0;
		VUSB_ENA_OP(0);
		HAL_Delay(100);
		VUSB_ENA_OP(1);
		for(int i=10000; i>0; i--) 
		{
			USB_HostTaskFn(g_HostHandle);
			USB_HostMsdTask(&g_MsdFatfsInstance);
		}

		f_mount(&fs, (TCHAR const*)USBH_Path, 0);

	}
	#endif
  mksdlp.Printing_Check_Udisk_Disconnect();
}

void CardReader::checkFilesys(unsigned char filesys)
{
#if 0

	if(usbOK == false)
	{
		f_mount(&fs, (TCHAR const*)USBH_Path, 0);
		usbOK = true;		
	}

#else
	if((usbOK == false)&& (Appli_state == APPLICATION_READY))
	{

			f_mount(&fs, (TCHAR const*)USBH_Path, 0);
			usbOK = true;
			cardOK = false;
			Appli_state = APPLICATION_IDLE;
			card.udisk_start_tick = 0;

			if(disp_state==PRINT_FILE_UI)
			{
				clear_cur_ui();
				draw_print_file(1);
			}			

	}
	if((Appli_state == APPLICATION_DISCONNECT) &&(usbOK == true))
	{
			usbOK = false;

			card.udisk_start_tick = 0;

			if(disp_state == PRINT_FILE_UI || disp_state == PREVIEW_UI)
			{
				clear_cur_ui();
        draw_dialog(DIALOG_TYPE_UNPLUG_UDISK);
			}

	}
#endif

#if 0	
	if(usbOK == false && Appli_state == APPLICATION_START && _dwTickCount>10000)	
		{
				for(int i=0;i<5000;i++)
				{
				MX_USB_HOST_Process();
				if(Appli_state == APPLICATION_READY)
					break;
				HAL_Delay(1);
				}

				if(Appli_state == APPLICATION_START)
					udiskReset();

		}
#endif	
}

#endif
#if 0
char *createFilename(char *buffer, const dir_t &p) {
  char *pos = buffer;
  for (uint8_t i = 0; i < 11; i++) {
    if (p.name[i] == ' ') continue;
    if (i == 8) *pos++ = '.';
    *pos++ = p.name[i];
  }
  *pos++ = 0;
  return buffer;
}

uint16_t nrFile_index;

void CardReader::lsDive(const char *prepend, SdFile parent, const char * const match ) {
  dir_t p;
  uint8_t cnt = 0;

  while (parent.readDir(p, longFilename) > 0) {

    if (DIR_IS_SUBDIR(&p) && lsAction != LS_Count && lsAction != LS_GetFilename) {

      char lfilename[FILENAME_LENGTH];
      createFilename(lfilename, p);

      bool prepend_is_empty = (prepend[0] == '\0');
      int len = (prepend_is_empty ? 1 : strlen(prepend)) + strlen(lfilename) + 1 + 1;
      char path[len];

      strcpy(path, prepend_is_empty ? "/" : prepend);
      strcat(path, lfilename);
      strcat(path, "/");

      SdFile dir;
      if (!dir.open(parent, lfilename, O_READ)) {
        if (lsAction == LS_SerialPrint) {
          SERIAL_ECHO_START();
          SERIAL_ECHOPGM(MSG_SD_CANT_OPEN_SUBDIR);
          SERIAL_ECHOLN(lfilename);
        }
      }
      lsDive(path, dir);
    }
    else {
      uint8_t pn0 = p.name[0];
      if (pn0 == DIR_NAME_FREE) break;
      if (pn0 == DIR_NAME_DELETED || pn0 == '.') continue;
      if (longFilename[0] == '.') continue;

      if (!DIR_IS_FILE_OR_SUBDIR(&p) || (p.attributes & DIR_ATT_HIDDEN)) continue;

      filenameIsDir = DIR_IS_SUBDIR(&p);

      if (!filenameIsDir && (p.name[8] != 'G' || p.name[9] == '~')) continue;

      switch (lsAction) {
        case LS_Count:
          nrFiles++;
          break;

        case LS_SerialPrint:
          createFilename(filename, p);
          SERIAL_PROTOCOL(prepend);
          SERIAL_PROTOCOL(filename);
          SERIAL_PROTOCOLCHAR(' ');
          SERIAL_PROTOCOLLN(p.fileSize);
          break;

        case LS_GetFilename:
          createFilename(filename, p);
          if (match != NULL) {
            if (strcasecmp(match, filename) == 0) return;
          }
          else if (cnt == nrFile_index) return;
          cnt++;
          break;
      }

    }
  }
}

void CardReader::ls() {
  lsAction = LS_SerialPrint;
  root.rewind();
  lsDive("", root);
}

#if ENABLED(LONG_FILENAME_HOST_SUPPORT)

  void CardReader::printLongPath(char *path) {
    lsAction = LS_GetFilename;

    int i, pathLen = strlen(path);

    for (i = 0; i < pathLen; i++) if (path[i] == '/') path[i] = '\0';

    SdFile diveDir = root;
    for (i = 0; i < pathLen;) {

      if (path[i] == '\0') i++;

      char *segment = &path[i];

      if (!*segment) break;

      while (path[++i]) { }

      diveDir.rewind();
      lsDive("", diveDir, segment);

      SERIAL_PROTOCOLCHAR('/');
      SERIAL_PROTOCOL(longFilename[0] ? longFilename : "???");

      if (!filenameIsDir) break;

      SdFile dir;
      if (!dir.open(diveDir, segment, O_READ)) {
        SERIAL_EOL();
        SERIAL_ECHO_START();
        SERIAL_ECHOPGM(MSG_SD_CANT_OPEN_SUBDIR);
        SERIAL_ECHO(segment);
        break;
      }

      diveDir.close();
      diveDir = dir;

    }

    SERIAL_EOL();
  }

#endif

void CardReader::setroot() {
  workDir = root;
  curDir = &workDir;
  #if ENABLED(SDCARD_SORT_ALPHA)
    presort();
  #endif
}

#endif
void CardReader::initsd()
{
#if 0
	FRESULT mksMountState = FR_DISK_ERR;
	cardOK = false;

	if( SD_DET_IP != SD_DETECT_INVERTED)
		return;

	if(f_mount(&fs, (TCHAR const*)SD_Path, 0) != FR_OK)	
	{
		SERIAL_ECHO_START();
		SERIAL_ECHOLNPGM(MSG_SD_INIT_FAIL);
	}
	else
	{
		SERIAL_ECHO_START();
		SERIAL_ECHOLNPGM(MSG_SD_CARD_OK);
		cardOK = true;
	}
#endif
}
#if 1

void CardReader::initusb()
{
#if 1
	FRESULT mksMountState = FR_DISK_ERR;
	usbOK = false;

	if(f_mount(&fs, (TCHAR const*)USBH_Path, 0) != FR_OK)	
	{
		SERIAL_ECHO_START();
		SERIAL_ECHOLNPGM("USB init fail");
	}
	else
	{
		SERIAL_ECHO_START();
		SERIAL_ECHOLNPGM("USB OK");
		usbOK = true;
	}
#endif
}
#endif
void CardReader::mount()
{
    sdmode = false;	sdprinting = false;
    initsd();
}

void CardReader::unmount()
{
    sdmode = false;		sdprinting = false;
	cardOK = false;
    savetosd = false;	
 #if 0
#if UI_DISPLAY_TYPE!=0 && SDSUPPORT
    uid.cwd[0]='/';
    uid.cwd[1]=0;
    uid.folderLevel=0;
#endif
#endif
}

void CardReader::release() {
    sdmode = false;		
	sdprinting = false;	
	cardOK = false;
    savetosd = false;	

}
#if 0
void CardReader::openAndPrintFile(const char *name) {
  char cmd[4 + strlen(name) + 1];
  sprintf_P(cmd, PSTR("M23 %s"), name);
  for (char *c = &cmd[4]; *c; c++) *c = tolower(*c);
  enqueue_and_echo_command(cmd);
  enqueue_and_echo_commands_P(PSTR("M24"));
}
#endif

void CardReader::startPrint()
{
    if(!cardOK) return;
    sdmode = true;	
	sdprinting = true;
}

volatile int textt;
void CardReader::startFileprint() {
  if (cardOK || usbOK) {
    sdprinting = true; sdmode = true;
    #if ENABLED(SDCARD_SORT_ALPHA)
      flush_presort();
    #endif

	mksReprint.mks_printer_state = MKS_WORKING;
    {
	    epr_write_data(EPR_SAV_FLAG, (uint8_t *)&mksReprint.mks_printer_state,sizeof(mksReprint.mks_printer_state));
     }
    epr_read_data(EPR_SAV_FLAG, (uint8_t *)&textt,sizeof(mksReprint.mks_printer_state));
  }
}

void CardReader::pausePrint(bool intern)
{
    if(!card.cardOK) return;
    sdmode = 2;

}
void CardReader::pauseSDPrint()
{
  if(sdprinting)
  {
    sdprinting = false;	sdmode = 2;
  }
}

void CardReader::continuePrint(bool intern)
{
    if(!card.cardOK) return;
#if 0
    if(intern) {
        Printer::GoToMemoryPosition(true, true, false, false, Printer::maxFeedrate[X_AXIS]);
        Printer::GoToMemoryPosition(false, false, true, false, Printer::maxFeedrate[Z_AXIS] / 2.0f);
        Printer::GoToMemoryPosition(false, false, false, true, Printer::maxFeedrate[E_AXIS] / 2.0f);
    }
    sdmode = 1;
    FALA_5V_CTRL = FALA_ON;
#endif    
}
void CardReader::stopSDPrint() {
  sdprinting = false;
  if (isFileOpen()) closefile();
}
void CardReader::stopPrint()
{
    if(!card.cardOK) return;
    sdmode = 0;	sdprinting = false;	
}

void CardReader::operatePrint()
{

}
char *CardReader::createFilename(char *buffer,const dir_t &p)
{
    char *pos = buffer,*src = (char*)p.name;
    for (uint8_t i = 0; i < 11; i++,src++)
    {
        if (*src == ' ') continue;
        if (i == 8)
            *pos++ = '.';
        *pos++ = *src;
    }
    *pos = 0;
    return pos;
}
bool CardReader::showFilename(const uint8_t *name)
{
    if (*name == DIR_NAME_DELETED || *name == '.') return false;
    return true;
}

int8_t RFstricmp(const char* s1, const char* s2)
{
    while(*s1 && (tolower(*s1) == tolower(*s2)))
        s1++,s2++;
    return (const uint8_t)tolower(*s1)-(const uint8_t)tolower(*s2);
}

int8_t RFstrnicmp(const char* s1, const char* s2, size_t n)
{
    while(n--)
    {
        if(tolower(*s1)!=tolower(*s2))
            return (uint8_t)tolower(*s1) - (uint8_t)tolower(*s2);
        s1++;
        s2++;
    }
    return 0;
}

void CardReader::ls()
{
#if 0
    if ((SD_DET_IP == SD_DETECT_INVERTED)&&(usbOK == false))
      get_file_list(SD_Path);
    else
      get_file_list(USBH_Path);
#endif
}

bool CardReader::selectFile(char *filename, bool silent){}

bool CardReader::openFile(char* filename,bool silent, bool replace_current )
{
#if 1  
    SdBaseFile parent;
    char *oldP;
    boolean bFound;

    char newname[100]={0};

    f_close(&curFile);

	if(filename[2] != '/')
	{    
		if(card.usbOK)
		   strcat(newname,USBH_Path);
		else
		   return false;
	}
	strcat(newname,filename);

	if(f_open(&curFile, (const TCHAR *)newname, FA_OPEN_EXISTING | FA_READ) == FR_OK)					
      {

        if(!silent)
        {
        }

        sdpos = 0;
        filesize = curFile.obj.objsize;
        SERIAL_PROTOCOLPAIR(MSG_SD_FILE_OPENED, filename);
		SERIAL_PROTOCOLPGM(MSG_SD_SIZE);
		SERIAL_PROTOCOL(filesize);
        SERIAL_EOL();
		SERIAL_PROTOCOLLNPGM(MSG_SD_FILE_SELECTED);
        return true;
    }
    else
    {
		SERIAL_PROTOCOLPAIR(MSG_SD_OPEN_FILE_FAIL, filename);
		SERIAL_PROTOCOLCHAR('.');
		SERIAL_EOL();

        if(!silent){}
        return false;
    }
#endif
}
bool CardReader::open_CBD_File(char* filename)
{
#if 0
    SdBaseFile parent;
    char *oldP;
    boolean bFound;

    char newname[100]={0};

	f_close(&curFile);

  if(filename[2] != '/') 
  {    
   if(card.cardOK)
	   strcat(newname,SD_Path);
   else if(card.usbOK)
	   strcat(newname,USBH_Path);
   else
          return false;
  }
	strcat(newname,filename);

	if(f_open(&curFile, (const TCHAR *)newname, FA_OPEN_EXISTING | FA_READ) == FR_OK)					
    {

        sdpos = 0;
        filesize = curFile.fsize;
        return true;
    }
	return false;
#endif
}
void CardReader::close_CBD_File()
{
	f_close(&curFile);
}

void CardReader::printStatus()
{
#if 0
    if(sdactive)
    {
        Com::printF(Com::tSDPrintingByte, sdpos);
        Com::printFLN(Com::tSlash, filesize);
    }
    else
    {
        Com::printFLN(Com::tNotSDPrinting);
    }
#endif	

}

void CardReader::getStatus()
{
  if(cardOK || usbOK){
    SERIAL_PROTOCOLPGM(MSG_SD_PRINTING_BYTE);
    SERIAL_PROTOCOL(sdpos);
    SERIAL_PROTOCOLPGM("/");
    SERIAL_PROTOCOLLN(filesize);
  }
  else{
    SERIAL_PROTOCOLLNPGM(MSG_SD_NOT_PRINTING);
  }
}

void CardReader::startWrite(char *filename)
{

    if(!cardOK && ! usbOK) return;
      f_close(&card.curFile);
    sdmode = false;    sdprinting = false;

	if(f_open(&curFile, (const TCHAR *)filename, FA_CREATE_ALWAYS | FA_WRITE | FA_READ)  != FR_OK)
    {
    }
    else
    {
        savetosd = true;
    }
}

void CardReader::finishWrite()
{
    if(!savetosd) return;
    f_sync(&curFile);
	f_close(&curFile);
    savetosd = false;
}

void CardReader::deleteFile(char *filename)	{}
void CardReader::removeFile(char* filename) 
{
    if(!cardOK && !usbOK) return;
    sdmode = false; sdprinting = false;

    f_close(&curFile);
    if(f_unlink((const TCHAR *)filename) == FR_OK)
	{
  	SERIAL_PROTOCOLPGM("File deleted:");
  	SERIAL_PROTOCOLLN(filename);
  	sdpos = 0;

    }
	else
	{
	SERIAL_PROTOCOLPGM("Deletion failed, File: ");
	SERIAL_PROTOCOL(filename);
	SERIAL_PROTOCOLLNPGM(".");

	}
}

void CardReader::makeDirectory(char *filename)
{
    if(!cardOK && !usbOK) return;
    sdmode = false;	sdprinting = false;
    f_close(&curFile);
    if(f_mkdir((const TCHAR *)filename) == FR_OK)
    {
 		SERIAL_PROTOCOLLN("Directory created");
    }
    else
    {
  SERIAL_PROTOCOLLN("Creation failed");
    }
}
void CardReader::get_file_list(char *path)
{
	if( path == 0)
	{
		return;
	}

	Explore_Disk(path, 0);

}

uint8_t CardReader::Explore_Disk (char* path , uint8_t recu_level)
{
#if 0
  FILINFO fno;
  DIR dir;
  TCHAR *fn;
  char tmp[200];
  char Fstream[200];
	int local_offset;
	int file_offset = 0;
	FRESULT res;

  #if _USE_LFN
    static TCHAR lfn[_MAX_LFN + 1];
    fno.lfname = lfn;
    fno.lfsize = sizeof(lfn);
#endif

	if(path == 0)
		return 0;
        f_mount(&fs, (char *)path, 0);

	for(;;)
	{
		local_offset = 0;

		if (f_opendir(&dir, (const TCHAR *)path) == FR_OK) 
	  	{

		    while(1)
		    {
				res = f_readdir(&dir, &fno);
				if (res != FR_OK || fno.fname[0] == 0) 
				{
					return;
				}
				if (fno.fname[0] == '.')
				{
					continue;
				}

				if(local_offset >= file_offset)
				{
					file_offset++;
					break;
				}

				local_offset++;
		    }

		    if ((fno.lfname[0] == 0) || (fno.lfname == 0))
				fn = fno.fname;
			else
				fn = fno.lfname;

		      	if((strstr((const char *)fn, ".gco")) || (strstr((const char *)fn, ".GCO")) || (strstr(fn, ".mdl"))|| (strstr(fn, ".MDL"))|| (fno.fattrib & AM_DIR))
				{

					  tmp[0] = '\0';
					  strcat((char *)tmp, (char *)fn);

					memset(Fstream, 0, sizeof(Fstream));
					strcpy(Fstream, tmp);
					  if((fno.fattrib & AM_DIR)&&(recu_level <= 10))
				      {

						strcat(Fstream, ".DIR\r\n");

						SERIAL_PROTOCOL(Fstream);

				      }
					  else
					  {					
						strcat(Fstream, "\r\n");
						SERIAL_PROTOCOL(Fstream);

					  }
				}

		    }
				else
					break;

	}
 return res;
#endif
}

int8_t CardReader::FindNewestFile(void)
	{
#if 0
	  FILINFO fno;
	  DIR dir;
	  TCHAR *fn;
	  TCHAR tmp[200];
	  int res;

	  uint32_t file_date;
	  uint32_t file_time;

	  file_date = 0;
	  file_time = 0;

  	#if _USE_LFN
		static TCHAR lfn[_MAX_LFN + 1];
		fno.lfname = lfn;
		fno.lfsize = _MAX_LFN + 1;
	#endif

     f_mount(&fs, (TCHAR const*)USBH_Path, 0);	

	 if (f_opendir(&dir, gCurDir) == FR_OK) 
	 {
		for (;;) 
		{
			res = f_readdir(&dir, &fno);
			if (res != FR_OK || fno.fname[0] == 0) 
			{
				break;
			}

			if ( fno.fname[0] == '.') 
				continue;

			if ((fno.lfname[0] == 0) || (fno.lfname == 0))
				fn = fno.fname;
			else
				fn = fno.lfname;

			if (fno.fattrib & AM_DIR)
			{
				continue;
			} 

			if(strstr(fn, ".mdlp"))
			{				
				if(file_date<=fno.fdate)
				{
					if(file_date == fno.fdate)
					{
						if(file_time <= fno.ftime)
						{
							file_time = fno.ftime;

							tmp[0] = '\0';
							strcpy(tmp, (char const*)gCurDir);
							strcat(tmp, "/");
							strcat(tmp, fn);					
							strcpy(curFileName,(const char *)tmp);
						}
					}
					else
					{
						file_date = fno.fdate;

						tmp[0] = '\0';
						strcpy(tmp, (char const*)gCurDir);
						strcat(tmp, "/");
						strcat(tmp, fn);					
						strcpy(curFileName,(const char *)tmp);
					}
				}
			}
		}
		return 1;
	}
	 return 0;
#endif
}

FRESULT sd_res;
void CardReader::ShowSDFiles(void)
	{
#if 1
	  FILINFO fno;
	  DIR dir;
	  TCHAR *fn;
      const TCHAR gFileName[5] = {'.', 'g', 'c', 'o', '\0'};
      const TCHAR gFileNameCap[5] = {'.', 'G', 'C', 'O', '\0'};
	  TCHAR tmp[200];
	  int res;

  #if _USE_LFN
		static TCHAR lfn[_MAX_LFN + 1];
  		memset(lfn,0,sizeof(lfn));
		fno.fname = lfn;
		fno.fsize = _MAX_LFN + 1;
#endif

	 #if 0
          if ((SD_DET_IP == SD_DETECT_INVERTED)&&(usbOK == false))                 
            f_mount(&fs, (TCHAR const*)SD_Path, 0);
          else
            f_mount(&fs, (TCHAR const*)USBH_Path, 0);
	#else  
        sd_res = f_mount(&fs, (TCHAR const*)USBH_Path, 0);	
	 #endif
   sd_res = f_opendir(&dir, gCurDir);

   if(sd_res!=FR_OK)
   {
      sd_res = f_opendir(&dir, gCurDir);
      sd_res = f_opendir(&dir, gCurDir);
   }
	if (sd_res == FR_OK) 
	{
		Sd_file_cnt = 0;
		gcodeFileList.listVaild= 2;
		for (;;) 
		{
			res = f_readdir(&dir, &fno);
			if (res != FR_OK || fno.fname[0] == 0) 
			{
				gcodeFileList.listVaild= 2;
				break;
			}
			if ( fno.fname[0] == '.') 
				continue;

			if ((fno.fname[0] == 0) || (fno.fname == 0))
				fn = fno.fname;
			else
				fn = fno.fname;
			if((strstr(fn,"System Volume Information")!=NULL)
				&&(fno.fattrib & AM_DIR))
				continue;
			#if 0
			if (fno.fattrib & AM_DIR)
			{
				continue;
			} 
			#endif
			if(Sd_file_cnt == Sd_file_offset)
			{
				#if _LFN_UNICODE
				if((wcsstr((const wchar_t *)fn, (const wchar_t *)gFileName)) || (wcsstr((const wchar_t *)fn, (const wchar_t *)gFileNameCap)) || (fno.fattrib & AM_DIR))
				#else
					if(
(strstr(fn, ".goo"))
						|| (strstr(fn, ".GOO"))
						|| (fno.fattrib & AM_DIR))
				#endif
				{

					  tmp[0] = '\0';
					  strcpy(tmp, (char const*)gCurDir);
					  strcat(tmp, "/");
					  #if _LFN_UNICODE
					  wcscat((wchar_t *)tmp, (const wchar_t *)fn);
					  #else
					  strcat(tmp, fn);
					  #endif

					  gcodeFileList.listVaild= 1;

					if(fno.fattrib & AM_DIR)
					{
						gcodeFileList.fileAttr[gcodeFileList.index] = 1;
					}
					else
					{
						gcodeFileList.fileAttr[gcodeFileList.index] = 0;
					}

					#if _LFN_UNICODE
					wcscpy((wchar_t *)gcodeFileList.fileName[gcodeFileList.index], (const wchar_t *)tmp);
					#else
					strcpy((char *)gcodeFileList.fileName[gcodeFileList.index], (const char *)tmp);
					#endif
					gcodeFileList.index++;
				}
				else
				{
					gcodeFileList.listVaild= 0;
				}
				break;
			}

			Sd_file_cnt++;

		}
#if 0
		while (f_readdir(&dirs, &finfo) == FR_OK)  
		{
		  if (finfo.fattrib & AM_ARC) 
		  {
			if(!finfo.fname[0]) 
			  break;		 
			  printf("\n\r file name is: %s\n",finfo.fname);
			  printf("\n\r file size is: %d ", finfo.fsize); 

			  if(File_type_Check( (u8 *)finfo.fname, "txt"))
			  { 
				BufferSet(buffer, 0, 100);
				res = f_open(&fsrc, finfo.fname, FA_OPEN_EXISTING | FA_READ);
				res = f_read(&fsrc, buffer, 100, &br);
				printf("\n\r file contex is: \n\r%s\n\r", buffer); 
				f_close(&fsrc); 							  
			  }
		  }
		  else
		  {
			printf("\n\r Path name is: %s", finfo.fname); 
			continue;
		  }
		} 
		  res = f_open(&fsrc, "armjishu.txt", FA_CREATE_ALWAYS | FA_WRITE);
		  res = f_write(&fsrc, &armjishu, sizeof(armjishu), &bw);
		  f_close(&fsrc);
	#endif

	 }
	 else
		 gcodeFileList.listVaild= 2;
#endif	 
	}

int CardReader::ascii2dec(char *ascii, char width)
{
	int i = 0;
	int result = 0;

	if(ascii == 0)
		return 0;

	while(i < width)
	{		
		result = result << 4;

		if(*(ascii + i) >= '0' && *(ascii + i) <= '9')
			result += *(ascii + i) - '0';
		else if(*(ascii + i) >= 'a' && *(ascii + i) <= 'f')
			result += *(ascii + i) - 'a' + 0x0a;
		else if(*(ascii + i) >= 'A' && *(ascii + i) <= 'F')
			result += *(ascii + i) - 'A' + 0x0a;
		else
			return 0;

		i++;
	}
	return result;
}

uint32_t CardReader::getsdpos()
{
	return sdpos;
}
void CardReader::printingHasFinished()
{
    stepper.synchronize();
	f_close(&curFile);

    sdprinting = false;
	sdmode = 0;
    if (SD_FINISHED_STEPPERRELEASE)
      enqueue_and_echo_commands_P(PSTR(SD_FINISHED_RELEASECOMMAND));
    print_job_timer.stop();

    if (print_job_timer.duration() > 60)
      enqueue_and_echo_commands_P(PSTR("M31"));
}

void CardReader::closefile(bool store_location)
{
  f_close(&curFile);
  saving = false;  
  logging = false;

}

void CardReader::openLogFile(char* name)
{
  logging = true;
  openFile(name, false);
}

void CardReader::write_command(char *buf)
{
  unsigned int lastBufferEntry = 0;
  FRESULT writeStatus;
  char* begin = buf;
  char* npos = 0;
  char* end = buf + strlen(buf) - 1;

	memset(&writeStatus, 0, sizeof(FRESULT));

  if((npos = strchr(buf, 'N')) != NULL)
  {
    begin = strchr(npos, ' ') + 1;
    end = strchr(npos, '*') - 1;
  }
  end[1] = '\r';
  end[2] = '\n';

  writeStatus = f_write(&curFile, begin, &(end[2]) - begin + 1, &lastBufferEntry);
  if( 	(writeStatus != FR_OK) ||
		(lastBufferEntry != (unsigned int)(&(end[2]) - begin + 1)))
  {
    SERIAL_ERROR_START();
    SERIAL_ERRORLNPGM(MSG_SD_ERR_WRITE_TO_FILE);
  }
}

uint32_t CardReader::get_size() { 

  FATFS *pfs = &fs;
  DWORD fre_clust;
  uint8_t result = f_getfree((const TCHAR*)USBH_Path, &fre_clust, &pfs );
  if(result == FR_OK) return (pfs->n_fatent - 2) * pfs->csize / 2;
  else return 0;
}

#if 0
void CardReader::openLogFile(char* name) {
  logging = true;
  openFile(name, false);
}

void appendAtom(SdFile &file, char *& dst, uint8_t &cnt) {
  file.getFilename(dst);
  while (*dst && cnt < MAXPATHNAMELENGTH) { dst++; cnt++; }
  if (cnt < MAXPATHNAMELENGTH) { *dst = '/'; dst++; cnt++; }
}

void CardReader::getAbsFilename(char *t) {
  *t++ = '/';
  uint8_t cnt = 1;

  for (uint8_t i = 0; i < workDirDepth; i++)
    appendAtom(workDirParents[i], t, cnt);

  if (cnt < MAXPATHNAMELENGTH - (FILENAME_LENGTH)) {
    appendAtom(file, t, cnt);
    --t;
  }
  *t = '\0';
}

void CardReader::openFile(char* name, const bool read, const bool subcall ) {

  if (!cardOK) return;

  uint8_t doing = 0;
  if (isFileOpen()) {
    if (subcall) {
      if (file_subcall_ctr > SD_PROCEDURE_DEPTH - 1) {
        SERIAL_ERROR_START();
        SERIAL_ERRORPGM("trying to call sub-gcode files with too many levels. MAX level is:");
        SERIAL_ERRORLN(SD_PROCEDURE_DEPTH);
        kill(PSTR(MSG_KILLED));
        return;
      }

      getAbsFilename(proc_filenames[file_subcall_ctr]);
      filespos[file_subcall_ctr] = sdpos;

      SERIAL_ECHO_START();
      SERIAL_ECHOPAIR("SUBROUTINE CALL target:\"", name);
      SERIAL_ECHOPAIR("\" parent:\"", proc_filenames[file_subcall_ctr]);
      SERIAL_ECHOLNPAIR("\" pos", sdpos);
      file_subcall_ctr++;
    }
    else
      doing = 1;
  }
  else if (subcall) {
    SERIAL_ECHO_START();
    SERIAL_ECHOLNPGM("END SUBROUTINE");
  }
  else {
    doing = 2;
    file_subcall_ctr = 0;
  }

  if (doing) {
    SERIAL_ECHO_START();
    SERIAL_ECHOPGM("Now ");
    serialprintPGM(doing == 1 ? PSTR("doing") : PSTR("fresh"));
    SERIAL_ECHOLNPAIR(" file: ", name);
  }

  stopSDPrint();

  SdFile myDir;
  curDir = &root;
  char *fname = name;
  char *dirname_start, *dirname_end;

  if (name[0] == '/') {
    dirname_start = &name[1];
    while (dirname_start != NULL) {
      dirname_end = strchr(dirname_start, '/');
      if (dirname_end != NULL && dirname_end > dirname_start) {
        char subdirname[FILENAME_LENGTH];
        strncpy(subdirname, dirname_start, dirname_end - dirname_start);
        subdirname[dirname_end - dirname_start] = '\0';
        if (!myDir.open(curDir, subdirname, O_READ)) {
          SERIAL_PROTOCOLPGM(MSG_SD_OPEN_FILE_FAIL);
          SERIAL_PROTOCOL(subdirname);
          SERIAL_PROTOCOLCHAR('.');
          return;
        }
        else {
        }

        curDir = &myDir;
        dirname_start = dirname_end + 1;
      }
      else {
        fname = dirname_start;
        break;
      }
    }
  }
  else
    curDir = &workDir;

  if (read) {
    if (file.open(curDir, fname, O_READ)) {
      filesize = file.fileSize();
      sdpos = 0;
      SERIAL_PROTOCOLPAIR(MSG_SD_FILE_OPENED, fname);
      SERIAL_PROTOCOLLNPAIR(MSG_SD_SIZE, filesize);
      SERIAL_PROTOCOLLNPGM(MSG_SD_FILE_SELECTED);
      getfilename(0, fname);
      lcd_setstatus(longFilename[0] ? longFilename : fname);
    }
    else {
      SERIAL_PROTOCOLPAIR(MSG_SD_OPEN_FILE_FAIL, fname);
      SERIAL_PROTOCOLCHAR('.');
      SERIAL_EOL();
    }
  }
  else {
    if (!file.open(curDir, fname, O_CREAT | O_APPEND | O_WRITE | O_TRUNC)) {
      SERIAL_PROTOCOLPAIR(MSG_SD_OPEN_FILE_FAIL, fname);
      SERIAL_PROTOCOLCHAR('.');
      SERIAL_EOL();
    }
    else {
      saving = true;
      SERIAL_PROTOCOLLNPAIR(MSG_SD_WRITE_TO_FILE, name);
      lcd_setstatus(fname);
    }
  }
}

void CardReader::removeFile(const char * const name) {
  if (!cardOK) return;

  stopSDPrint();

  SdFile myDir;
  curDir = &root;
  const char *fname = name;

  char *dirname_start, *dirname_end;
  if (name[0] == '/') {
    dirname_start = strchr(name, '/') + 1;
    while (dirname_start != NULL) {
      dirname_end = strchr(dirname_start, '/');
      if (dirname_end != NULL && dirname_end > dirname_start) {
        char subdirname[FILENAME_LENGTH];
        strncpy(subdirname, dirname_start, dirname_end - dirname_start);
        subdirname[dirname_end - dirname_start] = 0;
        SERIAL_ECHOLN(subdirname);
        if (!myDir.open(curDir, subdirname, O_READ)) {
          SERIAL_PROTOCOLPAIR(MSG_SD_OPEN_FILE_FAIL, subdirname);
          SERIAL_PROTOCOLCHAR('.');
          SERIAL_EOL();
          return;
        }

        curDir = &myDir;
        dirname_start = dirname_end + 1;
      }
      else {
        fname = dirname_start;
        break;
      }
    }
  }
  else
    curDir = &workDir;

  if (file.remove(curDir, fname)) {
    SERIAL_PROTOCOLPGM("File deleted:");
    SERIAL_PROTOCOLLN(fname);
    sdpos = 0;
    #if ENABLED(SDCARD_SORT_ALPHA)
      presort();
    #endif
  }
  else {
    SERIAL_PROTOCOLPGM("Deletion failed, File: ");
    SERIAL_PROTOCOL(fname);
    SERIAL_PROTOCOLCHAR('.');
  }
}

void CardReader::getStatus() {
  if (cardOK) {
    SERIAL_PROTOCOLPGM(MSG_SD_PRINTING_BYTE);
    SERIAL_PROTOCOL(sdpos);
    SERIAL_PROTOCOLCHAR('/');
    SERIAL_PROTOCOLLN(filesize);
  }
  else
    SERIAL_PROTOCOLLNPGM(MSG_SD_NOT_PRINTING);
}

void CardReader::write_command(char *buf) {
  char* begin = buf;
  char* npos = NULL;
  char* end = buf + strlen(buf) - 1;

  file.writeError = false;
  if ((npos = strchr(buf, 'N')) != NULL) {
    begin = strchr(npos, ' ') + 1;
    end = strchr(npos, '*') - 1;
  }
  end[1] = '\r';
  end[2] = '\n';
  end[3] = '\0';
  file.write(begin);
  if (file.writeError) {
    SERIAL_ERROR_START();
    SERIAL_ERRORLNPGM(MSG_SD_ERR_WRITE_TO_FILE);
  }
}

void CardReader::checkautostart(bool force) {
  if (!force && (!autostart_stilltocheck || PENDING(millis(), next_autostart_ms)))
    return;

  autostart_stilltocheck = false;

  if (!cardOK) {
    initsd();
    if (!cardOK) return;
  }

  char autoname[10];
  sprintf_P(autoname, PSTR("auto%i.g"), autostart_index);
  for (int8_t i = 0; i < (int8_t)strlen(autoname); i++) autoname[i] = tolower(autoname[i]);

  dir_t p;

  root.rewind();

  bool found = false;
  while (root.readDir(p, NULL) > 0) {
    for (int8_t i = (int8_t)strlen((char*)p.name); i--;) p.name[i] = tolower(p.name[i]);
    if (p.name[9] != '~' && strncmp((char*)p.name, autoname, 5) == 0) {
      openAndPrintFile(autoname);
      found = true;
    }
  }
  if (!found)
    autostart_index = -1;
  else
    autostart_index++;
}

void CardReader::closefile(bool store_location) {
  file.sync();
  file.close();
  saving = logging = false;

  if (store_location) {
  }
}

void CardReader::getfilename(uint16_t nr, const char * const match ) {
  #if ENABLED(SDSORT_CACHE_NAMES)
    if (match != NULL) {
      while (nr < sort_count) {
        if (strcasecmp(match, sortshort[nr]) == 0) break;
        nr++;
      }
    }
    if (nr < sort_count) {
      strcpy(filename, sortshort[nr]);
      strcpy(longFilename, sortnames[nr]);
      filenameIsDir = TEST(isDir[nr>>3], nr & 0x07);
      return;
    }
  #endif
  curDir = &workDir;
  lsAction = LS_GetFilename;
  nrFile_index = nr;
  curDir->rewind();
  lsDive("", *curDir, match);
}

uint16_t CardReader::getnrfilenames() {
  curDir = &workDir;
  lsAction = LS_Count;
  nrFiles = 0;
  curDir->rewind();
  lsDive("", *curDir);
  return nrFiles;
}

void CardReader::chdir(const char * relpath) {
  SdFile newDir;
  SdFile *parent = &root;

  if (workDir.isOpen()) parent = &workDir;

  if (!newDir.open(*parent, relpath, O_READ)) {
    SERIAL_ECHO_START();
    SERIAL_ECHOPGM(MSG_SD_CANT_ENTER_SUBDIR);
    SERIAL_ECHOLN(relpath);
  }
  else {
    workDir = newDir;
    if (workDirDepth < MAX_DIR_DEPTH)
      workDirParents[workDirDepth++] = workDir;
    #if ENABLED(SDCARD_SORT_ALPHA)
      presort();
    #endif
  }
}

int8_t CardReader::updir() {
  if (workDirDepth > 0) {
    workDir = --workDirDepth ? workDirParents[workDirDepth - 1] : root;
    #if ENABLED(SDCARD_SORT_ALPHA)
      presort();
    #endif
  }
  return workDirDepth;
}

#if ENABLED(SDCARD_SORT_ALPHA)

  void CardReader::getfilename_sorted(const uint16_t nr) {
    getfilename(
      #if ENABLED(SDSORT_GCODE)
        sort_alpha &&
      #endif
      (nr < sort_count) ? sort_order[nr] : nr
    );
  }

  void CardReader::presort() {

    #if ENABLED(SDSORT_GCODE)
      if (!sort_alpha) return;
    #endif

    flush_presort();

    uint16_t fileCnt = getnrfilenames();
    if (fileCnt > 0) {

      if (fileCnt > SDSORT_LIMIT) fileCnt = SDSORT_LIMIT;

      #if ENABLED(SDSORT_DYNAMIC_RAM)
        sort_order = new uint8_t[fileCnt];
      #endif

      #if ENABLED(SDSORT_USES_RAM)

        #if ENABLED(SDSORT_CACHE_NAMES)
          #if ENABLED(SDSORT_DYNAMIC_RAM)
            sortshort = new char*[fileCnt];
            sortnames = new char*[fileCnt];
          #endif
        #elif ENABLED(SDSORT_USES_STACK)
          char sortnames[fileCnt][SORTED_LONGNAME_MAXLEN];
        #endif

        #if HAS_FOLDER_SORTING
          #if ENABLED(SDSORT_DYNAMIC_RAM)
            isDir = new uint8_t[(fileCnt + 7) >> 3];
          #elif ENABLED(SDSORT_USES_STACK)
            uint8_t isDir[(fileCnt + 7) >> 3];
          #endif
        #endif

      #else

        char name1[LONG_FILENAME_LENGTH + 1];

      #endif

      if (fileCnt > 1) {

        for (uint16_t i = 0; i < fileCnt; i++) {
          sort_order[i] = i;
          #if ENABLED(SDSORT_USES_RAM)
            getfilename(i);
            #if ENABLED(SDSORT_DYNAMIC_RAM)
              sortnames[i] = strdup(LONGEST_FILENAME);
              #if ENABLED(SDSORT_CACHE_NAMES)
                sortshort[i] = strdup(filename);
              #endif
            #else
              #if SORTED_LONGNAME_MAXLEN != LONG_FILENAME_LENGTH
                strncpy(sortnames[i], LONGEST_FILENAME, SORTED_LONGNAME_MAXLEN);
                sortnames[i][SORTED_LONGNAME_MAXLEN - 1] = '\0';
              #else
                strncpy(sortnames[i], LONGEST_FILENAME, SORTED_LONGNAME_MAXLEN);
              #endif
              #if ENABLED(SDSORT_CACHE_NAMES)
                strcpy(sortshort[i], filename);
              #endif
            #endif
            #if HAS_FOLDER_SORTING
              const uint16_t bit = i & 0x07, ind = i >> 3;
              if (bit == 0) isDir[ind] = 0x00;
              if (filenameIsDir) isDir[ind] |= _BV(bit);
            #endif
          #endif
        }

        for (uint16_t i = fileCnt; --i;) {
          bool didSwap = false;
          for (uint16_t j = 0; j < i; ++j) {
            const uint16_t o1 = sort_order[j], o2 = sort_order[j + 1];

            #if ENABLED(SDSORT_USES_RAM)
              #define _SORT_CMP_NODIR() (strcasecmp(sortnames[o1], sortnames[o2]) > 0)
            #else
              #define _SORT_CMP_NODIR() (strcasecmp(name1, name2) > 0)
            #endif

            #if HAS_FOLDER_SORTING
              #if ENABLED(SDSORT_USES_RAM)
                const uint8_t ind1 = o1 >> 3, bit1 = o1 & 0x07,
                              ind2 = o2 >> 3, bit2 = o2 & 0x07;
                #define _SORT_CMP_DIR(fs) \
                  (((isDir[ind1] & _BV(bit1)) != 0) == ((isDir[ind2] & _BV(bit2)) != 0) \
                    ? _SORT_CMP_NODIR() \
                    : (isDir[fs > 0 ? ind1 : ind2] & (fs > 0 ? _BV(bit1) : _BV(bit2))) != 0)
              #else
                #define _SORT_CMP_DIR(fs) ((dir1 == filenameIsDir) ? _SORT_CMP_NODIR() : (fs > 0 ? dir1 : !dir1))
              #endif
            #endif

            #if DISABLED(SDSORT_USES_RAM)
              getfilename(o1);
              strcpy(name1, LONGEST_FILENAME);
              #if HAS_FOLDER_SORTING
                bool dir1 = filenameIsDir;
              #endif
              getfilename(o2);
              char *name2 = LONGEST_FILENAME;
            #endif

            if (
              #if HAS_FOLDER_SORTING
                #if ENABLED(SDSORT_GCODE)
                  sort_folders ? _SORT_CMP_DIR(sort_folders) : _SORT_CMP_NODIR()
                #else
                  _SORT_CMP_DIR(FOLDER_SORTING)
                #endif
              #else
                _SORT_CMP_NODIR()
              #endif
            ) {
              sort_order[j] = o2;
              sort_order[j + 1] = o1;
              didSwap = true;
            }
          }
          if (!didSwap) break;
        }
        #if ENABLED(SDSORT_USES_RAM) && DISABLED(SDSORT_CACHE_NAMES)
          #if ENABLED(SDSORT_DYNAMIC_RAM)
            for (uint16_t i = 0; i < fileCnt; ++i) free(sortnames[i]);
            #if HAS_FOLDER_SORTING
              free(isDir);
            #endif
          #endif
        #endif
      }
      else {
        sort_order[0] = 0;
        #if ENABLED(SDSORT_USES_RAM) && ENABLED(SDSORT_CACHE_NAMES)
          getfilename(0);
          #if ENABLED(SDSORT_DYNAMIC_RAM)
            sortnames = new char*[1];
            sortnames[0] = strdup(LONGEST_FILENAME);
            #if ENABLED(SDSORT_CACHE_NAMES)
              sortshort = new char*[1];
              sortshort[0] = strdup(filename);
            #endif
            isDir = new uint8_t[1];
          #else
            #if SORTED_LONGNAME_MAXLEN != LONG_FILENAME_LENGTH
              strncpy(sortnames[0], LONGEST_FILENAME, SORTED_LONGNAME_MAXLEN);
              sortnames[0][SORTED_LONGNAME_MAXLEN - 1] = '\0';
            #else
              strncpy(sortnames[0], LONGEST_FILENAME, SORTED_LONGNAME_MAXLEN);
            #endif
            #if ENABLED(SDSORT_CACHE_NAMES)
              strcpy(sortshort[0], filename);
            #endif
          #endif
          isDir[0] = filenameIsDir ? 0x01 : 0x00;
        #endif
      }

      sort_count = fileCnt;
    }
  }

  void CardReader::flush_presort() {
    if (sort_count > 0) {
      #if ENABLED(SDSORT_DYNAMIC_RAM)
        delete sort_order;
        #if ENABLED(SDSORT_CACHE_NAMES)
          for (uint8_t i = 0; i < sort_count; ++i) {
            free(sortshort[i]);
            free(sortnames[i]);
          }
          delete sortshort;
          delete sortnames;
        #endif
      #endif
      sort_count = 0;
    }
  }

#endif

uint16_t CardReader::get_num_Files() {
  return
    #if ENABLED(SDCARD_SORT_ALPHA) && SDSORT_USES_RAM && SDSORT_CACHE_NAMES
      nrFiles
    #else
      getnrfilenames()
    #endif
  ;
}

void CardReader::printingHasFinished() {
  stepper.synchronize();
  file.close();
  if (file_subcall_ctr > 0) {
    file_subcall_ctr--;
    openFile(proc_filenames[file_subcall_ctr], true, true);
    setIndex(filespos[file_subcall_ctr]);
    startFileprint();
  }
  else {
    sdprinting = false;
    #if ENABLED(SD_FINISHED_STEPPERRELEASE) && defined(SD_FINISHED_RELEASECOMMAND)
      stepper.cleaning_buffer_counter = 1;
    #endif
    print_job_timer.stop();
    if (print_job_timer.duration() > 60)
      enqueue_and_echo_commands_P(PSTR("M31"));
    #if ENABLED(SDCARD_SORT_ALPHA)
      presort();
    #endif

    #if ENABLED(SD_REPRINT_LAST_SELECTED_FILE)
      lcd_reselect_last_file();
    #endif
  }
}
#endif

#endif

/**
 * Marlin 3D Printer Firmware
 * Copyright (C) 2016 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (C) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */
