#ifndef _SPI_FLASH_H_
#define _SPI_FLAHS_H_

#define SYSTEM_TYPE_ADDR			0
#define FIRMWARE_VERSION_ADDR		SYSTEM_TYPE_ADDR+204
#define WEBSITE_ADDR				FIRMWARE_VERSION_ADDR+204
#define EMAIL_ADDR					WEBSITE_ADDR+204
#define FACEBOOK_ADDR				EMAIL_ADDR+204
#define MACHINE_ID_ADDR				FACEBOOK_ADDR+204

#define EXPO_LOGO_ADDR				1024

extern void SPI_FLASH_BufferRead(uint8_t* pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead);
extern void SPI_FLASH_BufferWrite(uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);
extern void SPI_FLASH_SectorErase(uint32_t SectorAddr);

#endif
