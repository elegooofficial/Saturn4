#ifndef SDFATSTRUCTS_H
#define SDFATSTRUCTS_H

#define PACKED __attribute__((__packed__))

uint8_t const BOOTSIG0 = 0x55,
              BOOTSIG1 = 0xAA,
              EXTENDED_BOOT_SIG = 0x29;

 #pragma pack(1)
struct partitionTable {
  uint8_t  boot;
  uint8_t  beginHead;
  unsigned beginSector : 6;
  unsigned beginCylinderHigh : 2;
  uint8_t  beginCylinderLow;
  uint8_t  type;
  uint8_t  endHead;
  unsigned endSector : 6;
  unsigned endCylinderHigh : 2;
  uint8_t  endCylinderLow;

  uint32_t firstSector;
  uint32_t totalSectors;
}
#pragma pack()

typedef struct partitionTable part_t;

 #pragma pack(1)
struct masterBootRecord {
  uint8_t  codeArea[440];
  uint32_t diskSignature;
  uint16_t usuallyZero;
  part_t   part[4];
  uint8_t  mbrSig0;
  uint8_t  mbrSig1;
}
#pragma pack()

typedef struct masterBootRecord mbr_t;

 #pragma pack(1)
struct fat_boot {
  uint8_t jump[3];
  char    oemId[8];
  uint16_t bytesPerSector;
  uint8_t  sectorsPerCluster;
  uint16_t reservedSectorCount;
  uint8_t  fatCount;
  uint16_t rootDirEntryCount;
  uint16_t totalSectors16;
  uint8_t  mediaType;
  uint16_t sectorsPerFat16;

  uint16_t sectorsPerTrack;
  uint16_t headCount;

  uint32_t hidddenSectors;
  uint32_t totalSectors32;
  uint8_t  driveNumber;

  uint8_t  reserved1;
  uint8_t  bootSignature;

  uint32_t volumeSerialNumber;
  char     volumeLabel[11];
  char     fileSystemType[8];

  uint8_t  bootCode[448];
  uint8_t  bootSectorSig0;
  uint8_t  bootSectorSig1;
}
#pragma pack()

typedef struct fat_boot fat_boot_t;

#pragma pack(1)
struct fat32_boot {
  uint8_t jump[3];
  char    oemId[8];
  uint16_t bytesPerSector;
  uint8_t  sectorsPerCluster;
  uint16_t reservedSectorCount;
  uint8_t  fatCount;
  uint16_t rootDirEntryCount;
  uint16_t totalSectors16;
  uint8_t  mediaType;
  uint16_t sectorsPerFat16;

  uint16_t sectorsPerTrack;
  uint16_t headCount;

  uint32_t hidddenSectors;
  uint32_t totalSectors32;
  uint32_t sectorsPerFat32;
  uint16_t fat32Flags;
  uint16_t fat32Version;
  uint32_t fat32RootCluster;
  uint16_t fat32FSInfo;
  uint16_t fat32BackBootBlock;
  uint8_t  fat32Reserved[12];
  uint8_t  driveNumber;

  uint8_t  reserved1;
  uint8_t  bootSignature;

  uint32_t volumeSerialNumber;
  char     volumeLabel[11];
  char     fileSystemType[8];

  uint8_t  bootCode[420];
  uint8_t  bootSectorSig0;
  uint8_t  bootSectorSig1;

}
#pragma pack()

typedef struct fat32_boot fat32_boot_t;

uint32_t const FSINFO_LEAD_SIG   = 0x41615252,
               FSINFO_STRUCT_SIG = 0x61417272;

 #pragma pack(1)
struct fat32_fsinfo {
  uint32_t  leadSignature;
  uint8_t  reserved1[480];
  uint32_t  structSignature;
  uint32_t freeCount;
  uint32_t nextFree;

  uint8_t  reserved2[12];
  uint8_t  tailSignature[4];
}
#pragma pack()

typedef struct fat32_fsinfo fat32_fsinfo_t;

uint16_t const FAT12EOC = 0xFFF,
               FAT12EOC_MIN = 0xFF8,
               FAT16EOC = 0xFFFF,
               FAT16EOC_MIN = 0xFFF8;
uint32_t const FAT32EOC = 0x0FFFFFFF,
               FAT32EOC_MIN = 0x0FFFFFF8,
               FAT32MASK = 0x0FFFFFFF;

 #pragma pack(1)
struct directoryEntry {
  uint8_t  name[11];
  uint8_t  attributes;
  uint8_t  reservedNT;
  uint8_t  creationTimeTenths;

  uint16_t creationTime;
  uint16_t creationDate;

  uint16_t lastAccessDate;
  uint16_t firstClusterHigh;

  uint16_t lastWriteTime;
  uint16_t lastWriteDate;
  uint16_t firstClusterLow;
  uint32_t fileSize;
}
#pragma pack()

#pragma pack(1)
struct directoryVFATEntry {
  uint8_t  sequenceNumber;

  uint16_t name1[5];
  uint8_t  attributes;
  uint8_t  reservedNT;
  uint8_t  checksum;
  uint16_t name2[6];
  uint16_t firstClusterLow;
  uint16_t name3[2];
}
#pragma pack()

typedef struct directoryEntry dir_t;
typedef struct directoryVFATEntry vfat_t;

uint8_t const DIR_NAME_0xE5     = 0x05,
              DIR_NAME_DELETED  = 0xE5,
              DIR_NAME_FREE     = 0x00,
              DIR_ATT_READ_ONLY = 0x01,
              DIR_ATT_HIDDEN    = 0x02,
              DIR_ATT_SYSTEM    = 0x04,
              DIR_ATT_VOLUME_ID = 0x08,
              DIR_ATT_DIRECTORY = 0x10,
              DIR_ATT_ARCHIVE   = 0x20,
              DIR_ATT_LONG_NAME = 0x0F,
              DIR_ATT_LONG_NAME_MASK = 0x3F,
              DIR_ATT_DEFINED_BITS = 0x3F;

static inline uint8_t DIR_IS_LONG_NAME(const dir_t* dir) {
  return (dir->attributes & DIR_ATT_LONG_NAME_MASK) == DIR_ATT_LONG_NAME;
}

uint8_t const DIR_ATT_FILE_TYPE_MASK = (DIR_ATT_VOLUME_ID | DIR_ATT_DIRECTORY);

static inline uint8_t DIR_IS_FILE(const dir_t* dir) {
  return (dir->attributes & DIR_ATT_FILE_TYPE_MASK) == 0;
}

static inline uint8_t DIR_IS_SUBDIR(const dir_t* dir) {
  return (dir->attributes & DIR_ATT_FILE_TYPE_MASK) == DIR_ATT_DIRECTORY;
}

static inline uint8_t DIR_IS_FILE_OR_SUBDIR(const dir_t* dir) {
  return (dir->attributes & DIR_ATT_VOLUME_ID) == 0;
}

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

/**
 * Arduino SdFat Library
 * Copyright (C) 2009 by William Greiman
 *
 * This file is part of the Arduino Sd2Card Library
 */
