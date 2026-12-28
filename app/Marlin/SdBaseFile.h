#ifndef _SDBASEFILE_H_
#define _SDBASEFILE_H_

#include "SdFatConfig.h"
#include "SdVolume.h"

struct filepos_t {
  uint32_t position;
  uint32_t cluster;
  filepos_t() : position(0), cluster(0) {}
};

uint8_t const O_READ = 0x01,
              O_RDONLY = O_READ,
              O_WRITE = 0x02,
              O_WRONLY = O_WRITE,
              O_RDWR = (O_READ | O_WRITE),
              O_ACCMODE = (O_READ | O_WRITE),
              O_APPEND = 0x04,
              O_SYNC = 0x08,
              O_TRUNC = 0x10,
              O_AT_END = 0x20,
              O_CREAT = 0x40,
              O_EXCL = 0x80;

uint8_t const LS_DATE = 1,
              LS_SIZE = 2,
              LS_R = 4;

uint8_t const T_ACCESS = 1,
              T_CREATE = 2,
              T_WRITE = 4;

uint8_t const FAT_FILE_TYPE_CLOSED = 0,
              FAT_FILE_TYPE_NORMAL = 1,
              FAT_FILE_TYPE_ROOT_FIXED = 2,
              FAT_FILE_TYPE_ROOT32 = 3,
              FAT_FILE_TYPE_SUBDIR = 4,
              FAT_FILE_TYPE_MIN_DIR = FAT_FILE_TYPE_ROOT_FIXED;

static inline uint16_t FAT_DATE(uint16_t year, uint8_t month, uint8_t day) { return (year - 1980) << 9 | month << 5 | day; }

static inline uint16_t FAT_YEAR(uint16_t fatDate) { return 1980 + (fatDate >> 9); }

static inline uint8_t FAT_MONTH(uint16_t fatDate) { return (fatDate >> 5) & 0XF; }

static inline uint8_t FAT_DAY(uint16_t fatDate) { return fatDate & 0x1F; }

static inline uint16_t FAT_TIME(uint8_t hour, uint8_t minute, uint8_t second) { return hour << 11 | minute << 5 | second >> 1; }

static inline uint8_t FAT_HOUR(uint16_t fatTime) { return fatTime >> 11; }

static inline uint8_t FAT_MINUTE(uint16_t fatTime) { return (fatTime >> 5) & 0x3F; }

static inline uint8_t FAT_SECOND(uint16_t fatTime) { return 2 * (fatTime & 0x1F); }

uint16_t const FAT_DEFAULT_DATE = ((2000 - 1980) << 9) | (1 << 5) | 1;
uint16_t const FAT_DEFAULT_TIME = (1 << 11);

class SdBaseFile {
 public:
  SdBaseFile() : writeError(false), type_(FAT_FILE_TYPE_CLOSED) {}
  SdBaseFile(const char* path, uint8_t oflag);
  ~SdBaseFile() { if (isOpen()) close(); }

  bool writeError;

  void getpos(filepos_t* pos);

  void setpos(filepos_t* pos);

  bool close();
  bool contiguousRange(uint32_t* bgnBlock, uint32_t* endBlock);
  bool createContiguous(SdBaseFile* dirFile,
                        const char* path, uint32_t size);
  uint32_t curCluster() const { return curCluster_; }

  uint32_t curPosition() const { return curPosition_; }

  static SdBaseFile* cwd() { return cwd_; }

  static void dateTimeCallback(
    void (*dateTime)(uint16_t* date, uint16_t* time)) {
    dateTime_ = dateTime;
  }

  static void dateTimeCallbackCancel() { dateTime_ = 0; }
  bool dirEntry(dir_t* dir);
  static void dirName(const dir_t& dir, char* name);
  bool exists(const char* name);
  int16_t fgets(char* str, int16_t num, char* delim = 0);

  uint32_t fileSize() const { return fileSize_; }

  uint32_t firstCluster() const { return firstCluster_; }

  bool isDir() const { return type_ >= FAT_FILE_TYPE_MIN_DIR; }

  bool isFile() const { return type_ == FAT_FILE_TYPE_NORMAL; }

  bool isOpen() const { return type_ != FAT_FILE_TYPE_CLOSED; }

  bool isSubDir() const { return type_ == FAT_FILE_TYPE_SUBDIR; }

  bool isRoot() const { return type_ == FAT_FILE_TYPE_ROOT_FIXED || type_ == FAT_FILE_TYPE_ROOT32; }

  bool getFilename(char * const name);
  void ls(uint8_t flags = 0, uint8_t indent = 0);

  bool mkdir(SdBaseFile* dir, const char* path, bool pFlag = true);
  bool open(SdBaseFile* dirFile, uint16_t index, uint8_t oflag);
  bool open(SdBaseFile* dirFile, const char* path, uint8_t oflag);
  bool open(const char* path, uint8_t oflag = O_READ);
  bool openNext(SdBaseFile* dirFile, uint8_t oflag);
  bool openRoot(SdVolume* vol);
  int peek();
  static void printFatDate(uint16_t fatDate);
  static void printFatTime(uint16_t fatTime);
  bool printName();
  int16_t read();
  int16_t read(void* buf, uint16_t nbyte);
  int8_t readDir(dir_t* dir, char* longFilename);
  static bool remove(SdBaseFile* dirFile, const char* path);
  bool remove();

  void rewind() { seekSet(0); }
  bool rename(SdBaseFile* dirFile, const char* newPath);
  bool rmdir();
  bool rmRfStar();

  bool seekCur(const int32_t offset) { return seekSet(curPosition_ + offset); }

  bool seekEnd(const int32_t offset = 0) { return seekSet(fileSize_ + offset); }
  bool seekSet(const uint32_t pos);
  bool sync();
  bool timestamp(SdBaseFile* file);
  bool timestamp(uint8_t flag, uint16_t year, uint8_t month, uint8_t day,
                 uint8_t hour, uint8_t minute, uint8_t second);

  uint8_t type() const { return type_; }
  bool truncate(uint32_t size);

  SdVolume* volume() const { return vol_; }
  int16_t write(const void* buf, uint16_t nbyte);

 private:
  friend class SdFat;
  static SdBaseFile* cwd_;

  static void (*dateTime_)(uint16_t* date, uint16_t* time);

  static uint8_t const F_OFLAG = (O_ACCMODE | O_APPEND | O_SYNC),
                       F_FILE_DIR_DIRTY = 0x80;

  uint8_t   flags_;
  uint8_t   fstate_;
  uint8_t   type_;
  uint32_t  curCluster_;
  uint32_t  curPosition_;
  uint32_t  dirBlock_;
  uint8_t   dirIndex_;
  uint32_t  fileSize_;
  uint32_t  firstCluster_;
  SdVolume* vol_;

  bool addCluster();
  bool addDirCluster();
  dir_t* cacheDirEntry(uint8_t action);
  int8_t lsPrintNext(uint8_t flags, uint8_t indent);
  static bool make83Name(const char* str, uint8_t* name, const char** ptr);
  bool mkdir(SdBaseFile* parent, const uint8_t dname[11]);
  bool open(SdBaseFile* dirFile, const uint8_t dname[11], uint8_t oflag);
  bool openCachedEntry(uint8_t cacheIndex, uint8_t oflags);
  dir_t* readDirCache();

#if ALLOW_DEPRECATED_FUNCTIONS
 public:

  bool contiguousRange(uint32_t& bgnBlock, uint32_t& endBlock) {
    return contiguousRange(&bgnBlock, &endBlock);
  }

  bool createContiguous(SdBaseFile& dirFile, const char* path, uint32_t size) {
    return createContiguous(&dirFile, path, size);
  }

  static void dateTimeCallback(
    void (*dateTime)(uint16_t &date, uint16_t &time)) {
    oldDateTime_ = dateTime;
    dateTime_ = dateTime ? oldToNew : 0;
  }

  bool open(SdBaseFile& dirFile, const char* path, uint8_t oflag) {
    return open(&dirFile, path, oflag);
  }

  bool open(SdBaseFile& dirFile, const char* path) {
    return open(dirFile, path, O_RDWR);
  }

  bool open(SdBaseFile& dirFile, uint16_t index, uint8_t oflag) {
    return open(&dirFile, index, oflag);
  }

  bool openRoot(SdVolume& vol) { return openRoot(&vol); }

  int8_t readDir(dir_t& dir, char* longFilename) {
    return readDir(&dir, longFilename);
  }

  static bool remove(SdBaseFile& dirFile, const char* path) { return remove(&dirFile, path); }

 private:
  static void (*oldDateTime_)(uint16_t &date, uint16_t &time);
  static void oldToNew(uint16_t * const date, uint16_t * const time) {
    uint16_t d, t;
    oldDateTime_(d, t);
    *date = d;
    *time = t;
  }
#endif
};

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
