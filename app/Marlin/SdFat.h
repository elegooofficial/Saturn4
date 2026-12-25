#ifndef SdFat_h
#define SdFat_h
#define SD_FAT_VERSION 20130629
#if !defined(ARDUINO) || ARDUINO < 100
#error Arduino IDE must be 1.0 or greater
#endif
#include <stdint.h>
uint8_t const CMD0 = 0X00;
uint8_t const CMD8 = 0X08;
uint8_t const CMD9 = 0X09;
uint8_t const CMD10 = 0X0A;
uint8_t const CMD12 = 0X0C;
uint8_t const CMD13 = 0X0D;
uint8_t const CMD17 = 0X11;
uint8_t const CMD18 = 0X12;
uint8_t const CMD24 = 0X18;
uint8_t const CMD25 = 0X19;
uint8_t const CMD32 = 0X20;
uint8_t const CMD33 = 0X21;
uint8_t const CMD38 = 0X26;
uint8_t const CMD55 = 0X37;
uint8_t const CMD58 = 0X3A;
uint8_t const CMD59 = 0X3B;
uint8_t const ACMD23 = 0X17;
uint8_t const ACMD41 = 0X29;
uint8_t const R1_READY_STATE = 0X00;
uint8_t const R1_IDLE_STATE = 0X01;
uint8_t const R1_ILLEGAL_COMMAND = 0X04;
uint8_t const DATA_START_BLOCK = 0XFE;
uint8_t const STOP_TRAN_TOKEN = 0XFD;
uint8_t const WRITE_MULTIPLE_TOKEN = 0XFC;
uint8_t const DATA_RES_MASK = 0X1F;
uint8_t const DATA_RES_ACCEPTED = 0X05;

#pragma pack(1)

typedef struct CID {
  unsigned char mid;
  char oid[2];
  char pnm[5];
  unsigned char prv_m : 4;
  unsigned char prv_n : 4;
  uint32_t psn;
  unsigned char mdt_year_high : 4;
  unsigned char reserved : 4;
  unsigned char mdt_month : 4;
  unsigned char mdt_year_low :4;
  unsigned char always1 : 1;
  unsigned char crc : 7;
} cid_t;
#pragma pack()

#pragma pack(1)
typedef struct CSDV1 {
  unsigned char reserved1 : 6;
  unsigned char csd_ver : 2;
  unsigned char taac;
  unsigned char nsac;
  unsigned char tran_speed;
  unsigned char ccc_high;
  unsigned char read_bl_len : 4;
  unsigned char ccc_low : 4;
  unsigned char c_size_high : 2;
  unsigned char reserved2 : 2;
  unsigned char dsr_imp : 1;
  unsigned char read_blk_misalign :1;
  unsigned char write_blk_misalign : 1;
  unsigned char read_bl_partial : 1;
  unsigned char c_size_mid;
  unsigned char vdd_r_curr_max : 3;
  unsigned char vdd_r_curr_min : 3;
  unsigned char c_size_low :2;
  unsigned char c_size_mult_high : 2;
  unsigned char vdd_w_cur_max : 3;
  unsigned char vdd_w_curr_min : 3;
  unsigned char sector_size_high : 6;
  unsigned char erase_blk_en : 1;
  unsigned char c_size_mult_low : 1;
  unsigned char wp_grp_size : 7;
  unsigned char sector_size_low : 1;
  unsigned char write_bl_len_high : 2;
  unsigned char r2w_factor : 3;
  unsigned char reserved3 : 2;
  unsigned char wp_grp_enable : 1;
  unsigned char reserved4 : 5;
  unsigned char write_partial : 1;
  unsigned char write_bl_len_low : 2;
  unsigned char reserved5: 2;
  unsigned char file_format : 2;
  unsigned char tmp_write_protect : 1;
  unsigned char perm_write_protect : 1;
  unsigned char copy : 1;
  unsigned char file_format_grp : 1;
  unsigned char always1 : 1;
  unsigned char crc : 7;
} csd1_t;
#pragma pack()
#pragma pack(1)
typedef struct CSDV2 {
  unsigned char reserved1 : 6;
  unsigned char csd_ver : 2;
  unsigned char taac;
  unsigned char nsac;
  unsigned char tran_speed;
  unsigned char ccc_high;
  unsigned char read_bl_len : 4;
  unsigned char ccc_low : 4;
  unsigned char reserved2 : 4;
  unsigned char dsr_imp : 1;
  unsigned char read_blk_misalign :1;
  unsigned char write_blk_misalign : 1;
  unsigned char read_bl_partial : 1;
  unsigned char c_size_high : 6;
  unsigned char reserved3 : 2;
  unsigned char c_size_mid;
  unsigned char c_size_low;
  unsigned char sector_size_high : 6;
  unsigned char erase_blk_en : 1;
  unsigned char reserved4 : 1;
  unsigned char wp_grp_size : 7;
  unsigned char sector_size_low : 1;
  unsigned char write_bl_len_high : 2;
  unsigned char r2w_factor : 3;
  unsigned char reserved5 : 2;
  unsigned char wp_grp_enable : 1;
  unsigned char reserved6 : 5;
  unsigned char write_partial : 1;
  unsigned char write_bl_len_low : 2;
  unsigned char reserved7: 2;
  unsigned char file_format : 2;
  unsigned char tmp_write_protect : 1;
  unsigned char perm_write_protect : 1;
  unsigned char copy : 1;
  unsigned char file_format_grp : 1;
  unsigned char always1 : 1;
  unsigned char crc : 7;
} csd2_t;
#pragma pack()
union csd_t {
  csd1_t v1;
  csd2_t v2;
};

#define USE_SD_CRC 2
#define USE_MULTIPLE_CARDS 0
#define DESTRUCTOR_CLOSES_FILE 0

#ifdef __arm__
#define USE_SEPARATE_FAT_CACHE 1
#else
#define USE_SEPARATE_FAT_CACHE 0
#endif
#if defined(RAMEND) && (RAMEND < 3000 || (NONLINEAR_SYSTEM && RAMEND<8000))
#define USE_MULTI_BLOCK_SD_IO 0
#else
#define USE_MULTI_BLOCK_SD_IO 1
#endif
#define USE_ARDUINO_SPI_LIBRARY 0

#if defined(__arm__) && defined(CORE_TEENSY)
#define USE_NATIVE_MK20DX128_SPI 1
#else
#define USE_NATIVE_MK20DX128_SPI 0
#endif
#if defined(__arm__) && !defined(CORE_TEENSY)
#define USE_NATIVE_SAM3X_SPI 1
#else
#define USE_NATIVE_SAM3X_SPI 0
#endif
#define USE_SERIAL_FOR_STD_OUT 0
#define ENDL_CALLS_FLUSH 0
#define ALLOW_DEPRECATED_FUNCTIONS 0
#define FAT12_SUPPORT 0
#define SPI_SD_INIT_RATE 11
#define SET_SPI_SS_HIGH 1
#define MEGA_SOFT_SPI 0
#define LEONARDO_SOFT_SPI 0

#define USE_SOFTWARE_SPI 0
#if 0
uint8_t const SOFT_SPI_CS_PIN = 10;
uint8_t const SOFT_SPI_MOSI_PIN = 11;
uint8_t const SOFT_SPI_MISO_PIN = 12;
uint8_t const SOFT_SPI_SCK_PIN = 13;
#endif
uint8_t const SPI_FULL_SPEED = 0;
uint8_t const SPI_DIV3_SPEED = 1;
uint8_t const SPI_HALF_SPEED = 2;
uint8_t const SPI_DIV6_SPEED = 3;
uint8_t const SPI_QUARTER_SPEED = 4;
uint8_t const SPI_EIGHTH_SPEED = 6;
uint8_t const SPI_SIXTEENTH_SPEED = 8;
const uint8_t MAX_SCK_RATE_ID = 14;
uint16_t const SD_INIT_TIMEOUT = 2000;
uint16_t const SD_ERASE_TIMEOUT = 10000;
uint16_t const SD_READ_TIMEOUT = 300;
uint16_t const SD_WRITE_TIMEOUT = 600;
uint8_t const SD_CARD_ERROR_CMD0 = 0X1;
uint8_t const SD_CARD_ERROR_CMD8 = 0X2;
uint8_t const SD_CARD_ERROR_CMD12 = 0X3;
uint8_t const SD_CARD_ERROR_CMD17 = 0X4;
uint8_t const SD_CARD_ERROR_CMD18 = 0X5;
uint8_t const SD_CARD_ERROR_CMD24 = 0X6;
uint8_t const SD_CARD_ERROR_CMD25 = 0X7;
uint8_t const SD_CARD_ERROR_CMD58 = 0X8;
uint8_t const SD_CARD_ERROR_ACMD23 = 0X9;
uint8_t const SD_CARD_ERROR_ACMD41 = 0XA;
uint8_t const SD_CARD_ERROR_BAD_CSD = 0XB;
uint8_t const SD_CARD_ERROR_ERASE = 0XC;
uint8_t const SD_CARD_ERROR_ERASE_SINGLE_BLOCK = 0XD;
uint8_t const SD_CARD_ERROR_ERASE_TIMEOUT = 0XE;
uint8_t const SD_CARD_ERROR_READ = 0XF;
uint8_t const SD_CARD_ERROR_READ_REG = 0X10;
uint8_t const SD_CARD_ERROR_READ_TIMEOUT = 0X11;
uint8_t const SD_CARD_ERROR_STOP_TRAN = 0X12;
uint8_t const SD_CARD_ERROR_WRITE = 0X13;
uint8_t const SD_CARD_ERROR_WRITE_BLOCK_ZERO = 0X14;
uint8_t const SD_CARD_ERROR_WRITE_MULTIPLE = 0X15;
uint8_t const SD_CARD_ERROR_WRITE_PROGRAMMING = 0X16;
uint8_t const SD_CARD_ERROR_WRITE_TIMEOUT = 0X17;
uint8_t const SD_CARD_ERROR_SCK_RATE = 0X18;
uint8_t const SD_CARD_ERROR_INIT_NOT_CALLED = 0X19;
uint8_t const SD_CARD_ERROR_CMD59 = 0X1A;
uint8_t const SD_CARD_ERROR_READ_CRC = 0X1B;
uint8_t const SD_CARD_ERROR_SPI_DMA = 0X1C;
uint8_t const SD_CARD_TYPE_SD1  = 1;
uint8_t const SD_CARD_TYPE_SD2  = 2;
uint8_t const SD_CARD_TYPE_SDHC = 3;
#if LEONARDO_SOFT_SPI && defined(__AVR_ATmega32U4__) && !defined(CORE_TEENSY)
#define SOFTWARE_SPI
#elif MEGA_SOFT_SPI&&(defined(__AVR_ATmega1280__)||defined(__AVR_ATmega2560__))
#define SOFTWARE_SPI
#elif USE_SOFTWARE_SPI
#define SOFTWARE_SPI
#endif
#ifndef SOFTWARE_SPI
uint8_t const  SD_CHIP_SELECT_PIN = SDSS;
#else
uint8_t const SD_CHIP_SELECT_PIN = SOFT_SPI_CS_PIN;
#endif
class Sd2Card {
 public:
  Sd2Card() : errorCode_(SD_CARD_ERROR_INIT_NOT_CALLED), type_(0) {}
  uint32_t cardSize();
  bool erase(uint32_t firstBlock, uint32_t lastBlock);
  bool eraseSingleBlockEnable();
  void error(uint8_t code) {errorCode_ = code;}
  int errorCode() const {return errorCode_;}
  int errorData() const {return status_;}
  bool init(uint8_t sckRateID = SPI_FULL_SPEED,
    uint8_t chipSelectPin = SD_CHIP_SELECT_PIN);
  bool readBlock(uint32_t block, uint8_t* dst);
  bool readCID(cid_t* cid) {
    return readRegister(CMD10, cid);
  }
  bool readCSD(csd_t* csd) {
    return readRegister(CMD9, csd);
  }
  bool readData(uint8_t *dst);
  bool readStart(uint32_t blockNumber);
  bool readStop();
  bool setSckRate(uint8_t sckRateID);
  int type() const {return type_;}
  bool writeBlock(uint32_t blockNumber, const uint8_t* src);
  bool writeData(const uint8_t* src);
  bool writeStart(uint32_t blockNumber, uint32_t eraseCount);
  bool writeStop();

 private:
  uint8_t chipSelectPin_;
  uint8_t errorCode_;
  uint8_t spiRate_;
  uint8_t status_;
  uint8_t type_;
  uint8_t cardAcmd(uint8_t cmd, uint32_t arg) {
    cardCommand(CMD55, 0);
    return cardCommand(cmd, arg);
  }
  uint8_t cardCommand(uint8_t cmd, uint32_t arg);
  bool readData(uint8_t* dst, size_t count);
  bool readRegister(uint8_t cmd, void* buf);
  void chipSelectHigh();
  void chipSelectLow();
  void type(uint8_t value) {type_ = value;}
  bool waitNotBusy(uint16_t timeoutMillis);
  bool writeData(uint8_t token, const uint8_t* src);
};

uint8_t const BOOTSIG0 = 0X55;
uint8_t const BOOTSIG1 = 0XAA;
uint8_t const EXTENDED_BOOT_SIG = 0X29;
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
} ;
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
} ;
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
} ;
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
} ;
#pragma pack()
typedef struct fat32_boot fat32_boot_t;
uint32_t const FSINFO_LEAD_SIG = 0x41615252;
uint32_t const FSINFO_STRUCT_SIG = 0x61417272;
#pragma pack(1)
struct fat32_fsinfo {
  uint32_t  leadSignature;
  uint8_t  reserved1[480];
  uint32_t  structSignature;
  uint32_t freeCount;
  uint32_t nextFree;
  uint8_t  reserved2[12];
  uint8_t  tailSignature[4];
} ;
#pragma pack()
typedef struct fat32_fsinfo fat32_fsinfo_t;
uint16_t const FAT12EOC = 0XFFF;
uint16_t const FAT12EOC_MIN = 0XFF8;
uint16_t const FAT16EOC = 0XFFFF;
uint16_t const FAT16EOC_MIN = 0XFFF8;
uint32_t const FAT32EOC = 0X0FFFFFFF;
uint32_t const FAT32EOC_MIN = 0X0FFFFFF8;
uint32_t const FAT32MASK = 0X0FFFFFFF;

#define SD_CARD_REUSE_FAT_ENTRIES true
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
} ;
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
} ;
#pragma pack()
typedef struct directoryVFATEntry vfat_t;

typedef struct directoryEntry dir_t;
uint8_t const DIR_NAME_0XE5 = 0X05;
uint8_t const DIR_NAME_DELETED = 0XE5;
uint8_t const DIR_NAME_FREE = 0X00;
uint8_t const DIR_ATT_READ_ONLY = 0X01;
uint8_t const DIR_ATT_HIDDEN = 0X02;
uint8_t const DIR_ATT_SYSTEM = 0X04;
uint8_t const DIR_ATT_VOLUME_ID = 0X08;
uint8_t const DIR_ATT_DIRECTORY = 0X10;
uint8_t const DIR_ATT_ARCHIVE = 0X20;
uint8_t const DIR_ATT_LONG_NAME = 0X0F;
uint8_t const DIR_ATT_LONG_NAME_MASK = 0X3F;
uint8_t const DIR_ATT_DEFINED_BITS = 0X3F;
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

#pragma pack(1)
union cache_t {
  uint8_t  data[512];
  uint16_t fat16[256];
  uint32_t fat32[128];
  dir_t    dir[16];
  mbr_t    mbr;
  fat_boot_t fbs;
  fat32_boot_t fbs32;
  fat32_fsinfo_t fsinfo;
} ;
#pragma pack()
class SdVolume {
 public:
  SdVolume() : fatType_(0) {}
  cache_t* cacheClear() {
    if (!cacheSync()) return 0;
    cacheBlockNumber_ = 0XFFFFFFFF;
    return &cacheBuffer_;
  }
  bool init(Sd2Card* dev) { return init(dev, 1) ? true : init(dev, 0);}
  bool init(Sd2Card* dev, uint8_t part);

  uint8_t blocksPerCluster() const {return blocksPerCluster_;}
  uint32_t blocksPerFat()  const {return blocksPerFat_;}
  uint32_t clusterCount() const {return clusterCount_;}
  uint8_t clusterSizeShift() const {return clusterSizeShift_;}
  uint32_t dataStartBlock() const {return dataStartBlock_;}
  uint8_t fatCount() const {return fatCount_;}
  uint32_t fatStartBlock() const {return fatStartBlock_;}
  uint8_t fatType() const {return fatType_;}
  int32_t freeClusterCount();
  uint32_t rootDirEntryCount() const {return rootDirEntryCount_;}
  uint32_t rootDirStart() const {return rootDirStart_;}
  Sd2Card* sdCard() {return sdCard_;}
  bool dbgFat(uint32_t n, uint32_t* v) {return fatGet(n, v);}
 private:
  friend class SdBaseFile;
  uint32_t allocSearchStart_;
  uint8_t blocksPerCluster_;
  uint32_t blocksPerFat_;
  uint32_t clusterCount_;
  uint8_t clusterSizeShift_;
  uint32_t dataStartBlock_;
  uint8_t fatCount_;
  uint32_t fatStartBlock_;
  uint8_t fatType_;
  uint16_t rootDirEntryCount_;
  uint32_t rootDirStart_;
  static const uint8_t CACHE_STATUS_DIRTY = 1;
  static const uint8_t CACHE_STATUS_FAT_BLOCK = 2;
  static const uint8_t CACHE_STATUS_MASK
     = CACHE_STATUS_DIRTY | CACHE_STATUS_FAT_BLOCK;
  static const uint8_t CACHE_OPTION_NO_READ = 4;
  static uint8_t const CACHE_FOR_READ = 0;
  static uint8_t const CACHE_FOR_WRITE = CACHE_STATUS_DIRTY;
  static uint8_t const CACHE_RESERVE_FOR_WRITE
     = CACHE_STATUS_DIRTY | CACHE_OPTION_NO_READ;
#if USE_MULTIPLE_CARDS
  cache_t cacheBuffer_;
  uint32_t cacheBlockNumber_;
  uint32_t cacheFatOffset_;
  Sd2Card* sdCard_;
  uint8_t cacheStatus_;
#if USE_SEPARATE_FAT_CACHE
  cache_t cacheFatBuffer_;
  uint32_t cacheFatBlockNumber_;
  uint8_t  cacheFatStatus_;
#endif
#else
  static cache_t cacheBuffer_;
  static uint32_t cacheBlockNumber_;
  static uint32_t cacheFatOffset_;
  static uint8_t cacheStatus_;
#if USE_SEPARATE_FAT_CACHE
  static cache_t cacheFatBuffer_;
  static uint32_t cacheFatBlockNumber_;
  static uint8_t  cacheFatStatus_;
#endif
  static Sd2Card* sdCard_;
#endif

  cache_t *cacheAddress() {return &cacheBuffer_;}
  uint32_t cacheBlockNumber() {return cacheBlockNumber_;}
#if USE_MULTIPLE_CARDS
  cache_t* cacheFetch(uint32_t blockNumber, uint8_t options);
  cache_t* cacheFetchData(uint32_t blockNumber, uint8_t options);
  cache_t* cacheFetchFat(uint32_t blockNumber, uint8_t options);
  void cacheInvalidate();
  bool cacheSync();
  bool cacheWriteData();
  bool cacheWriteFat();
#else
  static cache_t* cacheFetch(uint32_t blockNumber, uint8_t options);
  static cache_t* cacheFetchData(uint32_t blockNumber, uint8_t options);
  static cache_t* cacheFetchFat(uint32_t blockNumber, uint8_t options);
  static void cacheInvalidate();
  static bool cacheSync();
  static bool cacheWriteData();
  static bool cacheWriteFat();
#endif
  bool allocContiguous(uint32_t count, uint32_t* curCluster);
  uint8_t blockOfCluster(uint32_t position) const {
          return (position >> 9) & (blocksPerCluster_ - 1);}
  uint32_t clusterStartBlock(uint32_t cluster) const;
  bool fatGet(uint32_t cluster, uint32_t* value);
  bool fatPut(uint32_t cluster, uint32_t value);
  bool fatPutEOC(uint32_t cluster) {
    return fatPut(cluster, 0x0FFFFFFF);
  }
  bool freeChain(uint32_t cluster);
  bool isEOC(uint32_t cluster) const {
    if (FAT12_SUPPORT && fatType_ == 12) return  cluster >= FAT12EOC_MIN;
    if (fatType_ == 16) return cluster >= FAT16EOC_MIN;
    return  cluster >= FAT32EOC_MIN;
  }
  bool readBlock(uint32_t block, uint8_t* dst) {
    return sdCard_->readBlock(block, dst);}
  bool writeBlock(uint32_t block, const uint8_t* dst) {
    return sdCard_->writeBlock(block, dst);
  }
#if ALLOW_DEPRECATED_FUNCTIONS && !defined(DOXYGEN)

 public:
  bool init(Sd2Card& dev) {return init(&dev);}
  bool init(Sd2Card& dev, uint8_t part) {
    return init(&dev, part);
  }
#endif
};

struct FatPos_t {
  uint32_t position;
  uint32_t cluster;
  FatPos_t() : position(0), cluster(0) {}
};

uint8_t const O_READ = 0X01;
uint8_t const O_RDONLY = O_READ;
uint8_t const O_WRITE = 0X02;
uint8_t const O_WRONLY = O_WRITE;
uint8_t const O_RDWR = (O_READ | O_WRITE);
uint8_t const O_ACCMODE = (O_READ | O_WRITE);
uint8_t const O_APPEND = 0X04;
uint8_t const O_SYNC = 0X08;
uint8_t const O_TRUNC = 0X10;
uint8_t const O_AT_END = 0X20;
uint8_t const O_CREAT = 0X40;
uint8_t const O_EXCL = 0X80;

uint8_t const LS_DATE = 1;
uint8_t const LS_SIZE = 2;
uint8_t const LS_R = 4;

uint8_t const T_ACCESS = 1;
uint8_t const T_CREATE = 2;
uint8_t const T_WRITE = 4;
uint8_t const FAT_FILE_TYPE_CLOSED = 0;
uint8_t const FAT_FILE_TYPE_NORMAL = 1;
uint8_t const FAT_FILE_TYPE_ROOT_FIXED = 2;
uint8_t const FAT_FILE_TYPE_ROOT32 = 3;
uint8_t const FAT_FILE_TYPE_SUBDIR = 4;
uint8_t const FAT_FILE_TYPE_MIN_DIR = FAT_FILE_TYPE_ROOT_FIXED;

static inline uint16_t FAT_DATE(uint16_t year, uint8_t month, uint8_t day) {
  return (year - 1980) << 9 | month << 5 | day;
}
static inline uint16_t FAT_YEAR(uint16_t fatDate) {
  return 1980 + (fatDate >> 9);
}
static inline uint8_t FAT_MONTH(uint16_t fatDate) {
  return (fatDate >> 5) & 0XF;
}
static inline uint8_t FAT_DAY(uint16_t fatDate) {
  return fatDate & 0X1F;
}
static inline uint16_t FAT_TIME(uint8_t hour, uint8_t minute, uint8_t second) {
  return hour << 11 | minute << 5 | second >> 1;
}
static inline uint8_t FAT_HOUR(uint16_t fatTime) {
  return fatTime >> 11;
}
static inline uint8_t FAT_MINUTE(uint16_t fatTime) {
  return(fatTime >> 5) & 0X3F;
}
static inline uint8_t FAT_SECOND(uint16_t fatTime) {
  return 2*(fatTime & 0X1F);
}
uint16_t const FAT_DEFAULT_DATE = ((2000 - 1980) << 9) | (1 << 5) | 1;
uint16_t const FAT_DEFAULT_TIME = (1 << 11);
class SdBaseFile {
 public:
  SdBaseFile() : writeError(false), type_(FAT_FILE_TYPE_CLOSED) {}
  SdBaseFile(const char* path, uint8_t oflag);
  #if DESTRUCTOR_CLOSES_FILE
  ~SdBaseFile() {if(isOpen()) close();}
  #endif
  bool writeError;
  bool getWriteError() {return writeError;}
  void clearWriteError() {writeError = 0;}
  void getpos(FatPos_t* pos);
  void setpos(FatPos_t* pos);
  uint32_t available() {return fileSize() - curPosition();}
  bool close();
  bool contiguousRange(uint32_t* bgnBlock, uint32_t* endBlock);
  bool createContiguous(SdBaseFile* dirFile,
          const char* path, uint32_t size);
  uint32_t curCluster() const {return curCluster_;}
  uint32_t curPosition() const {return curPosition_;}
  static SdBaseFile* cwd() {return cwd_;}
  static void dateTimeCallback(
    void (*dateTime)(uint16_t* date, uint16_t* time)) {
    dateTime_ = dateTime;
  }
  static void dateTimeCallbackCancel() {dateTime_ = 0;}
  bool dirEntry(dir_t* dir);
  static void dirName(const dir_t& dir, char* name);
  bool exists(const char* name);
  int16_t fgets(char* str, int16_t num, char* delim = 0);
  uint32_t fileSize() const {return fileSize_;}
  uint32_t firstCluster() const {return firstCluster_;}
  bool getFilename(char* name);
  uint8_t lfn_checksum(const unsigned char *pFCBName);
  bool openParentReturnFile(SdBaseFile* dirFile, const char* path, uint8_t *dname, SdBaseFile *newParent, boolean bMakeDirs);

  bool isDir() const {return type_ >= FAT_FILE_TYPE_MIN_DIR;}
  bool isFile() const {return type_ == FAT_FILE_TYPE_NORMAL;}
  bool isOpen() const {return type_ != FAT_FILE_TYPE_CLOSED;}
  bool isSubDir() const {return type_ == FAT_FILE_TYPE_SUBDIR;}
  bool isRoot() const {
    return type_ == FAT_FILE_TYPE_ROOT_FIXED || type_ == FAT_FILE_TYPE_ROOT32;
  }
  void ls(uint8_t flags = 0, uint8_t indent = 0);
  void ls(uint8_t flags = 0);
  bool mkdir(SdBaseFile* dir, const char* path, bool pFlag = true);
  bool makeDir(SdBaseFile* dir, const char* path) {
    return mkdir(dir, path, false);
  }
  bool open(SdBaseFile* dirFile, uint16_t index, uint8_t oflag);
  bool open(SdBaseFile* dirFile, const char* path, uint8_t oflag);
  bool open(const char* path, uint8_t oflag = O_READ);
  bool openNext(SdBaseFile* dirFile, uint8_t oflag);
  bool openRoot(SdVolume* vol);
  int8_t readDir(dir_t& dir, char *longfilename) {return readDir(&dir, longfilename);}
  int peek();
  bool printCreateDateTime();
  static void printFatDate(uint16_t fatDate);
  static void printFatTime(uint16_t fatTime);
  bool printModifyDateTime();
  int printField(int16_t value, char term);
  int printField(uint16_t value, char term);
  int printField(int32_t value, char term);
  int printField(uint32_t value, char term);
  bool printName();
  int16_t read();
  int read(void* buf, size_t nbyte);
  int8_t readDir(dir_t* dir, char *longfilename);

  static bool remove(SdBaseFile* dirFile, const char* path);
  bool remove();
  void rewind() {seekSet(0);}
  bool rename(SdBaseFile* dirFile, const char* newPath);
  bool rmdir();
  bool rmDir() {return rmdir();}
  bool rmRfStar();
  bool seekCur(int32_t offset) {
    return seekSet(curPosition_ + offset);
  }
  bool seekEnd(int32_t offset = 0) {return seekSet(fileSize_ + offset);}
  bool seekSet(uint32_t pos);
  bool sync();
  bool timestamp(SdBaseFile* file);
  bool timestamp(uint8_t flag, uint16_t year, uint8_t month, uint8_t day,
          uint8_t hour, uint8_t minute, uint8_t second);
  uint8_t type() const {return type_;}
  bool truncate(uint32_t size);
  SdVolume* volume() const {return vol_;}
  int write(const void* buf, size_t nbyte);
 public:
  friend class SdFat;
  static SdBaseFile* cwd_;
  static void (*dateTime_)(uint16_t* date, uint16_t* time);
  static uint8_t const F_OFLAG = (O_ACCMODE | O_APPEND | O_SYNC);
  static uint8_t const F_FILE_DIR_DIRTY = 0X80;

  uint8_t   flags_;
  uint8_t   fstate_;
  uint8_t   type_;
  uint8_t   dirIndex_;
  SdVolume* vol_;
  uint32_t  curCluster_;
  uint32_t  curPosition_;
  uint32_t  dirBlock_;
  uint32_t  fileSize_;
  uint32_t  firstCluster_;
  char *pathend;

  bool openParent(SdBaseFile* dir);
  bool addCluster();
  cache_t* addDirCluster();
  dir_t* cacheDirEntry(uint8_t action);
  int8_t lsPrintNext(uint8_t flags, uint8_t indent);
  static bool make83Name(const char* str, uint8_t* name, const char** ptr);
  bool mkdir(SdBaseFile* parent, const uint8_t *dname);
  bool open(SdBaseFile* dirFile, const uint8_t *dname, uint8_t oflag, bool bDir);
  bool openCachedEntry(uint8_t cacheIndex, uint8_t oflags);
  dir_t* readDirCache();
  dir_t* readDirCacheSpecial();
  dir_t *getLongFilename(dir_t *dir, char *longFilename, int8_t cVFATNeeded, uint32_t *pwIndexPos);
  bool findSpace(dir_t *dir, int8_t cVFATNeeded, int8_t *pcVFATFound, uint32_t *pwIndexPos);
  uint8_t lsRecursive(SdBaseFile *parent, uint8_t level, char *findFilename, SdBaseFile *pParentFound);

  bool setDirSize();
  static void printDirName(const dir_t& dir,
    uint8_t width, bool printSlash);
#if ALLOW_DEPRECATED_FUNCTIONS && !defined(DOXYGEN)

 public:
  bool contiguousRange(uint32_t& bgnBlock, uint32_t& endBlock) {
    return contiguousRange(&bgnBlock, &endBlock);
  }
  bool createContiguous(SdBaseFile& dirFile,
    const char* path, uint32_t size) {
    return createContiguous(&dirFile, path, size);
  }
  static void dateTimeCallback(
    void (*dateTime)(uint16_t& date, uint16_t& time)) {
    oldDateTime_ = dateTime;
    dateTime_ = dateTime ? oldToNew : 0;
  }
  bool dirEntry(dir_t& dir) {return dirEntry(&dir);}
  bool mkdir(SdBaseFile& dir, const char* path) {
    return mkdir(&dir, path);
  }
  bool open(SdBaseFile& dirFile,
    const char* path, uint8_t oflag) {
    return open(&dirFile, path, oflag);
  }
  bool open(SdBaseFile& dirFile, const char* path) {
    return open(dirFile, path, O_RDWR);
  }
  bool open(SdBaseFile& dirFile, uint16_t index, uint8_t oflag) {
    return open(&dirFile, index, oflag);
  }
  bool openRoot(SdVolume& vol) {return openRoot(&vol);}
  int8_t readDir(dir_t& dir) {return readDir(&dir);}
  static bool remove(SdBaseFile& dirFile, const char* path) {
    return remove(&dirFile, path);
  }
 private:
  static void (*oldDateTime_)(uint16_t& date, uint16_t& time);
  static void oldToNew(uint16_t* date, uint16_t* time) {
    uint16_t d;
    uint16_t t;
    oldDateTime_(d, t);
    *date = d;
    *time = t;
  }
#elif !defined(DOXYGEN)
 public:
  bool contiguousRange(uint32_t& bgnBlock, uint32_t& endBlock) ;
  bool createContiguous(SdBaseFile& dirFile,
    const char* path, uint32_t size);
  static void dateTimeCallback(
    void (*dateTime)(uint16_t& date, uint16_t& time)) ;
  bool dirEntry(dir_t& dir) ;
  bool mkdir(SdBaseFile& dir, const char* path);
  bool open(SdBaseFile& dirFile,
    const char* path, uint8_t oflag);
  bool open(SdBaseFile& dirFile, const char* path);
  bool open(SdBaseFile& dirFile, uint16_t index, uint8_t oflag) ;
  bool openRoot(SdVolume& vol);
  int8_t readDir(dir_t& dir);
  static bool remove(SdBaseFile& dirFile, const char* path);
#endif
};
class SdFile : public SdBaseFile {
 public:
  SdFile() {}
  SdFile(const char* name, uint8_t oflag);
#if DESTRUCTOR_CLOSES_FILE
  ~SdFile() {}
#endif
  bool getWriteError() {return SdBaseFile::getWriteError();}
  void clearWriteError() {SdBaseFile::clearWriteError();}
#ifdef COMPAT_PRE1
  void write(uint8_t b);
#else
  size_t write(uint8_t b);
#endif
  int write(const char* str);
  int write(const void* buf, size_t nbyte);
  void write_P(FSTRINGPARAM(str));
  void writeln_P(FSTRINGPARAM(str));
};
#define PgmPrint(x) SerialPrint_P(PSTR(x))
#define PgmPrintln(x) SerialPrintln_P(PSTR(x))

namespace SdFatUtil {
  int FreeRam();
  void SerialPrint_P(FSTRINGPARAM(str));
  void SerialPrintln_P(FSTRINGPARAM(str));
}

using namespace SdFatUtil;

class SdFat {
 public:
  SdFat() {}
#if ALLOW_DEPRECATED_FUNCTIONS && !defined(DOXYGEN)

  bool init(uint8_t sckRateID = SPI_FULL_SPEED,
    uint8_t chipSelectPin = SD_CHIP_SELECT_PIN) {
    return begin(chipSelectPin, sckRateID);
  }
#elif  !defined(DOXYGEN)
  bool init();
  bool init(uint8_t sckRateID);
  bool init(uint8_t sckRateID, uint8_t chipSelectPin);
#endif
  Sd2Card* card() {return &card_;}
  bool chdir(bool set_cwd = false);
  bool chdir(const char* path, bool set_cwd = false);
  void chvol();
  void errorHalt();
  void errorHalt_P(FSTRINGPARAM(msg));
  void errorHalt(char const *msg);
  void errorPrint();
  void errorPrint_P(FSTRINGPARAM(msg));
  void errorPrint(char const *msg);
  bool exists(const char* name);
  bool begin(uint8_t chipSelectPin = SD_CHIP_SELECT_PIN,
    uint8_t sckRateID = SPI_FULL_SPEED);
  void initErrorHalt();
  void initErrorHalt(char const *msg);
  void initErrorHalt_P(FSTRINGPARAM(msg));
  void initErrorPrint();
  void initErrorPrint(char const *msg);
  void initErrorPrint_P(FSTRINGPARAM(msg));
  void ls(uint8_t flags = 0);
  bool mkdir(const char* path, bool pFlag = true);
  bool remove(const char* path);
  bool rename(const char *oldPath, const char *newPath);
  bool rmdir(const char* path);
  bool truncate(const char* path, uint32_t length);
  SdVolume* vol() {return &vol_;}
  SdBaseFile* vwd() {return &vwd_;}

 private:
  Sd2Card card_;
  SdVolume vol_;
  SdBaseFile vwd_;
};
#endif
