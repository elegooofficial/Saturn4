#include "MarlinConfig.h"
#include "mks_reprint.h"

#if ENABLED(SDSUPPORT)

#include "SdBaseFile.h"
#include "Marlin.h"

SdBaseFile* SdBaseFile::cwd_ = 0;

void (*SdBaseFile::dateTime_)(uint16_t* date, uint16_t* time) = 0;

bool SdBaseFile::addCluster() {
  if (!vol_->allocContiguous(1, &curCluster_)) return false;

  if (firstCluster_ == 0) {
    firstCluster_ = curCluster_;
    flags_ |= F_FILE_DIR_DIRTY;
  }
  return true;
}

bool SdBaseFile::addDirCluster() {
  uint32_t block;
  if (fileSize_ / sizeof(dir_t) >= 0xFFFF) return false;

  if (!addCluster()) return false;
  if (!vol_->cacheFlush()) return false;

  block = vol_->clusterStartBlock(curCluster_);

  vol_->cacheSetBlockNumber(block, true);

  memset(vol_->cacheBuffer_.data, 0, 512);

  for (uint8_t i = 1; i < vol_->blocksPerCluster_; i++) {
    if (!vol_->writeBlock(block + i, vol_->cacheBuffer_.data)) return false;
  }
  fileSize_ += 512UL << vol_->clusterSizeShift_;
  return true;
}

dir_t* SdBaseFile::cacheDirEntry(uint8_t action) {
  if (!vol_->cacheRawBlock(dirBlock_, action)) return NULL;
  return vol_->cache()->dir + dirIndex_;
}

bool SdBaseFile::close() {
  bool rtn = sync();
  type_ = FAT_FILE_TYPE_CLOSED;
  return rtn;
}

bool SdBaseFile::contiguousRange(uint32_t* bgnBlock, uint32_t* endBlock) {
  if (firstCluster_ == 0) return false;

  for (uint32_t c = firstCluster_; ; c++) {
    uint32_t next;
    if (!vol_->fatGet(c, &next)) return false;

    if (next != (c + 1)) {
      if (!vol_->isEOC(next)) return false;
      *bgnBlock = vol_->clusterStartBlock(firstCluster_);
      *endBlock = vol_->clusterStartBlock(c)
                  + vol_->blocksPerCluster_ - 1;
      return true;
    }
  }
  return false;
}

bool SdBaseFile::createContiguous(SdBaseFile* dirFile, const char* path, uint32_t size) {
  uint32_t count;
  if (size == 0) return false;
  if (!open(dirFile, path, O_CREAT | O_EXCL | O_RDWR)) return false;

  count = ((size - 1) >> (vol_->clusterSizeShift_ + 9)) + 1;

  if (!vol_->allocContiguous(count, &firstCluster_)) {
    remove();
    return false;
  }
  fileSize_ = size;

  flags_ |= F_FILE_DIR_DIRTY;

  return sync();
}

bool SdBaseFile::dirEntry(dir_t* dir) {
  dir_t* p;
  if (!sync()) return false;

  p = cacheDirEntry(SdVolume::CACHE_FOR_READ);
  if (!p) return false;

  memcpy(dir, p, sizeof(dir_t));
  return true;
}

void SdBaseFile::dirName(const dir_t& dir, char* name) {
  uint8_t j = 0;
  for (uint8_t i = 0; i < 11; i++) {
    if (dir.name[i] == ' ')continue;
    if (i == 8) name[j++] = '.';
    name[j++] = dir.name[i];
  }
  name[j] = 0;
}

bool SdBaseFile::exists(const char* name) {
  SdBaseFile file;
  return file.open(this, name, O_READ);
}

int16_t SdBaseFile::fgets(char* str, int16_t num, char* delim) {
  char ch;
  int16_t n = 0;
  int16_t r = -1;
  while ((n + 1) < num && (r = read(&ch, 1)) == 1) {
    if (ch == '\r') continue;
    str[n++] = ch;
    if (!delim) {
      if (ch == '\n') break;
    }
    else {
      if (strchr(delim, ch)) break;
    }
  }
  if (r < 0) {
    return -1;
  }
  str[n] = '\0';
  return n;
}

bool SdBaseFile::getFilename(char * const name) {
  if (!isOpen()) return false;

  if (isRoot()) {
    name[0] = '/';
    name[1] = '\0';
    return true;
  }
  dir_t* p = cacheDirEntry(SdVolume::CACHE_FOR_READ);
  if (!p) return false;

  dirName(*p, name);
  return true;
}

void SdBaseFile::getpos(filepos_t* pos) {
  pos->position = curPosition_;
  pos->cluster = curCluster_;
}

void SdBaseFile::ls(uint8_t flags, uint8_t indent) {
  rewind();
  int8_t status;
  while ((status = lsPrintNext(flags, indent))) {
    if (status > 1 && (flags & LS_R)) {
      uint16_t index = curPosition() / 32 - 1;
      SdBaseFile s;
      if (s.open(this, index, O_READ)) s.ls(flags, indent + 2);
      seekSet(32 * (index + 1));
    }
  }
}

int8_t SdBaseFile::lsPrintNext(uint8_t flags, uint8_t indent) {
  dir_t dir;
  uint8_t w = 0;

  while (1) {
    if (read(&dir, sizeof(dir)) != sizeof(dir)) return 0;
    if (dir.name[0] == DIR_NAME_FREE) return 0;

    if (dir.name[0] != DIR_NAME_DELETED && dir.name[0] != '.'
        && DIR_IS_FILE_OR_SUBDIR(&dir)) break;
  }
  for (uint8_t i = 0; i < indent; i++) MYSERIAL.write(' ');

  for (uint8_t i = 0; i < 11; i++) {
    if (dir.name[i] == ' ')continue;
    if (i == 8) {
      MYSERIAL.write('.');
      w++;
    }
    MYSERIAL.write(dir.name[i]);
    w++;
  }
  if (DIR_IS_SUBDIR(&dir)) {
    MYSERIAL.write('/');
    w++;
  }
  if (flags & (LS_DATE | LS_SIZE)) {
    while (w++ < 14) MYSERIAL.write(' ');
  }
  if (flags & LS_DATE) {
    MYSERIAL.write(' ');
    printFatDate(dir.lastWriteDate);
    MYSERIAL.write(' ');
    printFatTime(dir.lastWriteTime);
  }
  if (!DIR_IS_SUBDIR(&dir) && (flags & LS_SIZE)) {
    MYSERIAL.write(' ');
    MYSERIAL.print(dir.fileSize);
  }
  MYSERIAL.println();
  return DIR_IS_FILE(&dir) ? 1 : 2;
}

bool SdBaseFile::make83Name(const char* str, uint8_t* name, const char** ptr) {
  uint8_t n = 7,
          i = 11;
  while (i) name[--i] = ' ';
  while (*str && *str != '/') {
    uint8_t c = *str++;
    if (c == '.') {
      if (n == 10) return false;
      n = 10;
      i = 8;
    }
    else {
      PGM_P p = PSTR("|<>^+=?/[];,*\"\\");
      while (uint8_t b = pgm_read_byte(p++)) if (b == c) return false;
      if (i > n || c < 0x21 || c == 0x7F) return false;
      name[i++] = (c < 'a' || c > 'z') ? (c) : (c + ('A' - 'a'));
    }
  }
  *ptr = str;
  return name[0] != ' ';
}

bool SdBaseFile::mkdir(SdBaseFile* parent, const char* path, bool pFlag) {
  uint8_t dname[11];
  SdBaseFile dir1, dir2;
  SdBaseFile* sub = &dir1;
  SdBaseFile* start = parent;

  if (!parent || isOpen()) return false;

  if (*path == '/') {
    while (*path == '/') path++;
    if (!parent->isRoot()) {
      if (!dir2.openRoot(parent->vol_)) return false;
      parent = &dir2;
    }
  }
  while (1) {
    if (!make83Name(path, dname, &path)) return false;
    while (*path == '/') path++;
    if (!*path) break;
    if (!sub->open(parent, dname, O_READ)) {
      if (!pFlag || !sub->mkdir(parent, dname))
        return false;
    }
    if (parent != start) parent->close();
    parent = sub;
    sub = parent != &dir1 ? &dir1 : &dir2;
  }
  return mkdir(parent, dname);
}

bool SdBaseFile::mkdir(SdBaseFile* parent, const uint8_t dname[11]) {
  uint32_t block;
  dir_t d;
  dir_t* p;

  if (!parent->isDir()) return false;

  if (!open(parent, dname, O_CREAT | O_EXCL | O_RDWR)) return false;

  flags_ = O_READ;
  type_ = FAT_FILE_TYPE_SUBDIR;

  if (!addDirCluster()) return false;

  if (!sync()) return false;

  p = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
  if (!p) return false;

  p->attributes = DIR_ATT_DIRECTORY;

  memcpy(&d, p, sizeof(d));
  d.name[0] = '.';
  for (uint8_t i = 1; i < 11; i++) d.name[i] = ' ';

  block = vol_->clusterStartBlock(firstCluster_);
  if (!vol_->cacheRawBlock(block, SdVolume::CACHE_FOR_WRITE)) return false;

  memcpy(&vol_->cache()->dir[0], &d, sizeof(d));

  d.name[1] = '.';
  if (parent->isRoot()) {
    d.firstClusterLow = 0;
    d.firstClusterHigh = 0;
  }
  else {
    d.firstClusterLow = parent->firstCluster_ & 0xFFFF;
    d.firstClusterHigh = parent->firstCluster_ >> 16;
  }
  memcpy(&vol_->cache()->dir[1], &d, sizeof(d));

  return vol_->cacheFlush();
}

bool SdBaseFile::open(const char* path, uint8_t oflag) {
  return open(cwd_, path, oflag);
}

bool SdBaseFile::open(SdBaseFile* dirFile, const char* path, uint8_t oflag) {
  uint8_t dname[11];
  SdBaseFile dir1, dir2;
  SdBaseFile *parent = dirFile, *sub = &dir1;

  if (!dirFile || isOpen()) return false;

  if (*path == '/') {
    if (!dirFile->isRoot()) {
      if (!dir2.openRoot(dirFile->vol_)) return false;
      parent = &dir2;
    }
    while (*path == '/') path++;
  }

  for (;;) {
    if (!make83Name(path, dname, &path)) return false;
    while (*path == '/') path++;
    if (!*path) break;
    if (!sub->open(parent, dname, O_READ)) return false;
    if (parent != dirFile) parent->close();
    parent = sub;
    sub = parent != &dir1 ? &dir1 : &dir2;
  }
  return open(parent, dname, oflag);
}

bool SdBaseFile::open(SdBaseFile* dirFile, const uint8_t dname[11], uint8_t oflag) {
  bool emptyFound = false, fileFound = false;
  uint8_t index;
  dir_t* p;

  vol_ = dirFile->vol_;

  dirFile->rewind();

  while (dirFile->curPosition_ < dirFile->fileSize_) {
    index = 0XF & (dirFile->curPosition_ >> 5);
    p = dirFile->readDirCache();
    if (!p) return false;

    if (p->name[0] == DIR_NAME_FREE || p->name[0] == DIR_NAME_DELETED) {
      if (!emptyFound) {
        dirBlock_ = dirFile->vol_->cacheBlockNumber();
        dirIndex_ = index;
        emptyFound = true;
      }
      if (p->name[0] == DIR_NAME_FREE) break;
    }
    else if (!memcmp(dname, p->name, 11)) {
      fileFound = true;
      break;
    }
  }
  if (fileFound) {
    if (oflag & O_EXCL) return false;
  }
  else {
    if (!(oflag & O_CREAT) || !(oflag & O_WRITE)) return false;
    if (emptyFound) {
      index = dirIndex_;
      p = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
      if (!p) return false;
    }
    else {
      if (dirFile->type_ == FAT_FILE_TYPE_ROOT_FIXED) return false;

      if (!dirFile->addDirCluster()) return false;

      p = dirFile->vol_->cache()->dir;
      index = 0;
    }
    memset(p, 0, sizeof(*p));
    memcpy(p->name, dname, 11);

    if (dateTime_) {
      dateTime_(&p->creationDate, &p->creationTime);
    }
    else {
      p->creationDate = FAT_DEFAULT_DATE;
      p->creationTime = FAT_DEFAULT_TIME;
    }
    p->lastAccessDate = p->creationDate;
    p->lastWriteDate = p->creationDate;
    p->lastWriteTime = p->creationTime;

    if (!dirFile->vol_->cacheFlush()) return false;
  }
  return openCachedEntry(index, oflag);
}

bool SdBaseFile::open(SdBaseFile* dirFile, uint16_t index, uint8_t oflag) {
  dir_t* p;

  vol_ = dirFile->vol_;

  if (isOpen() || !dirFile) return false;

  if (oflag & O_EXCL) return false;

  if (!dirFile->seekSet(32 * index)) return false;

  p = dirFile->readDirCache();
  if (!p) return false;

  if (p->name[0] == DIR_NAME_FREE ||
      p->name[0] == DIR_NAME_DELETED || p->name[0] == '.') {
    return false;
  }
  return openCachedEntry(index & 0XF, oflag);
}

bool SdBaseFile::openCachedEntry(uint8_t dirIndex, uint8_t oflag) {
  dir_t* p = &vol_->cache()->dir[dirIndex];

  if (p->attributes & (DIR_ATT_READ_ONLY | DIR_ATT_DIRECTORY)) {
    if (oflag & (O_WRITE | O_TRUNC)) goto FAIL;
  }
  dirBlock_ = vol_->cacheBlockNumber();
  dirIndex_ = dirIndex;

  firstCluster_ = (uint32_t)p->firstClusterHigh << 16;
  firstCluster_ |= p->firstClusterLow;

  if (DIR_IS_FILE(p)) {
    fileSize_ = p->fileSize;
    type_ = FAT_FILE_TYPE_NORMAL;
  }
  else if (DIR_IS_SUBDIR(p)) {
    if (!vol_->chainSize(firstCluster_, &fileSize_)) goto FAIL;
    type_ = FAT_FILE_TYPE_SUBDIR;
  }
  else
    goto FAIL;

  flags_ = oflag & F_OFLAG;

  curCluster_ = 0;
  curPosition_ = 0;
  if ((oflag & O_TRUNC) && !truncate(0)) return false;
  return oflag & O_AT_END ? seekEnd(0) : true;

  FAIL:
  type_ = FAT_FILE_TYPE_CLOSED;
  return false;
}

bool SdBaseFile::openNext(SdBaseFile* dirFile, uint8_t oflag) {
  dir_t* p;
  uint8_t index;

  if (!dirFile) return false;

  if (isOpen()) return false;

  vol_ = dirFile->vol_;

  while (1) {
    index = 0XF & (dirFile->curPosition_ >> 5);

    p = dirFile->readDirCache();
    if (!p) return false;

    if (p->name[0] == DIR_NAME_FREE) return false;

    if (p->name[0] == DIR_NAME_DELETED || p->name[0] == '.') {
      continue;
    }
    if (DIR_IS_FILE_OR_SUBDIR(p)) {
      return openCachedEntry(index, oflag);
    }
  }
  return false;
}

#if 0
bool SdBaseFile::openParent(SdBaseFile* dir) {
  dir_t entry;
  dir_t* p;
  SdBaseFile file;
  uint32_t c;
  uint32_t cluster;
  uint32_t lbn;
  if (isOpen() || !dir || dir->isRoot() || !dir->isDir()) return false;
  vol_ = dir->vol_;
  if (!dir->seekSet(32)) return false;
  if (dir->read(&entry, sizeof(entry)) != 32) return false;
  if (entry.name[0] != '.' || entry.name[1] != '.') return false;
  cluster = entry.firstClusterLow;
  cluster |= (uint32_t)entry.firstClusterHigh << 16;
  if (cluster == 0) return openRoot(vol_);
  lbn = vol_->clusterStartBlock(cluster);
  if (!vol_->cacheRawBlock(lbn, SdVolume::CACHE_FOR_READ)) return false;

  p = &vol_->cacheBuffer_.dir[1];
  if (p->name[0] != '.' || p->name[1] != '.') return false;
  if (p->firstClusterHigh == 0 && p->firstClusterLow == 0) {
    if (!file.openRoot(dir->volume())) return false;
  }
  else if (!file.openCachedEntry(1, O_READ))
    return false;

  do {
    if (file.readDir(&entry, NULL) != 32) return false;
    c = entry.firstClusterLow;
    c |= (uint32_t)entry.firstClusterHigh << 16;
  } while (c != cluster);

  return open(&file, file.curPosition() / 32 - 1, O_READ);
}
#endif

bool SdBaseFile::openRoot(SdVolume* vol) {
  if (isOpen()) return false;

  if (vol->fatType() == 16 || (FAT12_SUPPORT && vol->fatType() == 12)) {
    type_ = FAT_FILE_TYPE_ROOT_FIXED;
    firstCluster_ = 0;
    fileSize_ = 32 * vol->rootDirEntryCount();
  }
  else if (vol->fatType() == 32) {
    type_ = FAT_FILE_TYPE_ROOT32;
    firstCluster_ = vol->rootDirStart();
    if (!vol->chainSize(firstCluster_, &fileSize_)) return false;
  }
  else
    return false;

  vol_ = vol;
  flags_ = O_READ;

  curCluster_ = curPosition_ = 0;

  dirBlock_ = dirIndex_ = 0;
  return true;
}

int SdBaseFile::peek() {
  filepos_t pos;
  getpos(&pos);
  int c = read();
  if (c >= 0) setpos(&pos);
  return c;
}

static void print2u(uint8_t v) {
  if (v < 10) MYSERIAL.write('0');
  MYSERIAL.print(v, DEC);
}

void SdBaseFile::printFatDate(uint16_t fatDate) {
  MYSERIAL.print(FAT_YEAR(fatDate));
  MYSERIAL.write('-');
  print2u(FAT_MONTH(fatDate));
  MYSERIAL.write('-');
  print2u(FAT_DAY(fatDate));
}

void SdBaseFile::printFatTime(uint16_t fatTime) {
  print2u(FAT_HOUR(fatTime));
  MYSERIAL.write(':');
  print2u(FAT_MINUTE(fatTime));
  MYSERIAL.write(':');
  print2u(FAT_SECOND(fatTime));
}

bool SdBaseFile::printName() {
  char name[FILENAME_LENGTH];
  if (!getFilename(name)) return false;
  MYSERIAL.print(name);
  return true;
}

int16_t SdBaseFile::read() {
  uint8_t b;
  return read(&b, 1) == 1 ? b : -1;
}

int16_t SdBaseFile::read(void* buf, uint16_t nbyte) {
  uint8_t* dst = reinterpret_cast<uint8_t*>(buf);
  uint16_t offset, toRead;
  uint32_t block;

  if (!isOpen() || !(flags_ & O_READ)) return -1;

  NOMORE(nbyte, fileSize_ - curPosition_);

  toRead = nbyte;
  while (toRead > 0) {
    offset = curPosition_ & 0x1FF;
    if (type_ == FAT_FILE_TYPE_ROOT_FIXED) {
      block = vol_->rootDirStart() + (curPosition_ >> 9);
    }
    else {
      uint8_t blockOfCluster = vol_->blockOfCluster(curPosition_);
      if (offset == 0 && blockOfCluster == 0) {
        if (curPosition_ == 0)
          curCluster_ = firstCluster_;
        else if (!vol_->fatGet(curCluster_, &curCluster_))
          return -1;
      }
      block = vol_->clusterStartBlock(curCluster_) + blockOfCluster;
    }
    uint16_t n = toRead;

    NOMORE(n, 512 - offset);

    if (n == 512 && block != vol_->cacheBlockNumber()) {
      if (!vol_->readBlock(block, dst)) return -1;
    }
    else {
      if (!vol_->cacheRawBlock(block, SdVolume::CACHE_FOR_READ)) return -1;
      uint8_t* src = vol_->cache()->data + offset;
      memcpy(dst, src, n);
    }
    dst += n;
    curPosition_ += n;
    toRead -= n;
  }
  return nbyte;
}

int8_t SdBaseFile::readDir(dir_t* dir, char* longFilename) {
  int16_t n;
  if (!isDir() || (0x1F & curPosition_)) return -1;

  if (longFilename != NULL) longFilename[0] = '\0';

  while (1) {

    n = read(dir, sizeof(dir_t));
    if (n != sizeof(dir_t)) return n ? -1 : 0;

    if (dir->name[0] == DIR_NAME_FREE) return 0;

    if (dir->name[0] == DIR_NAME_DELETED || dir->name[0] == '.') continue;

    if (longFilename != NULL && DIR_IS_LONG_NAME(dir)) {
      vfat_t* VFAT = (vfat_t*)dir;
      if (VFAT->firstClusterLow == 0) {
        const uint8_t seq = VFAT->sequenceNumber & 0x1F;
        if (WITHIN(seq, 1, MAX_VFAT_ENTRIES)) {
          n = (seq - 1) * (FILENAME_LENGTH);
          for (uint8_t i = 0; i < FILENAME_LENGTH; i++)
            longFilename[n + i] = (i < 5) ? VFAT->name1[i] : (i < 11) ? VFAT->name2[i - 5] : VFAT->name3[i - 11];
          if (VFAT->sequenceNumber & 0x40) longFilename[n + FILENAME_LENGTH] = '\0';
        }
      }
    }
    if (DIR_IS_FILE_OR_SUBDIR(dir)) return n;
  }
}

dir_t* SdBaseFile::readDirCache() {
  uint8_t i;
  if (!isDir()) return 0;

  i = (curPosition_ >> 5) & 0XF;

  if (read() < 0) return 0;

  curPosition_ += 31;

  return vol_->cache()->dir + i;
}

bool SdBaseFile::remove() {
  dir_t* d;
  if (!truncate(0)) return false;

  d = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
  if (!d) return false;

  d->name[0] = DIR_NAME_DELETED;

  type_ = FAT_FILE_TYPE_CLOSED;

  return vol_->cacheFlush();
  return true;
}

bool SdBaseFile::remove(SdBaseFile* dirFile, const char* path) {
  SdBaseFile file;
  return file.open(dirFile, path, O_WRITE) ? file.remove() : false;
}

bool SdBaseFile::rename(SdBaseFile* dirFile, const char* newPath) {
  dir_t entry;
  uint32_t dirCluster = 0;
  SdBaseFile file;
  dir_t* d;

  if (!(isFile() || isSubDir())) return false;

  if (vol_ != dirFile->vol_) return false;

  sync();
  d = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
  if (!d) return false;

  memcpy(&entry, d, sizeof(entry));

  d->name[0] = DIR_NAME_DELETED;

  if (isFile()) {
    if (!file.open(dirFile, newPath, O_CREAT | O_EXCL | O_WRITE)) {
      goto restore;
    }
  }
  else {
    if (!file.mkdir(dirFile, newPath, false)) {
      goto restore;
    }
    dirCluster = file.firstCluster_;
  }
  dirBlock_ = file.dirBlock_;
  dirIndex_ = file.dirIndex_;

  file.type_ = FAT_FILE_TYPE_CLOSED;

  d = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
  if (!d) return false;

  memcpy(&d->attributes, &entry.attributes, sizeof(entry) - sizeof(d->name));

  if (dirCluster) {
    uint32_t block = vol_->clusterStartBlock(dirCluster);
    if (!vol_->cacheRawBlock(block, SdVolume::CACHE_FOR_READ)) return false;
    memcpy(&entry, &vol_->cache()->dir[1], sizeof(entry));

    if (!vol_->freeChain(dirCluster)) return false;

    block = vol_->clusterStartBlock(firstCluster_);
    if (!vol_->cacheRawBlock(block, SdVolume::CACHE_FOR_WRITE)) return false;
    memcpy(&vol_->cache()->dir[1], &entry, sizeof(entry));
  }
  return vol_->cacheFlush();

restore:
  if ((d = cacheDirEntry(SdVolume::CACHE_FOR_WRITE))) {
    d->name[0] = entry.name[0];
    vol_->cacheFlush();
  }
  return false;
}

bool SdBaseFile::rmdir() {
  if (!isSubDir()) return false;

  rewind();

  while (curPosition_ < fileSize_) {
    dir_t* p = readDirCache();
    if (!p) return false;
    if (p->name[0] == DIR_NAME_FREE) break;
    if (p->name[0] == DIR_NAME_DELETED || p->name[0] == '.') continue;
    if (DIR_IS_FILE_OR_SUBDIR(p)) return false;
  }
  type_ = FAT_FILE_TYPE_NORMAL;
  flags_ |= O_WRITE;
  return remove();
}

bool SdBaseFile::rmRfStar() {
  uint32_t index;
  SdBaseFile f;
  rewind();
  while (curPosition_ < fileSize_) {
    index = curPosition_ / 32;

    dir_t* p = readDirCache();
    if (!p) return false;

    if (p->name[0] == DIR_NAME_FREE) break;

    if (p->name[0] == DIR_NAME_DELETED || p->name[0] == '.') continue;

    if (!DIR_IS_FILE_OR_SUBDIR(p)) continue;

    if (!f.open(this, index, O_READ)) return false;
    if (f.isSubDir()) {
      if (!f.rmRfStar()) return false;
    }
    else {
      f.flags_ |= O_WRITE;
      if (!f.remove()) return false;
    }
    if (curPosition_ != (32 * (index + 1))) {
      if (!seekSet(32 * (index + 1))) return false;
    }
  }
  if (!isRoot()) {
    if (!rmdir()) return false;
  }
  return true;
}

SdBaseFile::SdBaseFile(const char* path, uint8_t oflag) {
  type_ = FAT_FILE_TYPE_CLOSED;
  writeError = false;
  open(path, oflag);
}

bool SdBaseFile::seekSet(const uint32_t pos) {
  uint32_t nCur, nNew;
  if (!isOpen() || pos > fileSize_) return false;

  if (type_ == FAT_FILE_TYPE_ROOT_FIXED) {
    curPosition_ = pos;
    return true;
  }
  if (pos == 0) {
    curCluster_ = curPosition_ = 0;
    return true;
  }

  nCur = (curPosition_ - 1) >> (vol_->clusterSizeShift_ + 9);
  nNew = (pos - 1) >> (vol_->clusterSizeShift_ + 9);

  if (nNew < nCur || curPosition_ == 0)
    curCluster_ = firstCluster_;
  else
    nNew -= nCur;

  while (nNew--)
    if (!vol_->fatGet(curCluster_, &curCluster_)) return false;

  curPosition_ = pos;
  return true;
}

void SdBaseFile::setpos(filepos_t* pos) {
  curPosition_ = pos->position;
  curCluster_ = pos->cluster;
}

bool SdBaseFile::sync() {
  if (!isOpen()) goto FAIL;

  if (flags_ & F_FILE_DIR_DIRTY) {
    dir_t* d = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
    if (!d || d->name[0] == DIR_NAME_DELETED) goto FAIL;

    if (!isDir()) d->fileSize = fileSize_;

    d->firstClusterLow = firstCluster_ & 0xFFFF;
    d->firstClusterHigh = firstCluster_ >> 16;

    if (dateTime_) {
      dateTime_(&d->lastWriteDate, &d->lastWriteTime);
      d->lastAccessDate = d->lastWriteDate;
    }
    flags_ &= ~F_FILE_DIR_DIRTY;
  }
  return vol_->cacheFlush();

  FAIL:
  writeError = true;
  return false;
}

bool SdBaseFile::timestamp(SdBaseFile* file) {
  dir_t* d;
  dir_t dir;

  if (!file->dirEntry(&dir)) return false;

  if (!sync()) return false;

  d = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
  if (!d) return false;

  d->lastAccessDate = dir.lastAccessDate;
  d->creationDate = dir.creationDate;
  d->creationTime = dir.creationTime;
  d->creationTimeTenths = dir.creationTimeTenths;
  d->lastWriteDate = dir.lastWriteDate;
  d->lastWriteTime = dir.lastWriteTime;

  return vol_->cacheFlush();
}

bool SdBaseFile::timestamp(uint8_t flags, uint16_t year, uint8_t month,
                           uint8_t day, uint8_t hour, uint8_t minute, uint8_t second) {
  uint16_t dirDate, dirTime;
  dir_t* d;

  if (!isOpen()
      || year < 1980
      || year > 2107
      || month < 1
      || month > 12
      || day < 1
      || day > 31
      || hour > 23
      || minute > 59
      || second > 59) {
    return false;
  }
  if (!sync()) return false;

  d = cacheDirEntry(SdVolume::CACHE_FOR_WRITE);
  if (!d) return false;

  dirDate = FAT_DATE(year, month, day);
  dirTime = FAT_TIME(hour, minute, second);
  if (flags & T_ACCESS) {
    d->lastAccessDate = dirDate;
  }
  if (flags & T_CREATE) {
    d->creationDate = dirDate;
    d->creationTime = dirTime;
    d->creationTimeTenths = second & 1 ? 100 : 0;
  }
  if (flags & T_WRITE) {
    d->lastWriteDate = dirDate;
    d->lastWriteTime = dirTime;
  }
  return vol_->cacheFlush();
}

bool SdBaseFile::truncate(uint32_t length) {
  uint32_t newPos;
  if (!isFile() || !(flags_ & O_WRITE)) return false;

  if (length > fileSize_) return false;

  if (fileSize_ == 0) return true;

  newPos = curPosition_ > length ? length : curPosition_;

  if (!seekSet(length)) return false;

  if (length == 0) {
    if (!vol_->freeChain(firstCluster_)) return false;
    firstCluster_ = 0;
  }
  else {
    uint32_t toFree;
    if (!vol_->fatGet(curCluster_, &toFree)) return false;

    if (!vol_->isEOC(toFree)) {
      if (!vol_->freeChain(toFree)) return false;

      if (!vol_->fatPutEOC(curCluster_)) return false;
    }
  }
  fileSize_ = length;

  flags_ |= F_FILE_DIR_DIRTY;

  if (!sync()) return false;

  return seekSet(newPos);
}

int16_t SdBaseFile::write(const void* buf, uint16_t nbyte) {
  const uint8_t* src = reinterpret_cast<const uint8_t*>(buf);

  uint16_t nToWrite = nbyte;

  if (!isFile() || !(flags_ & O_WRITE)) goto FAIL;

  if ((flags_ & O_APPEND) && curPosition_ != fileSize_) {
    if (!seekEnd()) goto FAIL;
  }

  while (nToWrite > 0) {
    uint8_t blockOfCluster = vol_->blockOfCluster(curPosition_);
    uint16_t blockOffset = curPosition_ & 0x1FF;
    if (blockOfCluster == 0 && blockOffset == 0) {
      if (curCluster_ == 0) {
        if (firstCluster_ == 0) {
          if (!addCluster()) goto FAIL;
        }
        else {
          curCluster_ = firstCluster_;
        }
      }
      else {
        uint32_t next;
        if (!vol_->fatGet(curCluster_, &next)) goto FAIL;
        if (vol_->isEOC(next)) {
          if (!addCluster()) goto FAIL;
        }
        else {
          curCluster_ = next;
        }
      }
    }
    uint16_t n = 512 - blockOffset;

    NOMORE(n, nToWrite);

    uint32_t block = vol_->clusterStartBlock(curCluster_) + blockOfCluster;
    if (n == 512) {
      if (vol_->cacheBlockNumber() == block) {
        vol_->cacheSetBlockNumber(0xFFFFFFFF, false);
      }
      if (!vol_->writeBlock(block, src)) goto FAIL;
    }
    else {
      if (blockOffset == 0 && curPosition_ >= fileSize_) {
        if (!vol_->cacheFlush()) goto FAIL;
        vol_->cacheSetBlockNumber(block, true);
      }
      else {
        if (!vol_->cacheRawBlock(block, SdVolume::CACHE_FOR_WRITE)) goto FAIL;
      }
      uint8_t* dst = vol_->cache()->data + blockOffset;
      memcpy(dst, src, n);
    }
    curPosition_ += n;
    src += n;
    nToWrite -= n;
  }
  if (curPosition_ > fileSize_) {
    fileSize_ = curPosition_;
    flags_ |= F_FILE_DIR_DIRTY;
  }
  else if (dateTime_ && nbyte) {
    flags_ |= F_FILE_DIR_DIRTY;
  }

  if (flags_ & O_SYNC) {
    if (!sync()) goto FAIL;
  }
  return nbyte;

  FAIL:
  writeError = true;
  return -1;
}

#if ALLOW_DEPRECATED_FUNCTIONS
  void (*SdBaseFile::oldDateTime_)(uint16_t &date, uint16_t &time) = 0;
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

/**
 * Arduino SdFat Library
 * Copyright (C) 2009 by William Greiman
 *
 * This file is part of the Arduino Sd2Card Library
 */
