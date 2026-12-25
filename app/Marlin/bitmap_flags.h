#ifndef _BITMAP_FLAGS_H_
#define _BITMAP_FLAGS_H_

#include "macros.h"

FORCE_INLINE void bitmap_clear(unsigned int bits[16], const uint8_t x, const uint8_t y) { CBI(bits[y], x); }
FORCE_INLINE void bitmap_set(unsigned int bits[16], const uint8_t x, const uint8_t y) { SBI(bits[y], x); }
FORCE_INLINE bool is_bitmap_set(unsigned int bits[16], const uint8_t x, const uint8_t y) { return TEST(bits[y], x); }

#endif
