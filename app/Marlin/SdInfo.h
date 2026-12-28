#ifndef _SDINFO_H_
#define _SDINFO_H_

#include <stdint.h>

uint8_t const CMD0 = 0x00,
              CMD8 = 0x08,
              CMD9 = 0x09,
              CMD10 = 0x0A,
              CMD12 = 0x0C,
              CMD13 = 0x0D,
              CMD17 = 0x11,
              CMD18 = 0x12,
              CMD24 = 0x18,
              CMD25 = 0x19,
              CMD32 = 0x20,
              CMD33 = 0x21,
              CMD38 = 0x26,
              CMD55 = 0x37,
              CMD58 = 0x3A,
              ACMD23 = 0x17,
              ACMD41 = 0x29;

uint8_t const R1_READY_STATE = 0x00;
uint8_t const R1_IDLE_STATE = 0x01;
uint8_t const R1_ILLEGAL_COMMAND = 0x04;
uint8_t const DATA_START_BLOCK = 0xFE;
uint8_t const STOP_TRAN_TOKEN = 0xFD;
uint8_t const WRITE_MULTIPLE_TOKEN = 0xFC;
uint8_t const DATA_RES_MASK = 0x1F;
uint8_t const DATA_RES_ACCEPTED = 0x05;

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
  unsigned char mdt_year_low : 4;
  unsigned char always1 : 1;
  unsigned char crc : 7;
} cid_t;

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
  unsigned char read_blk_misalign : 1;
  unsigned char write_blk_misalign : 1;
  unsigned char read_bl_partial : 1;
  unsigned char c_size_mid;
  unsigned char vdd_r_curr_max : 3;
  unsigned char vdd_r_curr_min : 3;
  unsigned char c_size_low : 2;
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
  unsigned char read_blk_misalign : 1;
  unsigned char write_blk_misalign : 1;
  unsigned char read_bl_partial : 1;
  unsigned char reserved3 : 2;
  unsigned char c_size_high : 6;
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

union csd_t {
  csd1_t v1;
  csd2_t v2;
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
 * Arduino Sd2Card Library
 * Copyright (C) 2009 by William Greiman
 *
 * This file is part of the Arduino Sd2Card Library
 */
