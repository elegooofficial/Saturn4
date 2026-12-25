




#ifndef OPCODE_H
#define OPCODE_H
#if defined(__cplusplus)
extern "C" { 
#endif






#define  UNKNOWN    0x00
#define  TRST       0x01
#define  ON         0x02
#define  OFF        0x03
#define  STATE      0x04
#define  ENDIR      0x05
#define  ENDDR      0x06
#define  FREQUENCY  0x07
#define  HZ         0x08
#define  TDR        0x09
#define  AJE_TIR    0x0A
#define  HDR        0x0B
#define  HIR        0x0C
#define  SDR        0x0D
#define  SIR        0x0E
#define  AJE_TDI    0x0F
#define  TDO        0x10
#define  AJE_MASK   0x11
#define  SMASK      0x12
#define  RUNTEST    0x13
#define  TCK        0x14
#define  ENDCMD     0x15
#define  LEFTPAREN  0x16
#define  CONTINUE   0x17
#define  WAIT       0x18
#define  XSDR       0x19
#define  XTDI       0x1A
#define  XTDO       0x1B
#define  RSDR       0x1C
#define  HEADER     0x20
#define  COMMENT    0x21
#define  SETFLOW    0x22
#define  RESETFLOW  0x23
#define  LOOP		0x24
#define  ENDLOOP	0x25
#define  RMASK      0x26


#define  FILECRC    0x61
#define  MEM        0x62
#define  ENDFILE    0x7F
#define  BEGINLINE  0x5E
#define  ENDLINE    0x24


#define  AJE_RESET  0x00
#define  IDLE       0x01
#define  IRSHIFT    0x02
#define  DRSHIFT    0x03
#define  DRPAUSE    0x04
#define  IRPAUSE    0x05
#define  DRSELECT	0x06
#define  IRSELECT	0x07
#define  DRCAPTURE  0x08
#define  IRCAPTURE  0x09
#define  DREXIT1	0x10
#define  IREXIT1    0x11
#define  DREXIT2    0x12
#define  IREXIT2    0x13
#define  DRUPDATE	0x14
#define  IRUPDATE   0x15



#define  INTEL_PRGM 0x0001
#define  CASCADE    0x0002
#define  REPEATLOOP 0x0008
#define  SHIFTRIGHT 0x0080
#define  SHIFTLEFT  0x0100
#define  VERIFYUES  0x0200



#define  VENDOR     0x56
#define  ANLOGIC    0x01
#define  XILINX     0x02
#define  ALTERA     0x03
#define  LATTICE    0x04


#define  COMP_MODE  0xF1
#define  FULL_MODE  0xF2


#define  BYPASS     0xFF
#define  SAMPLE     0x05
#define  IDCODE_PUB 0x06
#define	 IDCODE_PUB_2   0xE0


#define LINE_MAX_SIZE   1000
#define DATA_MAX_SIZE   300


#define AJE_OK                       0
#define AJE_WARNING                 -1
#define AJE_ERROR                   -2
#define AJE_FILE_OPEN_FAIL          -6
#define AJE_FILE_INVALID            -7
#define AJE_INVALID_COMMAND         -10
#define AJE_INVALID_VALUE           -11
#define AJE_INVALID_TAP_STATE       -12
#define AJE_CHIP_VALIDATION_FAIL    -13
#define AJE_TRANSFER_FAIL           -16
#define AJE_VERIFY_FAIL             -17


enum TAP_STATE {
    TAP_RESET	= 0,
    TAP_IDLE = 1,
    TAP_DRSELECT = 2,
    TAP_DRCAPTURE = 3,
    TAP_DRSHIFT = 4,
    TAP_DREXIT1 = 5,
    TAP_DRPAUSE = 6,
    TAP_DREXIT2 = 7,
    TAP_DRUPDATE = 8,
    TAP_IRSELECT = 9,
    TAP_IRCAPTURE = 10,
    TAP_IRSHIFT = 11,
    TAP_IREXIT1 = 12,
    TAP_IRPAUSE = 13,
    TAP_IREXIT2 = 14,
    TAP_IRUPDATE = 15,
};
#if defined(__cplusplus)
} 
#endif

#endif
