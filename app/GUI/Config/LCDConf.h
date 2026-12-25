


















#ifndef LCDCONF_H
#define LCDCONF_H







#if defined(__cplusplus)
	extern "C" {
#endif

#define LCD_XSIZE      (320)
#define LCD_YSIZE      (480)


#define LCD_BITSPERPIXEL (16)

#define LCD_CONTROLLER -1
#define LCD_SWAP_RB    1










#define LCD_READ_MEM(Off)            *((U16*)         (0xc00000+(((U32)(Off))<<1)))
#define LCD_WRITE_MEM(Off,data)      *((U16*)         (0xc00000+(((U32)(Off))<<1)))=data
#define LCD_READ_REG(Off)            *((volatile U16*)(0xc1ffe0+(((U16)(Off))<<1)))
#define LCD_WRITE_REG(Off,data)      *((volatile U16*)(0xc1ffe0+(((U16)(Off))<<1)))=data








#define LCD_REG0  (0)

#define LCD_REG1  (0x23)                                                   \
                                                                           \
                                                                          \
                 |(1<<2)

#define LCD_REG2 ((3<<6)                                         \
                 |(1<<5)                                         \
                 |(1<<4)                                                                    \
                 |(0<<3)                                                                         \
                 |(0<<2)                                                                          \
                 |(0<<1)                                                                \
                 |(0<<0))
                 
#define LCD_REG3                                                              \
                  (0<<7)                                                                            \
                 |(0<<3)                                                                       \
                 |(0<<2)                                                                  \
                 |(3<<0)

#define LCD_REG4 (LCD_XSIZE/8-1)
#define LCD_REG5 ((LCD_YSIZE-1)&255)
#define LCD_REG6 ((LCD_YSIZE-1)>>8)
#define LCD_REG7 (0)
#define LCD_REG8 (31)
#define LCD_REG9 (0)
#define LCD_REGA (0)
#define LCD_REGB (0)
#define LCD_REGC (0)
#define LCD_REGD (0)

#define LCD_REG12 (LCD_BITSPERPIXEL*(LCD_VXSIZE-LCD_XSIZE)/16)
#define LCD_REG13 LCD_REG5
#define LCD_REG14 LCD_REG6

#define LCD_REG1B (0)
#define LCD_REG1C (0x78)








#if !LCD_SWAP_BYTE_ORDER
  #define LCD_WRITE_REGLH(Adr, d0, d1) LCD_WRITE_REG(Adr, ((d0)<<8) | (d1))
#else
  #define LCD_WRITE_REGLH(Adr, d0, d1) LCD_WRITE_REG(Adr, ((d1)<<8) | (d0))
#endif  

#define LCD_INIT_CONTROLLER()     LCD_Initializtion();


#if defined(__cplusplus)
  }
#endif

#endif


