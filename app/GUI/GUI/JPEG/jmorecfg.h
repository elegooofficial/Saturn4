





















#define BITS_IN_JSAMPLE  8











#define MAX_COMPONENTS  4
















#if BITS_IN_JSAMPLE == 8



  typedef unsigned char JSAMPLE;
  #define GETJSAMPLE(value)  ((int) (value))
  #define MAXJSAMPLE	255
  #define CENTERJSAMPLE	128
#elif BITS_IN_JSAMPLE == 12



  typedef short JSAMPLE;
  #define GETJSAMPLE(value)  ((int) (value))
  #define MAXJSAMPLE	4095
  #define CENTERJSAMPLE	2048
#endif








typedef short JCOEF;








typedef unsigned char JOCTET;
#define GETJOCTET(value)  (value)










typedef unsigned char UINT8;


typedef unsigned short UINT16;

typedef short INT16;

typedef long INT32;








typedef unsigned int JDIMENSION;

#define JPEG_MAX_DIMENSION  65500L










#define METHODDEF(type)		static type

#define LOCAL(type)		static type

#define GLOBAL(type)		type

#define EXTERN(type)		extern type








#define JMETHOD(type,methodname,arglist)  type (*methodname) arglist








#ifdef NEED_FAR_POINTERS
#define FAR  far
#else
#define FAR
#endif









#ifndef HAVE_BOOLEAN
typedef int boolean;
#endif
#ifndef FALSE
#define FALSE	0
#endif
#ifndef TRUE
#define TRUE	1
#endif









#ifdef JPEG_INTERNALS
#define JPEG_INTERNAL_OPTIONS
#endif

#ifdef JPEG_INTERNAL_OPTIONS














#define  DCT_ISLOW_SUPPORTED
#define  DCT_IFAST_SUPPORTED
#ifdef DCT_FLOAT_SUPPORTED
  #undef   DCT_FLOAT_SUPPORTED
#endif



#ifdef C_ARITH_CODING_SUPPORTED
  #undef  C_ARITH_CODING_SUPPORTED
#endif
#define C_MULTISCAN_FILES_SUPPORTED
#define C_PROGRESSIVE_SUPPORTED
#define ENTROPY_OPT_SUPPORTED








#define INPUT_SMOOTHING_SUPPORTED



#ifdef D_ARITH_CODING_SUPPORTED
  #undef  D_ARITH_CODING_SUPPORTED
#endif
#define D_MULTISCAN_FILES_SUPPORTED
#define D_PROGRESSIVE_SUPPORTED
#ifdef SAVE_MARKERS_SUPPORTED
  #undef  SAVE_MARKERS_SUPPORTED
#endif
#ifdef BLOCK_SMOOTHING_SUPPORTED
  #undef  BLOCK_SMOOTHING_SUPPORTED
#endif
#ifdef IDCT_SCALING_SUPPORTED
  #undef  IDCT_SCALING_SUPPORTED
#endif
#ifdef UPSAMPLE_SCALING_SUPPORTED
  #undef  UPSAMPLE_SCALING_SUPPORTED
#endif
#define UPSAMPLE_MERGING_SUPPORTED
#define QUANT_1PASS_SUPPORTED
#define QUANT_2PASS_SUPPORTED



















#define RGB_RED		0
#define RGB_GREEN	1
#define RGB_BLUE	2
#define RGB_PIXELSIZE	3









#ifndef INLINE
#ifdef __GNUC__
#define INLINE __inline__
#endif
#ifndef INLINE
#define INLINE
#endif
#endif







#ifndef MULTIPLIER
#define MULTIPLIER  int
#endif










#ifndef FAST_FLOAT
#define FAST_FLOAT  float
#endif

#endif
