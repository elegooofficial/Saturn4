#ifndef __QRENCODE_H
#define __QRENCODE_H

#ifndef FALSE
#define FALSE	0
#endif
#ifndef TRUE
#define TRUE	1
#endif


#define min(a,b)	(((a) < (b)) ? (a) : (b))

#define QR_LEVEL_L	0
#define QR_LEVEL_M	1
#define QR_LEVEL_Q	2
#define QR_LEVEL_H	3


#define QR_MODE_NUMERAL		0
#define QR_MODE_ALPHABET	1
#define QR_MODE_8BIT		2
#define QR_MODE_KANJI		3
#define QR_MODE_CHINESE		4









#define QR_VRESION_S	0 
#define QR_VRESION_M	1 
#define QR_VRESION_L	2 

#define QR_MARGIN	4
#define	QR_VER1_SIZE	21

#define MAX_ALLCODEWORD		400
#define MAX_DATACODEWORD	 400
#define MAX_CODEBLOCK		153
#define MAX_MODULESIZE		21










extern int m_nSymbleSize;
extern BYTE m_byModuleData[MAX_MODULESIZE][MAX_MODULESIZE];

typedef struct 
{
	u16 ncRSBlock;
	u16 ncAllCodeWord;
	u16 ncDataCodeWord;
}RS_BLOCKINFO;
typedef struct 
{
	u16 nVersionNo;
	u16 ncAllCodeWord;

	u16 ncDataCodeWord[4];
	u16 ncAlignPoint;
	u16 nAlignPoint[6];

	RS_BLOCKINFO RS_BlockInfo1[4];
	RS_BLOCKINFO RS_BlockInfo2[4];
}QR_VERSIONINFO;

#if defined(__cplusplus)
extern "C" {
#endif

bool EncodeData(char *lpsSource);

int GetEncodeVersion(int nVersion, char *lpsSource, int ncLength);

int EncodeSourceData(char *lpsSource, int ncLength, int nVerGroup);

int GetBitLength(BYTE nMode, int ncData, int nVerGroup);

int SetBitStream(int nIndex, WORD wData, int ncData);

bool IsNumeralData(unsigned char c);
bool IsAlphabetData(unsigned char c);
bool IsKanjiData(unsigned char c1, unsigned char c2);
bool IsChineseData(unsigned char c1, unsigned char c2);
	
BYTE AlphabetToBinaly(unsigned char c);
WORD KanjiToBinaly(WORD wc);
WORD ChineseToBinaly(WORD wc);
void GetRSCodeWord(BYTE *lpbyRSWork, int ncDataCodeWord, int ncRSCodeWord);

void FormatModule(void);

void SetFunctionModule(void);
void SetFinderPattern(int x, int y);
void SetAlignmentPattern(int x, int y);
void SetVersionPattern(void);
void SetCodeWordPattern(void);
void SetMaskingPattern(int nPatternNo);
void SetFormatInfoPattern(int nPatternNo);
int CountPenalty(void);
void Print_2DCode(void);
#if defined(__cplusplus)
}
#endif

#endif
