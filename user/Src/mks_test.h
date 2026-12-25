
#ifndef __MKS_TEST_H_
#define __MKS_TEST_H_
#ifdef __cplusplus
 extern "C" {
#endif



bool mksEeprom_test();   
bool mksSSD2828Test(void);
bool mksW25Q64Test(void);
bool mksSdCardTest();
void mksUSBTest();
void mksHardwareTest();
void mksStepperTest();
extern void draw_Hardwaretest();
extern void Clear_Hardwaretest();

#ifdef __cplusplus
}
#endif

#endif
