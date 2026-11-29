#ifndef _H_INITIAL
#define _H_INITIAL

#include "global_var.h"

void PLLModel_Init(UINT8 fOsc,UINT8 fBus,UINT8 fSelectPLL);
void IOModel_Init(void);
void PWMModel_Init(UINT8 polarity, UINT8 align, UINT8 startChannel, UINT8 endChannel);
void SPIModel_Init(UINT8 fBus, UINT8 fBaudRate, UINT8 bMaster,UINT8 fEdgeStyle,UINT8 fFirstEdge,UINT8 interruptEnable);
void SPI1Model_Init(UINT8 fBus, UINT8 fBaudRate, UINT8 bMaster,UINT8 fEdgeStyle,UINT8 fFirstEdge,UINT8 interruptEnable);
void RTIModel_Init(UINT8 nInterval,UINT8 enabled);
void PulsAccumModel_Init(UINT16 fInitValue, UINT8 fEventMode, UINT8 fFlowInterruptEnable);
void MDCModel_Init(UINT8 fBus, UINT8 fFreq,UINT16 timeConstant,UINT8 workType, UINT8 flowInterruptEnabled);
void SCIModel_Init(UINT16 sBaudRate,UINT8 checkType, UINT8 interuptMode);
void CAN0Model_Init(void); 
void EEPROMModel_Init(void);
void FLASHModel_Init(void);


#endif