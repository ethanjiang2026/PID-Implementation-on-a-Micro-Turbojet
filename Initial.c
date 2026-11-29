#include <hidef.h>      /* common defines and macros */
#include <mc9s12dg256.h>     /* derivative information */
#include "Initial.h"
#include "global_var.h" 
#include "math.h"


/********************************************************************************************************
** 函数名称: PLL_Init
** 功能描述: 使用锁相环电路倍频。4MHZ OSC 24MHZ BUS
** 输　　入: fOsc-----------使用的晶振的频率
**           fBus-----------希望倍频得到的总线频率
             fSelectPLL-----是否使用PLL电路作为时钟频率
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：无
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
// fbus = 2*fosc *(SYNR+1)/(REFDV+1)
void PLLModel_Init(UINT8 fOsc,UINT8 fBus,UINT8 fSelectPLL)
{
  
    PLLCTL &= 0xBF;                // Turn off PLL so can change freq
   //CLKSEL=0x00;
   SYNR  = 0x05;
   REFDV = 0x00;                  // fbus=24M   OSCCLK=4M
   PLLCTL |= 0x40;                // Turn on PLL
   while ((CRGFLG&0x08) == 0);    // Wait for PLLCLK to stabilize.  
   CLKSEL = 0x80;      
  
   //UINT8 temp;
   
   //PLLCTL &= 0xBF;                    // Turn off PLL so can change freq
   //temp = fBus/fOsc;
   
  // SYNR  = temp - 1;                 // PLLCLK=2*OSCCLK*(SYNR+1)/(REFDV+1)
   //REFDV = (fOsc * temp / fBus) - 1; 

   //PLLCTL |= 0x40;               
  // while ((CRGFLG&0x08) == 0);       // Wait for PLLCLK to stabilize.
   //if (fSelectPLL)  
   //   CLKSEL = 0x80;                 // select PLL as clock
}
 
void IOModel_Init(void)
{
  MODRR = 0x20;                      // port S SPI0,port H SPI1
  DDRT  = 0x3F;                     // portT0~5 output,portT6,7 input
}


/********************************************************************************************************
** 函数名称: PWM_Init
** 功能描述: 初始化SPI通讯模块
** 输　　入: polarity-----------输出极性
**           align-----------波形对齐
             startChannel-----开始通道
             endChannel-----------结束通道
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：fBus / fBaudRate 必须是2 的次方
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void PWMModel_Init(UINT8 polarity, UINT8 align, UINT8 startChannel, UINT8 endChannel)
{
  UINT8 i;
  
  PWME = 0;		                    // 禁用 所有 PWM 通道
  if (polarity)
    PWMPOL = 0xFF;
  else
    PWMPOL = 0x00;                // 所有通道 极性 低电平有效
  if (align)
    PWMCAE = 0x00;                  // 波形左对齐
  else
    PWMCAE = 0xFF; 
  
  PWMCLK   = 0x3F;		              // 时钟选择   0 1 4 5 SA  6 7 B  2 3 SB
//  PWMCLK   = 0x3D;		              // 时钟选择   1 A 0 4 5 SA  6 7 B  2 3 SB
  
  PWMPRCLK = 0x03;                 // 时钟AB 频率 A=24M/8=3MHZ,B clock=24MHz
//  PWMSCLA  = 0x96;                 // SA clk = A clk/(2*SCLa) =3MHz/300 = 10kHz chanel 0 1,4,5
//  PWMSCLA  = 0x78;                 // SA clk = A clk/(2*SCLa) =3MHz/240 = 12.5kHz chanel 0 1,4,5
  PWMSCLA  = 0x0F;                 // SA clk = A clk/(2*SCLa) =3MHz/30 = 100kHz chanel 0 1,4,5
  PWMSCLB  = 0xF0;                 // SB clk = B clk/(2*SCLb) = 24M/480 = 0.05MHz chanel 2,3
  PWMCTL   = 0x80;                  // 通道6 7 联合使用  
  
                                  //0.75/
  
//  PWMPER0 = 0xC8;				          // PWM = 10K / 200 = 50HZ
  PWMPER0 = 0xFA;				          // PWM = 100K / 250 = 400HZ
//  PWMPER1 = 0xC8;                 // 
  PWMPER1 = 0xFA;                 //  PWM = 100K / 250 = 400HZ
  PWMPER4 = 0xFA;			            //  PWM = 100K / 250 = 400HZ
  PWMPER5 = 0xFA;	                 //  PWM = 100K / 250 = 400HZ
  
  PWMPER2 = 0xFA;		
  PWMPER3 = 0xFA;				          // PWM=0.05M/250=200Hz
  	
  PWMPER6  = 0xBB;                  
  PWMPER7  = 0x80;                 // 油泵 5K PWM=24M/48000=500
	          // 
  
  PWMDTY0 = 0x00;			            
  PWMDTY1 = 0x00;				          
  PWMDTY2 = 0x00;			 	          
  PWMDTY3 = 0x00;			
  PWMDTY4 = 0x00;			            
  PWMDTY5 = 0x00;
  PWMDTY6 = 0x00;			           
  PWMDTY7 = 0x00;	
  
 // PWMDTY1 = 10;                 //定频率输出1ms
  PWMDTY1 = 110;                 //定频率输出1ms    1.04ms
  		            
  for(i=startChannel;i<= endChannel;i++)
    PWME    |= (1 << i);                // 启用所有通道 
}


/********************************************************************************************************
** 函数名称: SPI_Init
** 功能描述: 初始化SPI通讯模块
** 输　　入: fBus-----------总线频率
**           fBaudRate-----------通讯频率
             bMaster-----主
             fEdgeStyle-----------沿模式
             fFirstEdge------是否第一个沿
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：fBus / fBaudRate 必须是2 的次方
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void SPIModel_Init(UINT8 fBus, UINT8 fBaudRate, UINT8 bMaster,UINT8 fEdgeStyle,UINT8 fFirstEdge,UINT8 interruptEnable)
{
  UINT8 temp,i;
  
  DDRS = 0x80;
  MODRR= 0x20;                    // port S SPI0,port H SPI1
  
  temp = fBus/fBaudRate; 
  //SPI0BR = sqrt(temp)+1;                  // 24 / 4   == 6 M
  SPI0BR = 0x03;                               
  SPI0CR2 = 0x00;
  SPI0CR1 = 0;
  if (interruptEnable)
    SPI0CR1 |= 0x80;
  
  SPI0CR1 |= 0x40;
  
  if (bMaster)
    SPI0CR1 |= 0x10;
  if (fEdgeStyle)
    SPI0CR1 |= 0x08;
  if (fFirstEdge)
    SPI0CR1 |= 0x04;  
  
 // SPI0CR1= 0x54;
 	
 	temp = SPI0SR;
 	i = SPI0DR;
}
/********************************************************************************************************
** 函数名称: SPI_Init
** 功能描述: 初始化SPI通讯模块
** 输　　入: fBus-----------总线频率
**           fBaudRate-----------通讯频率
             bMaster-----主
             fEdgeStyle-----------沿模式
             fFirstEdge------是否第一个沿
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：fBus / fBaudRate 必须是2 的次方
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void SPI1Model_Init(UINT8 fBus, UINT8 fBaudRate, UINT8 bMaster,UINT8 fEdgeStyle,UINT8 fFirstEdge,UINT8 interruptEnable)
{
  UINT8 temp,i;
   
  DDRH = 0x08;  
  temp = fBus/fBaudRate; 
  //SPI0BR = sqrt(temp)+1;                  // 24 / 4   == 6 M
  SPI1BR = 0x03;                               
  SPI1CR2 = 0x00;
  SPI1CR1 = 0;
  if (interruptEnable)
    SPI1CR1 |= 0x80;
  SPI1CR1 |= 0x40;
  if (bMaster)
    SPI1CR1 |= 0x10;
  if (fEdgeStyle)
    SPI1CR1 |= 0x08;
  if (fFirstEdge)
    SPI1CR1 |= 0x04;  
 	temp = SPI1SR;
 	i = SPI1DR;
}
/********************************************************************************************************
** 函数名称: RTI_Init
** 功能描述: 初始化AD采样模块
** 输　　入: dataBits-----------采样精度
**           sequenceCount-----------采样序列个数
             beginChannel-----采样开始通道
             gainMode-----------采样模式
             isScan------扫描模式
             rightJustify---右对齐模式
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：如采样序列大于通道个数或者小于=0 ，则默认为8通道采样
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void RTIModel_Init(UINT8 nInterval,UINT8 enabled)
{
  RTICTL = 0x49;                  // period=250ns*2^13*10=0.02048s		 OSCCLK=4M
  CRGINT = 0x80;                  // RTI enable
  CRGFLG = 0x80; 
}

/********************************************************************************************************
** 函数名称: PulsAccum_Init
** 功能描述: 初始化AD采样模块
** 输　　入: fInitValue-----------装载初始值
**           fEventMode-----------事件模式
             fFlowInterruptEnable-----溢出中断允许否
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：如采样序列大于通道个数或者小于=0 ，则默认为8通道采样
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void PulsAccumModel_Init(UINT16 fInitValue, UINT8 fEventMode, UINT8 fFlowInterruptEnable)
{
  PACN32 = fInitValue;        //0xfffff
  if (fEventMode)
    PACTL = 0x50;                 
  if (fFlowInterruptEnable)  
    PACTL_PAOVI  = 1;              
}


/********************************************************************************************************
** 函数名称: MDC_Init
** 功能描述: 初始化AD采样模块
** 输　　入: fBus-----------总线频率
**           fFreq-----------工作频率
             timeConstant-----装载时间常数
             workType-----------1 循环工作 0 单次计数
             flowInterruptEnabled------中断允许
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：如采样序列大于通道个数或者小于=0 ，则默认为8通道采样
**
** 作　　者: 
** 日　　期:
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void MDCModel_Init(UINT8 fBus, UINT8 fFreq,UINT16 timeConstant,UINT8 workType, UINT8 flowInterruptEnabled)
{  
                                //MDC和MCCNT 为相同IO 地址，由RDMCL 决定 返回值 
  MCCTL = 0x02;                   // 24M/8 = 3MHZ;
  //MCCNT = 0xFFFF;                 //定时常数。
  MCCNT = timeConstant;
  MCCTL_MCEN = 0;
  if (workType)
    MCCTL_MODMC = 1;                //0 单此计数方式  1 循环工作方式，循环方式下 自动加载定时常数。
  else
    MCCTL_MODMC = 0; 
  MCCTL_RDMCL = 0;                //0 返回MDC当前值  1 返回MCCNT重新加载常数。
  if (flowInterruptEnabled)   
    MCCTL_MCZI = 1;                 //中断允许
  else
    MCCTL_MCZI = 0;
  MCCTL_MCEN = 1;                 //MCEN =0 时，MDC被复位为0xFFFF,以免计数器在启动的初期至位中断标志
                                  //MCEN =1 时，MDC 开始进行递减计数
}


/********************************************************************************************************
** 函数名称: SCI_Init
** 功能描述: 初始化AD采样模块
** 输　　入: sBaudRate-----------总线频率
**           checkType-----------工作频率
             interuptMode-----装载时间常数
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：如采样序列大于通道个数或者小于=0 ，则默认为8通道采样
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/

           //(0x0D,0,0x2c)
void SCIModel_Init(UINT16 sBaudRate,UINT8 checkType, UINT8 interuptMode)
{
  UINT8 temp;
  
  SCI0BDL = 0x0D;	
  SCI0BDH = 0x00;                 // trans baud rate =24000000/16/BR=115200
  SCI0CR1 = 0x00;	                // one start, 8 data bits,one stop, no parity
  SCI0CR2 = 0x2C;	                // Enable Receiver Full Interrupt, enable  receiver and transmitter
  temp    = SCI0SR1;
}

/********************************************************************************************************
** 函数名称: CAN0_Init
** 功能描述: 初始化AD采样模块
** 输　　入: sBaudRate-----------总线频率
**           checkType-----------工作频率
             interuptMode-----装载时间常数
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：如采样序列大于通道个数或者小于=0 ，则默认为8通道采样
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void CAN0Model_Init(void) 
{
   
  CAN0CTL0 = 0x01;         /* CANCTL0: INITRQ=1 */
  while(!CAN0CTL1_INITAK)  /* Wait for init acknowledge */
  {          
  }
  /*CANCTL1:CANE=1,CLKSRC=1,LOOPB=0,LISTEN=0,BORM=0,WUPM=1,SLPAK=0,INITAK=1*/
  CAN0CTL1 = 0xC1;
  CAN0BTR0 = 0x01;       //1tq 2 prescal       24M/2 = 12M /12TQ =1MBR
  CAN0BTR1 = 0x27;      // 1sample  3seg2 8seg1
  
  CAN0IDAC = 0x00;
 
 
 
 
 
  CAN0IDAR0 = 0x14;
  CAN0IDAR1 = 0x38;        // 001 11 000  only extend
  CAN0IDAR2 = 0x40;        // 010 00 000
  CAN0IDAR3 = 0x00;
  
  CAN0IDMR0 = 0x00;
  CAN0IDMR1 = 0x00;       //
  CAN0IDMR2 = 0x1F;
  CAN0IDMR3 = 0xFE;
  
  
  CAN0IDAR4 = 0x14;
  CAN0IDAR5 = 0x38;        //only extend
  CAN0IDAR6 = 0x40;
  CAN0IDAR7 = 0x00;
  
  CAN0IDMR4 = 0x00;
  CAN0IDMR5 = 0x00;//0xE7;
  CAN0IDMR6 = 0x1F;
  CAN0IDMR7 = 0xFE;
  
  
  
  CAN0CTL0 = 0x00; 
  while(CAN0CTL1_INITAK)   //waiting for asy
  {
  }
  CAN0CTL0 = 0x04;
  CAN0RIER = 0x03;    //enable rx full overrun error interrup
  CAN0TIER = 0x00;    //disable tx interrup
}    

/********************************************************************************************************
** 函数名称: EEPROMModel_Init
** 功能描述: 初始化AD采样模块
** 输　　入: sBaudRate-----------总线频率
**           checkType-----------工作频率
             interuptMode-----装载时间常数
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：如采样序列大于通道个数或者小于=0 ，则默认为8通道采样
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/

void EEPROMModel_Init(void) 
{
   ECLKDIV = 0x13;      //freq 200khz
   ESTAT_PVIOL = 0x01;  //write 1 clear pviol erorr flag
   ESTAT_ACCERR = 0x01; //write 1 clear access erorr flag;
   ECNFG_CCIE = 0x00;   //command complete interrup disable
   ECNFG_CBEIE = 0x00;  //command buffer empty interrupt disable
   EPROT_EPOPEN = 0x01; // not protect
   EPROT_EPDIS  = 0x01; //protect disable 
}

void FLASHModel_Init(void) 
{
  // FCLKDIV = 0x13;   //freq 200khz
  // FSTAT_PVIOL = 0x01;  //write 1 clear pviol erorr flag
  // FSTAT_ACCERR = 0x01;
 //  FCNFG_CCIE = 0x00;   //command complete interrup disable
  // FCNFG_CBEIE = 0x00;  //command buffer empty interrupt disable 
}