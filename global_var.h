#ifndef _H_GLOBAL_VAR
#define _H_GLOBAL_VAR

#include <hidef.h>

// 为简化程序编写而定义的类型
#define  INT8                signed char
#define  UINT8               unsigned char
#define  INT16               signed int
#define  UINT16              unsigned int
#define  INT32               signed long
#define  UINT32              unsigned long



// EEPROM Command
#define  EE_CMD_VERIFY                 0x05                // 校验EEPROM是否全部擦除
#define  EE_CMD_PROGRAM                0x20                // 编程EEPROM中的1个字（2B）
#define  EE_CMD_ERASE_SECTOR           0x40                // 擦除EEPROM中的2个字（4B）

#define  SM_CMD_CLEAR                  0x10
#define  SM_CMD_READ                   0x20
#define  SM_CMD_WRITE                  0x30

   
#define  ERE_EGTINNER_HIGH              0x01     
#define  ERE_CAN_DISCON                 0x02 
#define  ERE_EGT_DISCON                 0x04  

   
#define  ERE_STRART_TIME_LIMIT          0x01               
#define  ERE_STRART_STARTFUEL_FAIL      0x02
#define  ERE_STRART_SPEED_LOW           0x04 
#define  ERE_STRART_MAINFUEL_FAIL       0x08
#define  ERE_STRART_EGT_HIGH            0x10
#define  ERE_RUN_RPM_GET_LOW            0x20
#define  ERE_RUN_RPM_GET_HIGH           0x40
#define  ERE_RUN_EGT_HIGH               0x80
 
   
   
// address define   
#define   ID_ENGINE_ECU                 0x04
#define   ID_PLANE_CONTROL              0x01

//can frame define 
#define   FF_RemoteRequest              0x00
#define   FF_ExternalFlag               0x03

#define   FF_FrameSingle                0x01
#define   FF_FrameFirst                 0x02
#define   FF_FrameMiddle                0x03
#define   FF_FrameEnd                   0x04


//main order define
#define   FO_SelfCheckResult            0x10
#define   FO_PumpControl                0x20
#define   FO_EngineStart                0x30
#define   FO_EngineStop                 0x40
#define   FO_SpeedChange                0x50         //
#define   FO_ColdStart                  0x60
#define   FO_FakeStart                  0x70

//minir order define
#define   FO_RunningBeforeT0            0x01
#define   FO_RunningAfterT0             0x02



#define    SW_SwitchOFF                 0x10    //FREE
#define    SW_SwitchON                  0x20    //RUN
#define    SW_SwitchTest                0x30    //TEST


 // ECU AND ENGINE FLAG
#define    EF_InSelfCheck                0x10         //sw off
#define    EF_SelfCheckRegular           0x1A         //sw off
#define    EF_SelfCheckUnRegular         0x1F         //sw off

#define    EF_InEngineStart              0x30        //sw on
#define    EF_EngineStartRegular         0x3A        //sw on
#define    EF_EngineStartUnRegular       0x3F        //sw on

#define    EF_InEngineStop               0x40  
#define    EF_EngineStopRegular          0x4A     
#define    EF_EngineStopUnRegular        0x4F    

#define    EF_InSpeedChange                0x50 
#define    EF_SpeedChangeRegular           0x5A  
#define    EF_SpeedChangeUnRegular         0x5F    

#define    EF_InColdStart                  0x60    
#define    EF_ColdStartRegular             0x6A    
#define    EF_ColdStartUnRegular           0x6F     

#define    EF_InFakeStart                  0x70    
#define    EF_FakeStartRegular             0x7A    
#define    EF_FakeStartUnRegular           0x7F   

#define    EF_InAutoProtected              0x80    


#define    HS_PARAMETER1                   15
#define    HS_PARAMETER2                   273.15  
      
   
         
#endif
