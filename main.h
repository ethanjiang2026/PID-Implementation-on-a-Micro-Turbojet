#ifndef _H_MAIN
#define _H_MAIN

//�ϴ�������Ϣ��ŵ�ַ
#define  EE_ADDR_LastRunInfo_allRunTime            (volatile UINT16 *)0x0400 
#define  EE_ADDR_LastRunInfo_startRunTime          (volatile UINT16 *)0x0402 
#define  EE_ADDR_LastRunInfo_RunFlag               (volatile UINT16 *)0x0404 
#define  EE_ADDR_LastRunInfo_reasonForStop         (volatile UINT16 *)0x0406 
#define  EE_ADDR_LastRunInfo_RPMChangeCount        (volatile UINT16 *)0x0408 
#define  EE_ADDR_LastRunInfo_maxTempratureInRun    (volatile UINT16 *)0x040A 
#define  EE_ADDR_LastRunInfo_tempratureWhenStart   (volatile UINT16 *)0x040C 
#define  EE_ADDR_LastRunInfo_maxRPM                (volatile UINT16 *)0x040E
#define  EE_ADDR_LastRunInfo_maxPumpPWM            (volatile UINT16 *)0x0410
#define  EE_ADDR_LastRunInfo_maxRPMSet             (volatile UINT16 *)0x0412
#define  EE_ADDR_LastRunInfo_RunAfterT0            (volatile UINT16 *)0x0414

typedef struct 
{
  UINT16 allRunTime;             //�ܹ���ʱ��
  UINT16 startRunTime;           //�𶯹���ʱ��
  UINT8  RunFlag;                //ʵ�鵽���ĸ��׶�
  UINT16 reasonForStop;          //ͣ��ԭ��
  UINT8  RPMChangeCount;         //����ɺ�ת�ٵ��ڴ���
  INT16  maxTempratureInRun;     //���й��������β���¶�
  INT16  tempratureWhenStart;    //��ʱ�����¶�      
  UINT16 maxRPM;                 //�ﵽ�����ת��
  UINT16 maxPumpPWM;             //�����ͱ���� 
  UINT16 maxRPMSet;              //max set rpm 
  UINT8  IsRunAfterT0;           //�Ƿ����
}TLastRunInfo;


//������Ϣ��ŵ�ַ
#define  EE_ADDR_SelfInfo_mYear                   (volatile UINT16 *)0x0420 
#define  EE_ADDR_SelfInfo_mMonth                  (volatile UINT16 *)0x0422 
#define  EE_ADDR_SelfInfo_mDay                    (volatile UINT16 *)0x0424 
#define  EE_ADDR_SelfInfo_versionSoftware         (volatile UINT16 *)0x0426 
#define  EE_ADDR_SelfInfo_versionHardware         (volatile UINT16 *)0x0428 
#define  EE_ADDR_SelfInfo_orderBatch              (volatile UINT16 *)0x042A 
#define  EE_ADDR_SelfInfo_orderSort               (volatile UINT16 *)0x042C 
#define  EE_ADDR_SelfInfo_gnTimeForWorking        (volatile UINT16 *)0x042E 
#define  EE_ADDR_SelfInfo_gnTimeForStartIn        (volatile UINT16 *)0x0430
#define  EE_ADDR_SelfInfo_gnCountForStart         (volatile UINT16 *)0x0432
typedef struct 
{
  UINT16      mYear;             //�������
  UINT8       mMonth;            //�����·�
  UINT8       mDay;              //��������
  UINT16      versionSoftware;   //�����汾 
  UINT16      versionHardware;   //Ӳ���汾 
  UINT16      orderBatch;        //�������κ�
  UINT16      orderSort;         //����˳���
  UINT16      gnTimeForWorking;  //�������ϵ����ʱ�����������λΪ����)
  UINT16      gnTimeForStartIn;  //����������״̬���ڷ�������״̬������ʱ�䣨��λΪ:��
  UINT16      gnCountForStart;   //���������ڵ��������� 
}TSelfInfo;

//����������ŵ�ַ
#define  EE_ADDR_SelfProtectConfig_maxRPMAllowed            (volatile UINT16 *)0x0440 
#define  EE_ADDR_SelfProtectConfig_maxRPMAvaliable          (volatile UINT16 *)0x0442 
#define  EE_ADDR_SelfProtectConfig_minRPMInRuntime          (volatile UINT16 *)0x0444 
#define  EE_ADDR_SelfProtectConfig_maxRPMDistance           (volatile UINT16 *)0x0446 
#define  EE_ADDR_SelfProtectConfig_maxTempratureInstart     (volatile UINT16 *)0x0448 
#define  EE_ADDR_SelfProtectConfig_maxTempratureInRuntime   (volatile UINT16 *)0x044A
#define  EE_ADDR_SelfProtectConfig_minTempratureInStop      (volatile UINT16 *)0x044C
#define  EE_ADDR_SelfProtectConfig_maxPlugPump              (volatile UINT16 *)0x044E
#define  EE_ADDR_SelfProtectConfig_minPlugPump              (volatile UINT16 *)0x0450
#define  EE_ADDR_SelfProtectConfig_maxErrorTimer            (volatile UINT16 *)0x0452
#define  EE_ADDR_SelfProtectConfig_maxCANDisTimer           (volatile UINT16 *)0x0454
typedef struct 
{
  UINT16 maxRPMAllowed;          //���������ת��
  UINT16 maxRPMAvaliable;        //���ṩ�����ת��
  UINT16 minRPMInRuntime;        //����ɺ���������Сת��
  UINT16 MaxSpeedPercentage;     //1000
  UINT16 MinSpeedPercentage;     //0
  UINT16 maxRPMDistance;          //20000
  INT16  maxTempratureInstart;   //�𶯹�������������������¶�
  INT16  maxTempratureInRuntime; //����ɺ���������������¶�
  INT16  maxTempratureInner;     // 60
  INT16  minTempratureInStop;    //ͣ������ֹͣ�������䴵����С�¶�
  UINT16 maxPlugPump;            //����������ͱ����ռ�ձ� �������𷢶�����
  UINT16 minPlugPump;            //��������С�ͱ����ռ�ձ� ��С����ȼ��
  UINT16 maxEngineErrorCounter;    //�������������ʱ��     about 2 sec
  UINT16 maxEngineNoErrorCounter;  
  UINT16 maxCANDisconnectTime;    //allow max disconnect time about 2 sec 
} TSelfProtectConfig;

//�𶯲�����ŵ�ַ
#define  EE_ADDR_SelfStartConfig_maxTimeForStart            (volatile UINT16 *)0x0460 
#define  EE_ADDR_SelfStartConfig_plugIgniterStart           (volatile UINT16 *)0x0462 
#define  EE_ADDR_SelfStartConfig_plugIgniterFinall          (volatile UINT16 *)0x0464 
#define  EE_ADDR_SelfStartConfig_hotTimeIgniter             (volatile UINT16 *)0x0466 
#define  EE_ADDR_SelfStartConfig_plugStarterOn              (volatile UINT16 *)0x0468 
#define  EE_ADDR_SelfStartConfig_plugPumpOn                 (volatile UINT16 *)0x046A 
#define  EE_ADDR_SelfStartConfig_plugPumpSencondOn          (volatile UINT16 *)0x046C 
#define  EE_ADDR_SelfStartConfig_plugPumpThirdOn            (volatile UINT16 *)0x0494

#define  EE_ADDR_SelfStartConfig_timeForIgnition            (volatile UINT16 *)0x046E 
#define  EE_ADDR_SelfStartConfig_plugStarterAfterIgnition   (volatile UINT16 *)0x0470
#define  EE_ADDR_SelfStartConfig_stepPumpIncreaseBefore     (volatile UINT16 *)0x0472
#define  EE_ADDR_SelfStartConfig_stepTimePumpIncreaseBefore (volatile UINT16 *)0x0474
#define  EE_ADDR_SelfStartConfig_stepPumpIncreaseAfter      (volatile UINT16 *)0x0476
#define  EE_ADDR_SelfStartConfig_stepTimePumpIncreaseAfter  (volatile UINT16 *)0x0478
#define  EE_ADDR_SelfStartConfig_timeDelayForCalibration    (volatile UINT16 *)0x047A 
#define  EE_ADDR_SelfStartConfig_RPMStartIgnition           (volatile UINT16 *)0x047C 
#define  EE_ADDR_SelfStartConfig_RPMForStopIgniter          (volatile UINT16 *)0x047E 
#define  EE_ADDR_SelfStartConfig_RPMForStopStarter          (volatile UINT16 *)0x0480 
#define  EE_ADDR_SelfStartConfig_RPMForStartChangePump      (volatile UINT16 *)0x0482 
#define  EE_ADDR_SelfStartConfig_RPMForSatrtCalibration     (volatile UINT16 *)0x0484
#define  EE_ADDR_SelfStartConfig_RPMForIdle                 (volatile UINT16 *)0x0486
#define  EE_ADDR_SelfStartConfig_minRPMInIgnition           (volatile UINT16 *)0x0488
#define  EE_ADDR_SelfStartConfig_risenTemprature            (volatile UINT16 *)0x048A
//ת�ٲ���������ŵ�ַ
#define  EE_ADDR_SpeedGetInfo_gnPulseConst                  (volatile UINT16 *)0x0490
#define  EE_ADDR_SpeedGetInfo_gnPulseCountInOneCircle       (volatile UINT16 *)0x0492
typedef struct 
{
  UINT8 maxTimeForStart;            //���ʱ�� �ⶨ30S
  UINT8 plugIgniterStart;           //�����������ռ�ձ� 10%
  UINT8 plugIgniterFinall;          //�������������ռ�ձ� 100%
  UINT8 hotTimeIgniter;             //�����Ԥ��ʱ�� 50/10 = 5��
  UINT8 plugStarterOn;              //���ʱ�𶯵��ռ�ձ� 10%    �����ʱ��ͬʱ�����ͷ�
  UINT8 plugPumpOn;                 //���ʱ���ͱ�ռ�ձ�1 
  UINT8 plugPumpSencondOn;          //���ʱ���ͱ�ռ�ձ�2 
  UINT8 plugPumpThirdOn;            //���ʱ���ͱ�ռ�ձ�3    
  UINT8 timeForIgnition;            //���ʱ��  
  UINT8 plugStarterAfterIgnition;   //����жϳɹ����𶯵����תռ�ձ�,ͬʱ�����ͷ�
  UINT8 stepPumpIncreaseBefore;     //���ɹ����ͱ�������1
  UINT8 stepTimePumpIncreaseBefore; //���ɹ����ͱ����Ӳ���1
  UINT8 stepPumpIncreaseAfter;      //���ɹ����ͱ�������2
  UINT8 stepTimePumpIncreaseAfter;  //���ɹ����ͱ����Ӳ���2
  UINT8 timeDelayForCalibration;    //�궨ʱ��
  
  UINT16 RPMStartIgnition;          //�ܿ�ʼ��������ת��  
  UINT16 RPMForStopIgniter;         //���ɹ��󣬹رյ��ϵͳ��Ӧ�ôﵽ�ķ�����ת�� 
  UINT16 RPMForStopStarter;         //���ɹ���ֹͣ�𶯵����ת��Ӧ�ôﵽ�ķ�����ת�� 
  UINT16 RPMForStartChangePump;     //���ɹ����𶯹�����ȼ�͹����ı�ת��
  UINT16 RPMForSatrtCalibration;    //��ʼ�궨ת��
  UINT16 RPMForIdle;                 //����ת��
  UINT16 minRPMInIgnition;          //����ڼ䣬ֹͣ�𶯵����������Сת��  
  INT16  risenTemprature;           //���ɹ��¶������ж�
  
  
} TSelfStartConfig;

typedef struct 
{
  UINT16 RPMForColdStart;            //
  UINT16 RPMForSpeedChange;          //40000
  UINT16 RPMForStable;              //�ȶ�ת��
  UINT16 PumpOutWhenError;          //ת�ٲ����쳣����ͱÿ��Ƶ�ѹ  
  UINT16 RPMDecForTProtected;       //running  T protected  
  
  
  UINT8 TimeDelayForSpeedChange;
  UINT8 TimeDelayForColdStart;
  UINT8 TimeDelayForFakeStart_P;
  UINT8 PWMForColdStart;
  UINT8 PWMForFakeStart;
  UINT8 PWMForStarterInit;
} TAdditionTestConfig;

typedef struct 
{
  UINT8  gfHeight;                  //��ǰ�߶�
  UINT8  gfMa;                      //��ǰ�ٶ� 
  UINT16 gfEngineRPMGet;            //��ǰ����ת��
  
  INT16  gfEngineEGTGet;            //��ǰ���������¶�
  INT16  gfEngineINTGet;            //��ǰ���������¶� 
  INT16  gfECUInnerTemp;            //ECU�ڲ��¶�
  
  
  UINT8  gbEngineSwitchOn;          // too many RunFlag 
             
  UINT8  gnEngineRunFlag;           //��ǰ��������״̬
  UINT8  gbIsRunBeforeT0;           // ������Ҫ�̶�  T0ǰ ��   can only before change to after 
  
  UINT8  gbProtectedCountInRun;
  UINT16 gbEngineHaveError;         //������Ҫ�����Ĵ���     ���λ  
  UINT16 gbEngineErrorTemp; 
  UINT16 gnEngineErrorCounter;      //��������ʱ
  UINT16 gnEngineNoErrorCounter;
  
  
  
  UINT16 gnWorkingTime;             //����������ʱ�����
  UINT16 gnStartTime;               //��������������״̬ʱ����� 
} TSelfRunInfo;

typedef struct 
{
  
    
  INT16   gnPumpPWMIncreaseCal;       //����ȼ�͵����ͱ�ռ�ձ�����
  UINT16  gnPumpPWMChangeCounter;     //ȼ�͵��ڼ�����
  UINT16  gnPumpPWMOutIdel;           // RECORD MIN IDEL OUT 
  UINT16  gnEngineRPMSet;             // RECORD RPM NEEDED
  UINT16  gnPumpPWMOutCurrent;        //actual output ��ǰ�ͱ����ֵ
  
  float   Parameter_P;               // p
  float   Parameter_I;               // i
  float   Parameter_D;               // d
  
  INT16   Ek_0;                      // �������
  INT16   Ek_1;                      // �ϴ����
  INT16   Ek_2;                      // ���ϴ����
  
  UINT16  maxPlugPump;                 // MAX PLUG PUMP ALLOWED IN THIS CAL
  UINT16  minPlugPump;                 // MIN PLUG PUMP ALLOWED IN THIS CAL
} TPumpAdjustInfo;

typedef struct 
{
  UINT8   gnRxdCnt;                 //     : 0;             // �����ѽ��շ���ͨѶЭ�����ݸ���
  UINT8   gnSCI0_RxBuf[5];          //     = {0,0,0,0,0,0};   // ���ڽ��������ڴ滺��
  UINT8   gbCanRxdData;             //     = 0;             // �����Ƿ�ʼ�������ݱ�־
  UINT8   gbCanProcessMessage;      //     = 0;             // �ܷ񴦴���������Ϣ
} TSCI0ReciveInfo;

 typedef struct 
 {
    UINT8   gbCanProcessMessage;    //0x10 yes 0x00 no
    UINT8   gbReciveCounter;        //disconnect counter
    UINT8   gnSourceDeviceID;
    UINT8   gnTargetDeviceID;
    UINT8   gnFrameSteady;
    UINT8   gnExternFlag;      //always 00011000
    UINT8   gnFrameOrder;
    UINT16  gnFrameCounter;
    UINT8   gnRemoteRequest;     //always 0
    UINT8   gnFrameDataLength;   //always 8
    UINT8   gnCAN0_ReciveBuf[8];
 } TCAN0ReciveInfo;
 
 
 typedef struct 
 {
   UINT8   gnSourceDeviceID;    //ecu always 4  global define
   UINT8   gnTargetDeviceID;
   UINT8   gnFrameSteady;
   UINT8   gnExternFlag;      //always 00011000
   UINT8   gnFrameOrder;
   UINT16  gnFrameCounter;
   UINT8   gnRemoteRequest;     //0
   UINT8   gnFrameDataLength;
   UINT8   gnCAN0_SendBuf[8];
 } TCAN0SendInfo;
 

typedef struct 
{
  UINT8   gbCanCalSpeed;//            = 0     //�ܷ���㷢����ת��
  UINT16  gnPulseConst;//             = 512;  //ת�ٲ�������
  UINT16  gnPulseCount;//             = 1;    //������Ҫ��������������
  UINT8   gnPulseCountInOneCircle;//  = 7;    //������ת��ϵͳҶƬ����
  UINT8   gnStartPulseArrive;//       = 0;    //ͬ�����嵽���
  UINT8   gnModuleFlowCount;//        = 0;    //MDC�������
  UINT8   gnAlreadyFlowCount;//       = 0;    //ͬ�����嵽��ʱ��MDC�Ѿ��������
  UINT16  gnModuleCurrentValue;//     = 0;    //��ǰMDC��ֵ
  UINT8   gnEngineRPMCount;                //��ǰ�Ѳɼ�ת�ٸ���
  UINT16  gnEngineRPMArray[5];             ///��ǰ���ֵ�ת�����飬���ϸ���������ת�������˲� 
  INT16   gnEngineEGTArray[5];             //�������¶�����
  INT16   gnEngineINTArray[5];             //�����¶�����
  INT16   gnECUInTempArray[5];             //�ڲ��¶�����
   
} TSpeedGetInfo;




typedef struct 
{
  UINT8   gnCurrentStep;            //��ǰ��������  
  UINT16  tempTemprature;      
  UINT16  gnStartCounter;           //�𶯼���
  UINT16  gnStartCommCounter;       //��ͨ�ü�����
} TSelfStartInfo;















#endif
