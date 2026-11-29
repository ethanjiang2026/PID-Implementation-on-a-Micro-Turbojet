/********************************************************************************************************
**************文件名称：main.c
**************产品名称：ECU-1涡喷发动机电子控制器一体化软件
**************硬件平台：FREESCALE/NXP MC9S12DG256 + MAX31855
**************软件版本：Version 3.00（整体运行与全功能部件测试融合版）
**
** 一、涡喷整体运行功能
**   1. 完成上电初始化、自检、地面自动启动、转级和闭环转速调节；
**   2. 完成正常停车、异常保护停车、冷吹和假开车流程；
**   3. 采集发动机转速、Tt4、Tt1及ECU内部温度，并记录运行和故障信息；
**   4. 典型工作流程：自检 -> 启动 -> 转级 -> 转速控制 -> 停车。
**
** 二、部件测试功能
**   1. PWM0点火头测试：占空比、持续时间、参数设置和状态查询；
**   2. PWM1启动电机测试：目标电压、软启动、限时运行、转速监测和状态查询；
**   3. PWM67共用油泵测试：脉宽限制、单独运行以及与电磁阀联合运行；
**   4. PWM2主油路阀、PWM3点火油路阀、PWM4启动油路阀的单阀及连续联合测试；
**   5. 两路MAX31855热电偶采样、五点去极值滤波和实时数据上报。
**
** 三、运行模式互锁
**   1. 发动机停机时才允许启动部件测试；测试期间暂停发动机运行、判断和保护状态机；
**   2. 发动机运行时拒绝测试启动/停止等执行器控制命令，只允许测试状态查询；
**   3. 测试期间收到发动机流程切换命令时，先安全关闭全部测试输出，再进入整体运行模式；
**   4. 转速、温度采集及CAN状态上报为两种模式共用的监测服务，不直接驱动执行器。
**
** 四、通信及工程说明
**   1. CAN通信统一采用UnifiedContinuousFuelValveTest.c的1Mbps配置、请求过滤、应答ID和实时页格式；
**   2. 发动机流程命令使用0x10～0x70，部件测试命令使用0x80～0x85；旧SCI源码保留但不初始化；
**   3. 本文件由Sources/main.c与UnifiedContinuousFuelValveTest.c融合生成；
**   4. 用本文件替换工程中的Sources/main.c，继续保留Initial.c、Start12.c、datapage.c及相关头文件；
**   5. 不要同时编译原main.c或UnifiedContinuousFuelValveTest.c，以免main函数和中断向量重复。
********************************************************************************************************/
#include <hidef.h>             //常规库函数定义单元
#include "Initial.h"           //硬件初始化单元
#include "global_var.h"        //数据类型定义单元
#include "main.h"
#include "pump_pid.h"
#include "math.h"
#include <mc9s12dg256.h>        //芯片定义单元

#pragma LINK_INFO DERIVATIVE "mc9s12dg256"


TLastRunInfo        LastRunInfo;               
TSelfInfo           SelfInfo;
TSelfProtectConfig  SelfProtectConfig;
TSelfStartConfig    SelfStartConfig;
TAdditionTestConfig AdditionTestConfig;
TSelfRunInfo        SelfRunInfo;
TSCI0ReciveInfo     SCI0ReciveInfo;
TSpeedGetInfo       SpeedGetInfo;
TSelfStartInfo      SelfStartInfo;
TPumpAdjustInfo     PumpAdjustInfo;
TCAN0ReciveInfo     CAN0ReciveInfo;
TCAN0SendInfo       CAN0SendInfo;

// 子程序
void InitHardWare(void);
void InitParamater(void);
void PWMChannelOut(UINT8 channel,UINT8 hPercent,UINT8 lPercent);

//地面启动、停止函数
void EngineStartOnGround(void);
void EngineStop(void);

//异常判断函数
void EngineErrorJudge(void);
//保护处理函数 
void EngineRunProtected(void);
//保护处理函数 
void EngineRunLogic(void);
                          
//物理转速控制调节函数
void ControlModelCalStep(INT16 *step, UINT16 *interval); 
//速度高度修正函数
float  HeightMaForPumpOut();
//转级命令处理函数
void EngineSpeedChange(void);
//冷吹处理函数
void EngineColdStart(void);
//假开车处理函数
void EngineFakeStart(void);
//自检处理函数
void EngineSelfCheck(void);

//串口  CAN口通讯函数
void SCI0_SendMessage(UINT8 nFlag);
void SCI0_ProcessMessages(void);
void CAN0_ProcessFrame(void); 
void CAN0_SendFrame(void);

//测量函数
void EngineSpeedGet(void);
UINT16 Sort16(UINT16 X[],UINT8 N);
INT16 ISort16(INT16 X[],UINT8 N);
void EngineGetEGT(INT16 *Tt4,INT16 *Tt1,INT16 *TtIn);

//EEPROM 操作函数
void EraseEEPROM(volatile UINT16 *nAddr, UINT16 bEraseSector);
void WriteToEEPROM(volatile UINT16 *nAddr, UINT16 nData);
UINT16 ReadFromEEPROM(volatile UINT16 *nAddr);

//struct process procedure
void LastRunInfoMethod(UINT8 method);
void SelfInfoMethod(UINT8 method);
void SelfProtectConfigMethod(UINT8 method);
void SelfStartConfigMethod(UINT8 method);

/********************************************************************************************************
** 一体化说明：
** 1. 保留原涡喷启动、转级、调速、保护、停车、冷吹及假开车流程。
** 2. 集成点火头、启动电机、共用油泵、三路电磁阀和热电偶测试功能。
** 3. CAN物理配置、请求过滤、测试应答ID和实时页均采用
**    UnifiedContinuousFuelValveTest.c 的通信设置。
** 4. 发动机运行与部件测试互斥；发动机运行时拒绝测试启动命令。
********************************************************************************************************/
/*==================== 一体化运行/测试模式仲裁 ====================*/
#define INTEGRATED_MODE_ENGINE          0U
#define INTEGRATED_MODE_COMPONENT_TEST 1U
volatile UINT8 gIntegratedMode = INTEGRATED_MODE_ENGINE;
#define CMD_IGNITION_CIRCUIT        0x81U  /* PWM3点火电磁阀。 */
#define CMD_START_CIRCUIT           0x82U  /* PWM4启动电磁阀。 */
#define CMD_MAIN_CIRCUIT            0x84U  /* PWM2主油路电磁阀。 */
#define CMD_IGNITER                  0x80U  /* PWM0点火头。 */
#define CMD_STARTER_MOTOR            0x85U  /* PWM1启动电机。 */

/*==================== CAN动作、状态、结果和故障 ====================*/
#define CAN_ACTION_STOP             0x00U
#define CAN_ACTION_START_COMBINED   0x01U
#define CAN_ACTION_QUERY            0x02U
#define CAN_ACTION_START_PUMP_ONLY  0x03U
#define CAN_ACTION_START_VALVE_ONLY 0x04U
#define CAN_ACTION_START_CONTINUOUS 0x05U
#define CAN_ACTION_START            0x01U
#define CAN_ACTION_SET_CONFIG       0x03U
#define CAN_ACTION_QUERY_CONFIG     0x04U
#define CAN_REALTIME_MARKER         0x10U
#define CAN_THERMOCOUPLE_MARKER     0x11U
#define CAN_DATA_LENGTH             8U
#define CAN_REALTIME_PERIOD_MS      100U
#define IGNITER_REALTIME_OFFSET_MS  25U
#define STARTER_REALTIME_OFFSET_MS  50U

/*==================== 点火头参数 ====================*/
#define IGNITER_DEFAULT_DUTY        60U
#define IGNITER_DEFAULT_TIME_MS     2000U
#define IGNITER_MAX_DUTY_DEFAULT    60U
#define IGNITER_MAX_TIME_DEFAULT_MS 10000U
#define DUTY_ABSOLUTE_MAX           100U

/*==================== 启动电机与转速参数 ====================*/
#define STARTER_STATE_IDLE          0x00U
#define STARTER_STATE_RAMPING       0x01U
#define STARTER_STATE_RUNNING       0x02U
#define STARTER_DEFAULT_MV          2500U
#define STARTER_MIN_ACTIVE_MV       2200U
#define STARTER_MAX_MV              36000U
#define STARTER_DEFAULT_TIME_MS     3000U
#define STARTER_MIN_TIME_MS         100U
#define STARTER_MAX_TIME_MS         10000U
#define STARTER_RAMP_TIME_MS        500U
#define STARTER_STANDBY_COUNTS      110U
#define PWM_PERIOD_COUNTS           250U
#define SPEED_PULSES_PER_REV        1U
#define SPEED_SAMPLE_PERIOD_MS      250U
#define SPEED_HISTORY_SIZE          4U
#define SPEED_REPORT_SCALE_RPM      10U
#define SPEED_REPORT_MAX_RPM        2550U

#define STARTER_FAULT_NONE          0x00U
#define STARTER_FAULT_CAN_ERROR     0x01U
#define STARTER_FAULT_RX_OVERFLOW   0x02U
#define STARTER_FAULT_INVALID_STATE 0x03U

#if SPEED_PULSES_PER_REV == 0U
#error SPEED_PULSES_PER_REV must be greater than zero
#endif

/*==================== MAX31855热电偶采样 ====================*/
#define THERMOCOUPLE_SAMPLE_PERIOD_MS 100U
#define THERMOCOUPLE_FILTER_SIZE      5U
#define THERMOCOUPLE_SPI_TIMEOUT      500U
#define THERMOCOUPLE_DISCONNECTED_C   2047

#define TEST_STATE_IDLE             0x00U
#define TEST_STATE_PUMP_STABILIZING 0x01U
#define TEST_STATE_PUMP_ONLY        0x03U
#define TEST_STATE_VALVE_ONLY       0x04U
#define TEST_STATE_VALVE_HOLD_OPEN  0x05U

#define CAN_RESULT_OK               0x00U
#define CAN_RESULT_INVALID          0x01U
#define CAN_RESULT_LIMITED          0x02U

#define TEST_FAULT_NONE             0x00U
#define TEST_FAULT_CAN              0x01U
#define TEST_FAULT_ILLEGAL_STATE    0x02U

/*==================== 油泵和时间参数 ====================*/
#define PUMP_COUNTS_PER_US          24U
#define PUMP_STANDBY_US             800U
#define PUMP_DEFAULT_US             1200U
#define PUMP_MIN_US                 800U
#define PUMP_MAX_US                 1900U
#define DEFAULT_STABILIZE_MS        500U
#define MAX_STABILIZE_MS            10000U
#define DEFAULT_VALVE_HOLD_MS       5000U
#define MAX_VALVE_HOLD_MS           60000U
#define DEFAULT_PUMP_ONLY_MS        5000U
#define VALVE_ONLY_PHASE_TIME_MS    500U  /* 单阀每个关闭/打开/关闭阶段均为500ms。 */
#define VALVE_ONLY_TEST_CYCLES      5U    /* 单阀固定产生5次清晰的吸合动作。 */

#define VALVE_ONLY_PHASE_PRE_CLOSE  0U
#define VALVE_ONLY_PHASE_OPEN       1U
#define VALVE_ONLY_PHASE_POST_CLOSE 2U

/*==================== 当前运行状态 ====================*/
volatile UINT8  gTestState = TEST_STATE_IDLE;
volatile UINT8  gSelectedCommand = 0U;       /* 当前测试的是0x81、0x82还是0x84。 */
volatile UINT8  gTargetValveChannel = 0U;    /* 2=主阀，3=点火阀，4=启动阀。 */
volatile UINT8  gTargetValveOpen = 0U;       /* 软件命令状态，不是机械阀位反馈。 */
volatile UINT8  gTestFault = TEST_FAULT_NONE;
volatile UINT16 gStateRemainingMs = 0U;
volatile UINT16 gPumpCommandUs = PUMP_STANDBY_US;
volatile UINT16 gRequestedValveHoldMs = DEFAULT_VALVE_HOLD_MS;
volatile UINT8  gValveOnlyPhase = VALVE_ONLY_PHASE_PRE_CLOSE;
volatile UINT8  gValveOnlyCycleCount = 0U;

/*==================== CAN接收、应答和实时页缓冲 ====================*/
volatile UINT8  gCanRxPending = 0U;
volatile UINT8  gCanRxData[CAN_DATA_LENGTH];
volatile UINT16 gCanRxFrameCounter = 0U;
volatile UINT8  gCanTxPending = 0U;
volatile UINT8  gCanTxCommand = 0U;
volatile UINT8  gCanTxAction = 0U;
volatile UINT8  gCanTxResult = 0U;
volatile UINT16 gCanTxFrameCounter = 0U;
volatile UINT16 gCanRealtimeFrameCounter = 0U;
static UINT16 gCanRealtimeTimerMs = 0U;

/*==================== 热电偶运行数据 ====================*/
static INT16 gTt4Samples[THERMOCOUPLE_FILTER_SIZE];
static INT16 gTt1Samples[THERMOCOUPLE_FILTER_SIZE];
static INT16 gTtInSamples[THERMOCOUPLE_FILTER_SIZE];
static UINT8 gThermocoupleSampleCount = 0U;
static UINT16 gThermocoupleSampleTimerMs = 0U;
static UINT8 gThermocoupleRealtimePending = 0U;
volatile INT16 gEngineEgtC = THERMOCOUPLE_DISCONNECTED_C;
volatile INT16 gSecondThermocoupleC = THERMOCOUPLE_DISCONNECTED_C;
volatile INT16 gEcuInternalTemperatureC = THERMOCOUPLE_DISCONNECTED_C;

/*==================== 点火头运行数据 ====================*/
UINT8  gIgniterDefaultDuty = IGNITER_DEFAULT_DUTY;
UINT16 gIgniterDefaultDurationMs = IGNITER_DEFAULT_TIME_MS;
UINT8  gIgniterMaxDuty = IGNITER_MAX_DUTY_DEFAULT;
UINT16 gIgniterMaxTimeMs = IGNITER_MAX_TIME_DEFAULT_MS;
volatile UINT8  gIgniterOn = 0U;
volatile UINT8  gIgniterDuty = 0U;
volatile UINT16 gIgniterRemainingMs = 0U;
volatile UINT8  gIgniterCanErrorFlag = 0U;

/*==================== 启动电机与M68010转速运行数据 ====================*/
volatile UINT8  gStarterState = STARTER_STATE_IDLE;
volatile UINT8  gStarterFault = STARTER_FAULT_NONE;
volatile UINT16 gStarterTargetVoltageMv = 0U;
volatile UINT16 gStarterTargetDutyCounts = 0U;
volatile UINT16 gStarterAppliedDutyCounts = STARTER_STANDBY_COUNTS;
volatile UINT16 gStarterRemainingMs = 0U;
volatile UINT16 gStarterRampElapsedMs = 0U;
volatile UINT16 gMotorSpeedRpm = 0U;
volatile UINT16 gSpeedLastPulseCount = 0U;
volatile UINT16 gSpeedSampleTimerMs = 0U;
UINT16 gSpeedPulseHistory[SPEED_HISTORY_SIZE];
UINT8  gSpeedHistoryIndex = 0U;
UINT8  gSpeedHistoryCount = 0U;
static UINT16 gIgniterRealtimeTimerMs = IGNITER_REALTIME_OFFSET_MS;
static UINT16 gStarterRealtimeTimerMs = STARTER_REALTIME_OFFSET_MS;

static void SafeOutputs_PreClock(void);
static UINT8 Clock_Init(void);
static void PWM_Init(void);
static void Thermocouple_Init(void);
static UINT8 CAN0_Init(void);
static UINT8 IsSupportedCommand(UINT8 command);
static UINT8 SelectTargetValve(UINT8 command);
static UINT16 ReadLe16(UINT8 lowIndex);
static UINT16 Pump_LimitPulseUs(UINT16 pulseUs);
static void Pump_SetPulseUs(UINT16 pulseUs);
static void AllValves_Close(void);
static void TargetValve_Set(UINT8 open);
static void UnusedValves_KeepClosed(void);
static void SafeOutputs_Init(void);
static void ContinuousTest_StopAll(void);
static void ContinuousTest_Start(UINT8 command, UINT16 pumpPulseUs,
                                 UINT16 stabilizeMs, UINT16 valveHoldMs);
static void ContinuousTest_StartPumpOnly(UINT16 pumpPulseUs, UINT16 testTimeMs);
static void ContinuousTest_StartValveOnly(UINT8 command);
static void ContinuousTest_ReportFault(UINT8 faultCode);
static void ContinuousTest_TimeTask1ms(void);
static UINT8 SPI0_ReadByte(UINT8 *value);
static UINT8 SPI1_ReadByte(UINT8 *value);
static INT16 Thermocouple_DecodeIntegerC(UINT16 rawValue, UINT8 shift);
static void Thermocouple_Read(INT16 *tt4, INT16 *tt1, INT16 *ttIn);
static INT16 Thermocouple_FilterFive(const INT16 samples[]);
static void Thermocouple_TimeTask1ms(void);
static void Igniter_SetDutyPercent(UINT8 dutyPercent);
static void Igniter_Start(UINT8 dutyPercent, UINT16 durationMs);
static void Igniter_Stop(void);
static void Igniter_TimeTask1ms(void);
static void Igniter_SetConfig(UINT8 defaultDuty, UINT16 defaultDurationMs,
                              UINT8 maxDuty, UINT16 maxTimeMs);
static void SpeedSensor_Init(void);
static void SpeedSensor_TimeTask1ms(void);
static UINT8 SpeedSensor_GetReportValue(void);
static UINT16 StarterMotor_MvToDutyCounts(UINT16 voltageMv);
static UINT8 StarterMotor_DutyToPercent(UINT16 dutyCounts);
static void StarterMotor_SetDutyCounts(UINT16 dutyCounts);
static UINT16 StarterMotor_LimitTimeMs(UINT16 testTimeMs);
static void StarterMotor_Stop(void);
static void StarterMotor_Start(UINT16 voltageMv, UINT16 testTimeMs);
static void StarterMotor_ReportFault(UINT8 faultCode);
static void StarterMotor_TimeTask1ms(void);
static UINT8 CAN0_SendStatus(UINT8 command, UINT8 action,
                            UINT8 result, UINT16 frameCounter);
static UINT8 CAN0_SendFuelStatus(UINT8 command, UINT8 action,
                                UINT8 result, UINT16 frameCounter);
static UINT8 CAN0_SendIgniterStatus(UINT8 action, UINT8 result, UINT16 frameCounter);
static UINT8 CAN0_SendStarterStatus(UINT8 action, UINT8 result, UINT16 frameCounter);
static UINT8 CAN0_SendRealtime(void);
static UINT8 CAN0_SendThermocoupleRealtime(void);
static UINT8 CAN0_SendIgniterRealtime(void);
static UINT8 CAN0_SendStarterRealtime(void);
static void CAN0_QueueStatus(UINT8 command, UINT8 action, UINT8 result);
static void CAN0_ServicePendingStatus(void);
static void CAN0_ServiceRealtime1ms(void);
static void CAN0_ServiceThermocoupleRealtime(void);
static void CAN0_ProcessIgniterCommand(void);
static void CAN0_ProcessStarterCommand(void);
static void CAN0_ProcessCommand(void);

/********************************************************************************************************
** 函数名称: Clock_Init
** 功能描述: 使用4MHz外部晶振建立24MHz总线时钟。
********************************************************************************************************/
static void SafeOutputs_PreClock(void)
{
  PWME = 0x00U;
  PWMDTY0 = 0U;
  PWMDTY1 = 0U;
  PWMDTY2 = 0U;
  PWMDTY3 = 0U;
  PWMDTY4 = 0U;
  PWMDTY5 = 0U;
  PWMDTY6 = 0U;
  PWMDTY7 = 0U;
}

static UINT8 Clock_Init(void)
{
  UINT16 timeout = 65535U;
  PLLCTL &= 0xBF;
  SYNR = 0x05;
  REFDV = 0x00;
  PLLCTL |= 0x40;
  while (((CRGFLG & 0x08U) == 0U) && (timeout > 0U))
    timeout--;
  if (timeout == 0U)
    return 0U;
  CLKSEL = 0x80;
  return 1U;
}

/********************************************************************************************************
** 函数名称: PWM_Init
** 功能描述: 统一配置PWM0～PWM7；启动电机进入44%待机，其余执行器保持安全输出。
********************************************************************************************************/
static void PWM_Init(void)
{
  PWME = 0x00;
  PWMPOL = 0xFF;
  PWMCAE = 0x00;
  PWMCLK = 0x3F;
  PWMPRCLK = 0x03;
  PWMSCLA = 0x0F;
  PWMSCLB = 0xF0;
  PWMCTL = 0x80;              /* PWM6/7级联成16位油泵通道。 */

  PWMPER0 = 0xFA;
  PWMPER1 = 0xFA;
  PWMPER2 = 0xFA;
  PWMPER3 = 0xFA;
  PWMPER4 = 0xFA;
  PWMPER5 = 0xFA;
  PWMPER6 = 0xBB;
  PWMPER7 = 0x80;             /* PWMPER67=48000，即500Hz、2ms周期。 */

  PWMDTY0 = 0;
  PWMDTY1 = STARTER_STANDBY_COUNTS;
  PWMDTY2 = 0;
  PWMDTY3 = 0;
  PWMDTY4 = 0;
  PWMDTY5 = 0;
  PWMDTY6 = 0;
  PWMDTY7 = 0;
  PWME = 0xFF;
}

/********************************************************************************************************
** 函数名称: Thermocouple_Init
** 功能描述: 沿用原主控工程的SPI0/PTS7与SPI1/PTH3硬件映射初始化MAX31855。
********************************************************************************************************/
static void Thermocouple_Init(void)
{
  UINT8 index;
  UINT8 dummy;

  PTS_PTS7 = 1;                 /* 先释放两片MAX31855，避免初始化时误选中。 */
  PTH_PTH3 = 1;
  DDRS = 0x80;
  DDRH = 0x08;
  MODRR = 0x20;                 /* Port S=SPI0，Port H=SPI1。 */

  SPI0BR = 0x03;
  SPI0CR2 = 0x00;
  SPI0CR1 = 0x54;               /* SPI使能、主机、第一边沿采样，无中断。 */
  dummy = SPI0SR;
  dummy = SPI0DR;

  SPI1BR = 0x03;
  SPI1CR2 = 0x00;
  SPI1CR1 = 0x54;
  dummy = SPI1SR;
  dummy = SPI1DR;
  (void)dummy;

  for (index = 0U; index < THERMOCOUPLE_FILTER_SIZE; index++)
  {
    gTt4Samples[index] = THERMOCOUPLE_DISCONNECTED_C;
    gTt1Samples[index] = THERMOCOUPLE_DISCONNECTED_C;
    gTtInSamples[index] = THERMOCOUPLE_DISCONNECTED_C;
  }
}

/* 每次传输都单独复位超时计数；超时后由调用者释放片选并使用2047哨兵。 */
static UINT8 SPI0_ReadByte(UINT8 *value)
{
  UINT16 timeout = THERMOCOUPLE_SPI_TIMEOUT;
  UINT8 status;

  SPI0DR = 0x01;
  while ((SPI0SR_SPIF == 0) && (timeout > 0U))
    timeout--;
  if (SPI0SR_SPIF == 0)
    return 0U;

  status = SPI0SR;
  *value = SPI0DR;
  (void)status;
  return 1U;
}

static UINT8 SPI1_ReadByte(UINT8 *value)
{
  UINT16 timeout = THERMOCOUPLE_SPI_TIMEOUT;
  UINT8 status;

  SPI1DR = 0x01;
  while ((SPI1SR_SPIF == 0) && (timeout > 0U))
    timeout--;
  if (SPI1SR_SPIF == 0)
    return 0U;

  status = SPI1SR;
  *value = SPI1DR;
  (void)status;
  return 1U;
}

/* 原程序只保留整数摄氏度：热电偶高16位右移4，冷端低16位右移8。 */
static INT16 Thermocouple_DecodeIntegerC(UINT16 rawValue, UINT8 shift)
{
  UINT16 magnitude;

  if ((rawValue & 0x8000U) == 0U)
    return (INT16)(rawValue >> shift);

  magnitude = (UINT16)((UINT16)(~rawValue) + 1U);
  magnitude = (UINT16)(magnitude >> shift);
  return (INT16)(-(INT16)magnitude);
}

/********************************************************************************************************
** 函数名称: Thermocouple_Read
** 功能描述: SPI0读取Tt4和冷端温度；SPI1读取Tt1。通信失败时写入2047。
********************************************************************************************************/
static void Thermocouple_Read(INT16 *tt4, INT16 *tt1, INT16 *ttIn)
{
  UINT8 byte0;
  UINT8 byte1;
  UINT8 byte2;
  UINT8 byte3;
  UINT16 rawValue;

  *tt4 = THERMOCOUPLE_DISCONNECTED_C;
  *tt1 = THERMOCOUPLE_DISCONNECTED_C;
  *ttIn = THERMOCOUPLE_DISCONNECTED_C;

  PTS_PTS7 = 0;
  if (SPI0_ReadByte(&byte0) && SPI0_ReadByte(&byte1) &&
      SPI0_ReadByte(&byte2) && SPI0_ReadByte(&byte3))
  {
    rawValue = ((UINT16)byte0 << 8) | (UINT16)byte1;
    *tt4 = Thermocouple_DecodeIntegerC(rawValue, 4U);
    rawValue = ((UINT16)byte2 << 8) | (UINT16)byte3;
    *ttIn = Thermocouple_DecodeIntegerC(rawValue, 8U);
  }
  PTS_PTS7 = 1;

  PTH_PTH3 = 0;
  if (SPI1_ReadByte(&byte0) && SPI1_ReadByte(&byte1))
  {
    rawValue = ((UINT16)byte0 << 8) | (UINT16)byte1;
    *tt1 = Thermocouple_DecodeIntegerC(rawValue, 4U);
  }
  PTH_PTH3 = 1;
}

/* 5个样本完整排序，去掉最大/最小后取中间3个平均值。 */
static INT16 Thermocouple_FilterFive(const INT16 samples[])
{
  INT16 sorted[THERMOCOUPLE_FILTER_SIZE];
  INT16 temp;
  UINT8 index;
  UINT8 compare;

  for (index = 0U; index < THERMOCOUPLE_FILTER_SIZE; index++)
    sorted[index] = samples[index];

  for (index = 0U; index < (THERMOCOUPLE_FILTER_SIZE - 1U); index++)
  {
    for (compare = (UINT8)(index + 1U); compare < THERMOCOUPLE_FILTER_SIZE; compare++)
    {
      if (sorted[index] > sorted[compare])
      {
        temp = sorted[index];
        sorted[index] = sorted[compare];
        sorted[compare] = temp;
      }
    }
  }

  return (INT16)(((signed long)sorted[1] +
                  (signed long)sorted[2] +
                  (signed long)sorted[3]) / 3L);
}

static void Thermocouple_TimeTask1ms(void)
{
  INT16 tt4;
  INT16 tt1;
  INT16 ttIn;

  if (gThermocoupleSampleTimerMs < THERMOCOUPLE_SAMPLE_PERIOD_MS)
    gThermocoupleSampleTimerMs++;
  if (gThermocoupleSampleTimerMs < THERMOCOUPLE_SAMPLE_PERIOD_MS)
    return;
  gThermocoupleSampleTimerMs = 0U;

  Thermocouple_Read(&tt4, &tt1, &ttIn);
  gTt4Samples[gThermocoupleSampleCount] = tt4;
  gTt1Samples[gThermocoupleSampleCount] = tt1;
  gTtInSamples[gThermocoupleSampleCount] = ttIn;
  gThermocoupleSampleCount++;
  if (gThermocoupleSampleCount < THERMOCOUPLE_FILTER_SIZE)
    return;

  gEngineEgtC = Thermocouple_FilterFive(gTt4Samples);
  gSecondThermocoupleC = Thermocouple_FilterFive(gTt1Samples);
  gEcuInternalTemperatureC = Thermocouple_FilterFive(gTtInSamples);

  /* 保留原主控选择规则：Tt4断开则用Tt1；两路有效时使用较高值。 */
  if (gEngineEgtC == THERMOCOUPLE_DISCONNECTED_C)
    gEngineEgtC = gSecondThermocoupleC;
  else if ((gSecondThermocoupleC != THERMOCOUPLE_DISCONNECTED_C) &&
           (gSecondThermocoupleC != 0) &&
           (gSecondThermocoupleC > gEngineEgtC))
    gEngineEgtC = gSecondThermocoupleC;

  gThermocoupleSampleCount = 0U;
  gThermocoupleRealtimePending = 1U;
}

static UINT8 IsSupportedCommand(UINT8 command)
{
  return (command == CMD_IGNITER) ||
         (command == CMD_IGNITION_CIRCUIT) ||
         (command == CMD_START_CIRCUIT) ||
         (command == CMD_MAIN_CIRCUIT) ||
         (command == CMD_STARTER_MOTOR);
}

/********************************************************************************************************
** 函数名称: SelectTargetValve
** 功能描述: 把CAN Byte0翻译成唯一允许动作的电磁阀PWM通道。
********************************************************************************************************/
static UINT8 SelectTargetValve(UINT8 command)
{
  if (command == CMD_IGNITION_CIRCUIT)
    gTargetValveChannel = 3U;
  else if (command == CMD_START_CIRCUIT)
    gTargetValveChannel = 4U;
  else if (command == CMD_MAIN_CIRCUIT)
    gTargetValveChannel = 2U;
  else
  {
    gTargetValveChannel = 0U;
    return 0U;
  }

  gSelectedCommand = command;
  return 1U;
}

static UINT16 ReadLe16(UINT8 lowIndex)
{
  return (UINT16)gCanRxData[lowIndex] |
         ((UINT16)gCanRxData[(UINT8)(lowIndex + 1U)] << 8);
}

static UINT16 Pump_LimitPulseUs(UINT16 pulseUs)
{
  if (pulseUs < PUMP_MIN_US)
    return PUMP_MIN_US;
  if (pulseUs > PUMP_MAX_US)
    return PUMP_MAX_US;
  return pulseUs;
}

static void Pump_SetPulseUs(UINT16 pulseUs)
{
  pulseUs = Pump_LimitPulseUs(pulseUs);
  gPumpCommandUs = pulseUs;
  PWMDTY67 = (UINT16)(pulseUs * PUMP_COUNTS_PER_US);
}

/* 安全停止第一步：同时截断启动、点火和主油路。 */
static void AllValves_Close(void)
{
  PWMDTY2 = 0;
  PWMDTY3 = 0;
  PWMDTY4 = 0;
  gTargetValveOpen = 0U;
}

/* 根据当前Byte0只控制一个目标阀；开=PWMDTYx等于PWMPERx，关=0。 */
static void TargetValve_Set(UINT8 open)
{
  switch (gTargetValveChannel)
  {
    case 2U:
      PWMDTY2 = open ? PWMPER2 : 0;
      break;
    case 3U:
      PWMDTY3 = open ? PWMPER3 : 0;
      break;
    case 4U:
      PWMDTY4 = open ? PWMPER4 : 0;
      break;
    default:
      open = 0U;
      break;
  }
  gTargetValveOpen = open ? 1U : 0U;
}

/* 每毫秒关闭两个非目标阀，避免切换测试后残留上一条油路。 */
static void UnusedValves_KeepClosed(void)
{
  if (gTargetValveChannel != 2U)
    PWMDTY2 = 0;
  if (gTargetValveChannel != 3U)
    PWMDTY3 = 0;
  if (gTargetValveChannel != 4U)
    PWMDTY4 = 0;
}

static void SafeOutputs_Init(void)
{
  PWMDTY0 = 0;
  PWMDTY1 = STARTER_STANDBY_COUNTS;
  gStarterAppliedDutyCounts = STARTER_STANDBY_COUNTS;
  PWMDTY5 = 0;
  AllValves_Close();
  Pump_SetPulseUs(PUMP_STANDBY_US);
}

/********************************************************************************************************
** 函数名称: ContinuousTest_StopAll
** 功能描述: 油路族停止路径共用；先关三阀，再让共用油泵恢复800us。
********************************************************************************************************/
static void ContinuousTest_StopAll(void)
{
  AllValves_Close();
  Pump_SetPulseUs(PUMP_STANDBY_US);
  PWMDTY5 = 0;
  gStateRemainingMs = 0U;
  gRequestedValveHoldMs = DEFAULT_VALVE_HOLD_MS;
  gValveOnlyPhase = VALVE_ONLY_PHASE_PRE_CLOSE;
  gValveOnlyCycleCount = 0U;
  gTestState = TEST_STATE_IDLE;
  gTargetValveChannel = 0U;
}

static void ContinuousTest_Start(UINT8 command, UINT16 pumpPulseUs,
                                 UINT16 stabilizeMs, UINT16 valveHoldMs)
{
  ContinuousTest_StopAll();
  gTestFault = TEST_FAULT_NONE;
  (void)SelectTargetValve(command);
  gRequestedValveHoldMs = valveHoldMs;

  AllValves_Close();
  Pump_SetPulseUs(pumpPulseUs);       /* 先运行油泵，三只阀仍保持关闭。 */
  gStateRemainingMs = stabilizeMs;
  gTestState = TEST_STATE_PUMP_STABILIZING;
}

static void ContinuousTest_StartPumpOnly(UINT16 pumpPulseUs, UINT16 testTimeMs)
{
  ContinuousTest_StopAll();
  gTestFault = TEST_FAULT_NONE;
  gSelectedCommand = CMD_MAIN_CIRCUIT; /* 共用油泵单测固定由0x84命令族承载。 */
  AllValves_Close();
  Pump_SetPulseUs(pumpPulseUs);
  gStateRemainingMs = testTimeMs;
  gTestState = TEST_STATE_PUMP_ONLY;
}

static void ContinuousTest_StartValveOnly(UINT8 command)
{
  ContinuousTest_StopAll();
  gTestFault = TEST_FAULT_NONE;
  (void)SelectTargetValve(command);
  Pump_SetPulseUs(PUMP_STANDBY_US);
  TargetValve_Set(0U);               /* 第一轮先保持关闭500ms。 */
  gValveOnlyPhase = VALVE_ONLY_PHASE_PRE_CLOSE;
  gValveOnlyCycleCount = 0U;
  gStateRemainingMs = VALVE_ONLY_PHASE_TIME_MS;
  gTestState = TEST_STATE_VALVE_ONLY;
}

static void ContinuousTest_ReportFault(UINT8 faultCode)
{
  gTestFault = faultCode;
  ContinuousTest_StopAll();
}

/********************************************************************************************************
** 函数名称: ContinuousTest_TimeTask1ms
** 功能描述: 联立测试持续开阀一次；单阀测试执行固定5轮“关500-开500-关500”。
********************************************************************************************************/
static void ContinuousTest_TimeTask1ms(void)
{
  if (gTestState == TEST_STATE_IDLE)
  {
    AllValves_Close();
    PWMDTY5 = 0;
    return;
  }

  UnusedValves_KeepClosed();
  PWMDTY5 = 0;

  if ((gTestState == TEST_STATE_PUMP_STABILIZING) ||
      (gTestState == TEST_STATE_PUMP_ONLY))
    TargetValve_Set(0U);
  else if (gTestState == TEST_STATE_VALVE_HOLD_OPEN)
    TargetValve_Set(1U);
  else if (gTestState == TEST_STATE_VALVE_ONLY)
  {
    Pump_SetPulseUs(PUMP_STANDBY_US); /* 五轮动作期间油泵始终保持800us待机。 */
    TargetValve_Set(gValveOnlyPhase == VALVE_ONLY_PHASE_OPEN);
  }
  else
  {
    gTestFault = TEST_FAULT_ILLEGAL_STATE;
    ContinuousTest_StopAll();
    return;
  }

  if (gStateRemainingMs > 0U)
    gStateRemainingMs--;
  if (gStateRemainingMs > 0U)
    return;

  if (gTestState == TEST_STATE_PUMP_STABILIZING)
  {
    TargetValve_Set(1U);
    gStateRemainingMs = gRequestedValveHoldMs;
    gTestState = TEST_STATE_VALVE_HOLD_OPEN;
  }
  else if (gTestState == TEST_STATE_VALVE_ONLY)
  {
    if (gValveOnlyPhase == VALVE_ONLY_PHASE_PRE_CLOSE)
    {
      TargetValve_Set(1U);           /* 本轮吸合一次。 */
      gValveOnlyPhase = VALVE_ONLY_PHASE_OPEN;
      gStateRemainingMs = VALVE_ONLY_PHASE_TIME_MS;
    }
    else if (gValveOnlyPhase == VALVE_ONLY_PHASE_OPEN)
    {
      TargetValve_Set(0U);           /* 本轮释放一次。 */
      gValveOnlyPhase = VALVE_ONLY_PHASE_POST_CLOSE;
      gStateRemainingMs = VALVE_ONLY_PHASE_TIME_MS;
    }
    else if (gValveOnlyPhase == VALVE_ONLY_PHASE_POST_CLOSE)
    {
      gValveOnlyCycleCount++;
      if (gValveOnlyCycleCount >= VALVE_ONLY_TEST_CYCLES)
        ContinuousTest_StopAll();    /* 第5轮完成后保持关闭。 */
      else
      {
        TargetValve_Set(0U);
        gValveOnlyPhase = VALVE_ONLY_PHASE_PRE_CLOSE;
        gStateRemainingMs = VALVE_ONLY_PHASE_TIME_MS;
      }
    }
    else
    {
      gTestFault = TEST_FAULT_ILLEGAL_STATE;
      ContinuousTest_StopAll();
    }
  }
  else
  {
    TargetValve_Set(0U);              /* 先释放目标阀。 */
    ContinuousTest_StopAll();         /* 再确认三阀全关，最后油泵回800us。 */
  }
}

/*==================== 点火头 PWM0 ====================*/
static void Igniter_SetDutyPercent(UINT8 dutyPercent)
{
  if (dutyPercent > DUTY_ABSOLUTE_MAX)
    dutyPercent = DUTY_ABSOLUTE_MAX;
  PWMDTY0 = (UINT8)(((UINT16)dutyPercent * PWMPER0) / 100U);
}

static void Igniter_Start(UINT8 dutyPercent, UINT16 durationMs)
{
  if (dutyPercent > gIgniterMaxDuty)
    dutyPercent = gIgniterMaxDuty;
  if (durationMs > gIgniterMaxTimeMs)
    durationMs = gIgniterMaxTimeMs;
  if ((dutyPercent == 0U) || (durationMs == 0U))
  {
    Igniter_Stop();
    return;
  }

  gIgniterDuty = dutyPercent;
  gIgniterRemainingMs = durationMs;
  gIgniterOn = 1U;
  Igniter_SetDutyPercent(dutyPercent);
}

static void Igniter_Stop(void)
{
  Igniter_SetDutyPercent(0U);
  gIgniterOn = 0U;
  gIgniterDuty = 0U;
  gIgniterRemainingMs = 0U;
}

static void Igniter_TimeTask1ms(void)
{
  if (gIgniterOn)
  {
    if (gIgniterRemainingMs > 0U)
      gIgniterRemainingMs--;
    if (gIgniterRemainingMs == 0U)
      Igniter_Stop();
  }
}

static void Igniter_SetConfig(UINT8 defaultDuty, UINT16 defaultDurationMs,
                              UINT8 maxDuty, UINT16 maxTimeMs)
{
  if (maxDuty > DUTY_ABSOLUTE_MAX)
    maxDuty = DUTY_ABSOLUTE_MAX;
  if (defaultDuty > DUTY_ABSOLUTE_MAX)
    defaultDuty = DUTY_ABSOLUTE_MAX;
  if (defaultDuty > maxDuty)
    defaultDuty = maxDuty;
  if (defaultDurationMs > maxTimeMs)
    defaultDurationMs = maxTimeMs;

  gIgniterDefaultDuty = defaultDuty;
  gIgniterDefaultDurationMs = defaultDurationMs;
  gIgniterMaxDuty = maxDuty;
  gIgniterMaxTimeMs = maxTimeMs;

  if (gIgniterOn)
  {
    if ((gIgniterMaxDuty == 0U) || (gIgniterMaxTimeMs == 0U))
    {
      Igniter_Stop();
      return;
    }
    if (gIgniterDuty > gIgniterMaxDuty)
    {
      gIgniterDuty = gIgniterMaxDuty;
      Igniter_SetDutyPercent(gIgniterDuty);
    }
    if (gIgniterRemainingMs > gIgniterMaxTimeMs)
      gIgniterRemainingMs = gIgniterMaxTimeMs;
  }
}

/*==================== M68010 转速输入 PT7/PACN32 ====================*/
static void SpeedSensor_Init(void)
{
  UINT8 index;

  PACTL = 0x00U;
  PACN32 = 0U;
  for (index = 0U; index < SPEED_HISTORY_SIZE; index++)
    gSpeedPulseHistory[index] = 0U;
  gSpeedLastPulseCount = 0U;
  gSpeedSampleTimerMs = 0U;
  gSpeedHistoryIndex = 0U;
  gSpeedHistoryCount = 0U;
  gMotorSpeedRpm = 0U;
  PACTL = 0x40U; /* PAEN=1，事件计数器，下降沿，不开PA中断。 */
}

static void SpeedSensor_TimeTask1ms(void)
{
  UINT16 currentPulseCount;
  UINT16 pulseDelta;
  UINT16 pulseSum = 0U;
  UINT16 windowMs;
  UINT8 index;
  UINT32 calculatedRpm;

  gSpeedSampleTimerMs++;
  if (gSpeedSampleTimerMs < SPEED_SAMPLE_PERIOD_MS)
    return;
  gSpeedSampleTimerMs = 0U;

  currentPulseCount = PACN32;
  pulseDelta = (UINT16)(currentPulseCount - gSpeedLastPulseCount);
  gSpeedLastPulseCount = currentPulseCount;
  gSpeedPulseHistory[gSpeedHistoryIndex] = pulseDelta;
  gSpeedHistoryIndex++;
  if (gSpeedHistoryIndex >= SPEED_HISTORY_SIZE)
    gSpeedHistoryIndex = 0U;
  if (gSpeedHistoryCount < SPEED_HISTORY_SIZE)
    gSpeedHistoryCount++;

  for (index = 0U; index < gSpeedHistoryCount; index++)
    pulseSum = (UINT16)(pulseSum + gSpeedPulseHistory[index]);
  windowMs = (UINT16)((UINT16)gSpeedHistoryCount * SPEED_SAMPLE_PERIOD_MS);
  if (windowMs == 0U)
  {
    gMotorSpeedRpm = 0U;
    return;
  }

#if SPEED_PULSES_PER_REV == 1U
  calculatedRpm = ((UINT32)pulseSum * 60000UL) / (UINT32)windowMs;
#else
  calculatedRpm = ((UINT32)pulseSum * 60000UL) /
                  ((UINT32)windowMs * SPEED_PULSES_PER_REV);
#endif
  if (calculatedRpm > 65535UL)
    calculatedRpm = 65535UL;
  gMotorSpeedRpm = (UINT16)calculatedRpm;
}

static UINT8 SpeedSensor_GetReportValue(void)
{
  UINT16 speedRpm = gMotorSpeedRpm;
  if (speedRpm > SPEED_REPORT_MAX_RPM)
    speedRpm = SPEED_REPORT_MAX_RPM;
  return (UINT8)((speedRpm + (SPEED_REPORT_SCALE_RPM / 2U)) /
                 SPEED_REPORT_SCALE_RPM);
}

/*==================== 启动电机 PWM1 ====================*/
static UINT16 StarterMotor_MvToDutyCounts(UINT16 voltageMv)
{
  if (voltageMv < STARTER_MIN_ACTIVE_MV)
    voltageMv = STARTER_MIN_ACTIVE_MV;
  if (voltageMv > STARTER_MAX_MV)
    voltageMv = STARTER_MAX_MV;
  return (UINT16)(STARTER_STANDBY_COUNTS +
         (((UINT32)voltageMv *
           (PWM_PERIOD_COUNTS - STARTER_STANDBY_COUNTS)) /
          STARTER_MAX_MV));
}

static UINT8 StarterMotor_DutyToPercent(UINT16 dutyCounts)
{
  if (dutyCounts > PWM_PERIOD_COUNTS)
    dutyCounts = PWM_PERIOD_COUNTS;
  return (UINT8)(((UINT32)dutyCounts * 100U + (PWM_PERIOD_COUNTS / 2U)) /
                 PWM_PERIOD_COUNTS);
}

/* 只管理PWM1，不能改写油泵、阀或点火头通道。 */
static void StarterMotor_SetDutyCounts(UINT16 dutyCounts)
{
  if (dutyCounts < STARTER_STANDBY_COUNTS)
    dutyCounts = STARTER_STANDBY_COUNTS;
  if (dutyCounts > PWM_PERIOD_COUNTS)
    dutyCounts = PWM_PERIOD_COUNTS;
  PWMDTY1 = (UINT8)dutyCounts;
  gStarterAppliedDutyCounts = dutyCounts;
}

static UINT16 StarterMotor_LimitTimeMs(UINT16 testTimeMs)
{
  if (testTimeMs == 0U)
    return STARTER_DEFAULT_TIME_MS;
  if (testTimeMs < STARTER_MIN_TIME_MS)
    return STARTER_MIN_TIME_MS;
  if (testTimeMs > STARTER_MAX_TIME_MS)
    return STARTER_MAX_TIME_MS;
  return testTimeMs;
}

static void StarterMotor_Stop(void)
{
  StarterMotor_SetDutyCounts(STARTER_STANDBY_COUNTS);
  gStarterTargetVoltageMv = 0U;
  gStarterTargetDutyCounts = 0U;
  gStarterRemainingMs = 0U;
  gStarterRampElapsedMs = 0U;
  gStarterState = STARTER_STATE_IDLE;
}

static void StarterMotor_Start(UINT16 voltageMv, UINT16 testTimeMs)
{
  StarterMotor_Stop();
  if (voltageMv == 0U)
    voltageMv = STARTER_DEFAULT_MV;
  if (voltageMv < STARTER_MIN_ACTIVE_MV)
    voltageMv = STARTER_MIN_ACTIVE_MV;
  if (voltageMv > STARTER_MAX_MV)
    voltageMv = STARTER_MAX_MV;
  gStarterFault = STARTER_FAULT_NONE;
  gStarterTargetVoltageMv = voltageMv;
  gStarterTargetDutyCounts = StarterMotor_MvToDutyCounts(voltageMv);
  gStarterRemainingMs = StarterMotor_LimitTimeMs(testTimeMs);
  gStarterRampElapsedMs = 0U;
  gStarterState = STARTER_STATE_RAMPING;
}

static void StarterMotor_ReportFault(UINT8 faultCode)
{
  gStarterFault = faultCode;
  StarterMotor_Stop();
}

static void StarterMotor_TimeTask1ms(void)
{
  UINT16 nextDuty;
  if (gStarterState == STARTER_STATE_IDLE)
  {
    StarterMotor_SetDutyCounts(STARTER_STANDBY_COUNTS);
    return;
  }
  if ((gStarterState != STARTER_STATE_RAMPING) &&
      (gStarterState != STARTER_STATE_RUNNING))
  {
    StarterMotor_ReportFault(STARTER_FAULT_INVALID_STATE);
    return;
  }
  if (gStarterRemainingMs > 0U)
    gStarterRemainingMs--;
  if (gStarterRemainingMs == 0U)
  {
    StarterMotor_Stop();
    return;
  }
  if (gStarterState == STARTER_STATE_RAMPING)
  {
    if (gStarterRampElapsedMs < STARTER_RAMP_TIME_MS)
      gStarterRampElapsedMs++;
    nextDuty = (UINT16)(STARTER_STANDBY_COUNTS +
               (((UINT32)(gStarterTargetDutyCounts - STARTER_STANDBY_COUNTS) *
                 gStarterRampElapsedMs) / STARTER_RAMP_TIME_MS));
    StarterMotor_SetDutyCounts(nextDuty);
    if (gStarterRampElapsedMs >= STARTER_RAMP_TIME_MS)
    {
      StarterMotor_SetDutyCounts(gStarterTargetDutyCounts);
      gStarterState = STARTER_STATE_RUNNING;
    }
  }
  else
  {
    StarterMotor_SetDutyCounts(gStarterTargetDutyCounts);
  }
}

/********************************************************************************************************
** 函数名称: CAN0_Init
** 功能描述: CAN0配置为1Mbps，继续使用权威Test请求/应答/实时页ID族。
********************************************************************************************************/
static UINT8 CAN0_Init(void)
{
  UINT16 timeout = 65535U;
  CAN0CTL0 = 0x01;
  while ((!CAN0CTL1_INITAK) && (timeout > 0U))
    timeout--;
  if (timeout == 0U)
    return 0U;
  CAN0CTL1 = 0xC1;
  CAN0BTR0 = 0x01;
  CAN0BTR1 = 0x27;
  CAN0IDAC = 0x00;

  CAN0IDAR0 = 0x00;
  CAN0IDAR1 = 0x00;
  CAN0IDAR2 = 0x00;
  CAN0IDAR3 = 0x00;
  CAN0IDMR0 = 0xFF;
  CAN0IDMR1 = 0xFF;
  CAN0IDMR2 = 0xFF;
  CAN0IDMR3 = 0xFF;
  CAN0IDAR4 = 0x00;
  CAN0IDAR5 = 0x00;
  CAN0IDAR6 = 0x00;
  CAN0IDAR7 = 0x00;
  CAN0IDMR4 = 0xFF;
  CAN0IDMR5 = 0xFF;
  CAN0IDMR6 = 0xFF;
  CAN0IDMR7 = 0xFF;

  CAN0CTL0 = 0x00;
  timeout = 65535U;
  while (CAN0CTL1_INITAK && (timeout > 0U))
    timeout--;
  if (timeout == 0U)
    return 0U;
  CAN0CTL0 = 0x04;
  CAN0RIER = 0x03;
  CAN0TIER = 0x00;
  return 1U;
}

/* 普通应答：CMD ACTION STATE VALVE_OPEN PUMP_LO PUMP_HI RESULT FAULT。 */
static UINT8 CAN0_SendFuelStatus(UINT8 command, UINT8 action,
                                UINT8 result, UINT16 frameCounter)
{
  UINT8 bufferMask;

  bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  if (bufferMask == 0U)
    return 0U;

  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter &= 0x0FFFU;

  CAN0TXIDR0 = 0x41;
  CAN0TXIDR1 = 0x3D;                  /* 0x08268000 | 请求Counter。 */
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  CAN0TXDSR0 = command;
  CAN0TXDSR1 = action;
  CAN0TXDSR2 = gTestState;
  CAN0TXDSR3 = gTargetValveOpen;
  CAN0TXDSR4 = (UINT8)(gPumpCommandUs & 0xFFU);
  CAN0TXDSR5 = (UINT8)(gPumpCommandUs >> 8);
  CAN0TXDSR6 = result;
  CAN0TXDSR7 = gTestFault;
  CAN0TXDLR = CAN_DATA_LENGTH;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
  return 1U;
}

static UINT8 CAN0_SendIgniterStatus(UINT8 action, UINT8 result, UINT16 frameCounter)
{
  UINT8 bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  if (bufferMask == 0U)
    return 0U;
  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter &= 0x0FFFU;
  CAN0TXIDR0 = 0x41U;
  CAN0TXIDR1 = 0x3DU;
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  CAN0TXDSR0 = CMD_IGNITER;
  CAN0TXDSR1 = action;
  if ((action == CAN_ACTION_START_PUMP_ONLY) ||
      (action == CAN_ACTION_START_VALVE_ONLY))
  {
    /* 对0x80而言，动作0x03/0x04分别是SET_CONFIG/QUERY_CONFIG。 */
    CAN0TXDSR2 = gIgniterDefaultDuty;
    CAN0TXDSR3 = (UINT8)(gIgniterDefaultDurationMs & 0xFFU);
    CAN0TXDSR4 = (UINT8)(gIgniterDefaultDurationMs >> 8);
    CAN0TXDSR5 = gIgniterMaxDuty;
    CAN0TXDSR6 = (UINT8)(gIgniterMaxTimeMs & 0xFFU);
    CAN0TXDSR7 = (UINT8)(gIgniterMaxTimeMs >> 8);
  }
  else
  {
    CAN0TXDSR2 = gIgniterOn;
    CAN0TXDSR3 = gIgniterDuty;
    CAN0TXDSR4 = result;
    CAN0TXDSR5 = (UINT8)(gIgniterRemainingMs & 0xFFU);
    CAN0TXDSR6 = (UINT8)(gIgniterRemainingMs >> 8);
    CAN0TXDSR7 = gIgniterCanErrorFlag;
  }
  CAN0TXDLR = CAN_DATA_LENGTH;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
  return 1U;
}

static UINT8 CAN0_SendStarterStatus(UINT8 action, UINT8 result, UINT16 frameCounter)
{
  UINT8 bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  if (bufferMask == 0U)
    return 0U;
  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter &= 0x0FFFU;
  CAN0TXIDR0 = 0x41U;
  CAN0TXIDR1 = 0x3DU;
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  CAN0TXDSR0 = CMD_STARTER_MOTOR;
  CAN0TXDSR1 = action;
  CAN0TXDSR2 = gStarterState;
  CAN0TXDSR3 = StarterMotor_DutyToPercent(gStarterAppliedDutyCounts);
  CAN0TXDSR4 = result;
  CAN0TXDSR5 = (UINT8)(gStarterTargetVoltageMv & 0xFFU);
  CAN0TXDSR6 = (UINT8)(gStarterTargetVoltageMv >> 8);
  CAN0TXDSR7 = gStarterFault;
  CAN0TXDLR = CAN_DATA_LENGTH;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
  return 1U;
}

static UINT8 CAN0_SendStatus(UINT8 command, UINT8 action,
                            UINT8 result, UINT16 frameCounter)
{
  if (command == CMD_IGNITER)
    return CAN0_SendIgniterStatus(action, result, frameCounter);
  if (command == CMD_STARTER_MOTOR)
    return CAN0_SendStarterStatus(action, result, frameCounter);
  if ((command == CMD_IGNITION_CIRCUIT) ||
      (command == CMD_START_CIRCUIT) ||
      (command == CMD_MAIN_CIRCUIT))
    return CAN0_SendFuelStatus(command, action, result, frameCounter);
  return 0U;
}

/* 实时页：CMD 10 STATE VALVE_OPEN PUMP_LO PUMP_HI REM_LO REM_HI。 */
static UINT8 CAN0_SendRealtime(void)
{
  UINT8 bufferMask;
  UINT16 frameCounter;
  UINT8 command;

  bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  if (bufferMask == 0U)
    return 0U;

  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter = (UINT16)(gCanRealtimeFrameCounter & 0x0FFFU);
  command = gSelectedCommand ? gSelectedCommand : CMD_MAIN_CIRCUIT;

  CAN0TXIDR0 = 0x41;
  CAN0TXIDR1 = 0x3E;                  /* 0x08270000 | ECU实时Counter。 */
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  CAN0TXDSR0 = command;
  CAN0TXDSR1 = CAN_REALTIME_MARKER;
  CAN0TXDSR2 = gTestState;
  CAN0TXDSR3 = gTargetValveOpen;
  CAN0TXDSR4 = (UINT8)(gPumpCommandUs & 0xFFU);
  CAN0TXDSR5 = (UINT8)(gPumpCommandUs >> 8);
  CAN0TXDSR6 = (UINT8)(gStateRemainingMs & 0xFFU);
  CAN0TXDSR7 = (UINT8)(gStateRemainingMs >> 8);
  CAN0TXDLR = CAN_DATA_LENGTH;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
  gCanRealtimeFrameCounter = (UINT16)((frameCounter + 1U) & 0x0FFFU);
  return 1U;
}

/* 热电偶实时页：CMD 11 EGT_LO EGT_HI TT1_LO TT1_HI ECU_LO ECU_HI。 */
static UINT8 CAN0_SendThermocoupleRealtime(void)
{
  UINT8 bufferMask;
  UINT16 frameCounter;
  UINT8 command;
  UINT16 value;

  bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  if (bufferMask == 0U)
    return 0U;

  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter = (UINT16)(gCanRealtimeFrameCounter & 0x0FFFU);
  command = gSelectedCommand ? gSelectedCommand : CMD_MAIN_CIRCUIT;

  CAN0TXIDR0 = 0x41;
  CAN0TXIDR1 = 0x3E;                  /* 0x08270000 | ECU实时Counter。 */
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  CAN0TXDSR0 = command;
  CAN0TXDSR1 = CAN_THERMOCOUPLE_MARKER;

  value = (UINT16)gEngineEgtC;
  CAN0TXDSR2 = (UINT8)(value & 0xFFU);
  CAN0TXDSR3 = (UINT8)(value >> 8);
  value = (UINT16)gSecondThermocoupleC;
  CAN0TXDSR4 = (UINT8)(value & 0xFFU);
  CAN0TXDSR5 = (UINT8)(value >> 8);
  value = (UINT16)gEcuInternalTemperatureC;
  CAN0TXDSR6 = (UINT8)(value & 0xFFU);
  CAN0TXDSR7 = (UINT8)(value >> 8);

  CAN0TXDLR = CAN_DATA_LENGTH;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
  gCanRealtimeFrameCounter = (UINT16)((frameCounter + 1U) & 0x0FFFU);
  return 1U;
}

static UINT8 CAN0_SendIgniterRealtime(void)
{
  UINT8 bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  UINT16 frameCounter;
  if (bufferMask == 0U)
    return 0U;
  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter = (UINT16)(gCanRealtimeFrameCounter & 0x0FFFU);
  CAN0TXIDR0 = 0x41U;
  CAN0TXIDR1 = 0x3EU;
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  CAN0TXDSR0 = CMD_IGNITER;
  CAN0TXDSR1 = CAN_REALTIME_MARKER;
  CAN0TXDSR2 = gIgniterOn;
  CAN0TXDSR3 = gIgniterDuty;
  CAN0TXDSR4 = 0U;
  CAN0TXDSR5 = (UINT8)(gIgniterRemainingMs & 0xFFU);
  CAN0TXDSR6 = (UINT8)(gIgniterRemainingMs >> 8);
  CAN0TXDSR7 = gIgniterCanErrorFlag;
  CAN0TXDLR = CAN_DATA_LENGTH;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
  gCanRealtimeFrameCounter = (UINT16)((frameCounter + 1U) & 0x0FFFU);
  return 1U;
}

static UINT8 CAN0_SendStarterRealtime(void)
{
  UINT8 bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  UINT16 frameCounter;
  if (bufferMask == 0U)
    return 0U;
  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter = (UINT16)(gCanRealtimeFrameCounter & 0x0FFFU);
  CAN0TXIDR0 = 0x41U;
  CAN0TXIDR1 = 0x3EU;
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  CAN0TXDSR0 = CMD_STARTER_MOTOR;
  CAN0TXDSR1 = CAN_REALTIME_MARKER;
  CAN0TXDSR2 = gStarterState;
  CAN0TXDSR3 = StarterMotor_DutyToPercent(gStarterAppliedDutyCounts);
  CAN0TXDSR4 = SpeedSensor_GetReportValue();
  CAN0TXDSR5 = (UINT8)(gStarterRemainingMs & 0xFFU);
  CAN0TXDSR6 = (UINT8)(gStarterRemainingMs >> 8);
  CAN0TXDSR7 = gStarterFault;
  CAN0TXDLR = CAN_DATA_LENGTH;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
  gCanRealtimeFrameCounter = (UINT16)((frameCounter + 1U) & 0x0FFFU);
  return 1U;
}

static void CAN0_QueueStatus(UINT8 command, UINT8 action, UINT8 result)
{
  if (!CAN0_SendStatus(command, action, result, gCanRxFrameCounter))
  {
    gCanTxCommand = command;
    gCanTxAction = action;
    gCanTxResult = result;
    gCanTxFrameCounter = gCanRxFrameCounter;
    gCanTxPending = 1U;
  }
}

static void CAN0_ServicePendingStatus(void)
{
  if (gCanTxPending &&
      CAN0_SendStatus(gCanTxCommand, gCanTxAction,
                      gCanTxResult, gCanTxFrameCounter))
    gCanTxPending = 0U;
}

static void CAN0_ServiceRealtime1ms(void)
{
  if (gCanRealtimeTimerMs < CAN_REALTIME_PERIOD_MS)
    gCanRealtimeTimerMs++;
  if (gIgniterRealtimeTimerMs < CAN_REALTIME_PERIOD_MS)
    gIgniterRealtimeTimerMs++;
  if (gStarterRealtimeTimerMs < CAN_REALTIME_PERIOD_MS)
    gStarterRealtimeTimerMs++;

  if (gCanTxPending)
    return;
  if ((gCanRealtimeTimerMs >= CAN_REALTIME_PERIOD_MS) && CAN0_SendRealtime())
    gCanRealtimeTimerMs = 0U;
  if ((gIgniterRealtimeTimerMs >= CAN_REALTIME_PERIOD_MS) && CAN0_SendIgniterRealtime())
    gIgniterRealtimeTimerMs = 0U;
  if ((gStarterRealtimeTimerMs >= CAN_REALTIME_PERIOD_MS) && CAN0_SendStarterRealtime())
    gStarterRealtimeTimerMs = 0U;
}

static void CAN0_ServiceThermocoupleRealtime(void)
{
  if (!gThermocoupleRealtimePending || gCanTxPending)
    return;
  if (CAN0_SendThermocoupleRealtime())
    gThermocoupleRealtimePending = 0U;
}

static void CAN0_ProcessIgniterCommand(void)
{
  UINT8 action = gCanRxData[1];
  UINT8 duty;
  UINT8 result = CAN_RESULT_OK;
  UINT16 durationMs;

  if (action == CAN_ACTION_STOP)
  {
    Igniter_Stop();
  }
  else if (action == CAN_ACTION_START)
  {
    duty = gCanRxData[2];
    durationMs = ReadLe16(3U);
    if (duty == 0U)
      duty = gIgniterDefaultDuty;
    if (durationMs == 0U)
      durationMs = gIgniterDefaultDurationMs;
    if (duty > gIgniterMaxDuty)
    {
      duty = gIgniterMaxDuty;
      result = CAN_RESULT_LIMITED;
    }
    if (durationMs > gIgniterMaxTimeMs)
    {
      durationMs = gIgniterMaxTimeMs;
      result = CAN_RESULT_LIMITED;
    }
    Igniter_Start(duty, durationMs);
  }
  else if (action == CAN_ACTION_SET_CONFIG)
  {
    /* 对0x80，0x03为SET_CONFIG。 */
    Igniter_SetConfig(gCanRxData[2], ReadLe16(3U),
                      gCanRxData[5], ReadLe16(6U));
  }
  else if ((action != CAN_ACTION_QUERY) &&
           (action != CAN_ACTION_QUERY_CONFIG))
  {
    /* 对0x80，0x04为QUERY_CONFIG。 */
    result = CAN_RESULT_INVALID;
  }
  CAN0_QueueStatus(CMD_IGNITER, action, result);
}

static void CAN0_ProcessStarterCommand(void)
{
  UINT8 action = gCanRxData[1];
  UINT8 result = CAN_RESULT_OK;
  UINT16 voltageMv;
  UINT16 testTimeMs;

  if (action == CAN_ACTION_STOP)
  {
    StarterMotor_Stop();
  }
  else if (action == CAN_ACTION_START)
  {
    voltageMv = ReadLe16(2U);
    testTimeMs = ReadLe16(4U);
    if (((voltageMv != 0U) && (voltageMv < STARTER_MIN_ACTIVE_MV)) ||
        (voltageMv > STARTER_MAX_MV) ||
        ((testTimeMs != 0U) &&
         ((testTimeMs < STARTER_MIN_TIME_MS) ||
          (testTimeMs > STARTER_MAX_TIME_MS))))
      result = CAN_RESULT_LIMITED;
    StarterMotor_Start(voltageMv, testTimeMs);
  }
  else if (action != CAN_ACTION_QUERY)
  {
    result = CAN_RESULT_INVALID;
  }
  CAN0_QueueStatus(CMD_STARTER_MOTOR, action, result);
}

/********************************************************************************************************
** 函数名称: CAN0_ProcessCommand
** 实际格式: CMD 05 PUMP_LO PUMP_HI STAB_LO STAB_HI HOLD_LO HOLD_HI
********************************************************************************************************/
static void CAN0_ProcessCommand(void)
{
  UINT8 command;
  UINT8 action;
  UINT8 result = CAN_RESULT_OK;
  UINT16 pumpPulseUs;
  UINT16 stabilizeMs;
  UINT16 valveHoldMs;

  if (!gCanRxPending)
    return;

  command = gCanRxData[0];
  action = gCanRxData[1];
  if (!IsSupportedCommand(command))
  {
    gCanRxPending = 0U;
    return;
  }

  /* 发动机未停机时只允许查询，防止测试停止帧误关运行中的执行器。 */
  if ((SelfRunInfo.gbEngineSwitchOn != SW_SwitchOFF) &&
      (action != CAN_ACTION_QUERY) &&
      !((command == CMD_IGNITER) && (action == CAN_ACTION_QUERY_CONFIG)))
  {
    CAN0_QueueStatus(command, action, CAN_RESULT_INVALID);
    gCanRxPending = 0U;
    return;
  }

  if ((((command == CMD_IGNITER) || (command == CMD_STARTER_MOTOR)) &&
       (action == CAN_ACTION_START)) ||
      (((command == CMD_IGNITION_CIRCUIT) ||
        (command == CMD_START_CIRCUIT) ||
        (command == CMD_MAIN_CIRCUIT)) &&
       ((action == CAN_ACTION_START_COMBINED) ||
        (action == CAN_ACTION_START_PUMP_ONLY) ||
        (action == CAN_ACTION_START_VALVE_ONLY) ||
        (action == CAN_ACTION_START_CONTINUOUS))))
    gIntegratedMode = INTEGRATED_MODE_COMPONENT_TEST;

  if (command == CMD_IGNITER)
  {
    CAN0_ProcessIgniterCommand();
    gCanRxPending = 0U;
    return;
  }
  if (command == CMD_STARTER_MOTOR)
  {
    CAN0_ProcessStarterCommand();
    gCanRxPending = 0U;
    return;
  }

  switch (action)
  {
    case CAN_ACTION_STOP:
      ContinuousTest_StopAll();
      gSelectedCommand = command;     /* 应答和后续空闲实时页显示本次命令族。 */
      break;

    case CAN_ACTION_QUERY:
      if ((gTestState != TEST_STATE_IDLE) && (command != gSelectedCommand))
        result = CAN_RESULT_INVALID;  /* 正在运行时不能用另一个油路族冒充查询。 */
      else if (gTestState == TEST_STATE_IDLE)
        gSelectedCommand = command;
      break;

    case CAN_ACTION_START_COMBINED:
      if (command != CMD_MAIN_CIRCUIT)
      {
        result = CAN_RESULT_INVALID;  /* 0x01只保留给旧0x84主油路联合测试。 */
        break;
      }
      /* 保留旧上位机兼容：参数布局与0x05相同。 */
    case CAN_ACTION_START_CONTINUOUS:
      if (gTestState != TEST_STATE_IDLE)
      {
        result = CAN_RESULT_INVALID;  /* 重复启动不重置计时，避免无限延长带油。 */
        break;
      }

      pumpPulseUs = ReadLe16(2U);
      stabilizeMs = ReadLe16(4U);
      valveHoldMs = ReadLe16(6U);
      if (pumpPulseUs == 0U)
        pumpPulseUs = PUMP_DEFAULT_US;
      if (stabilizeMs == 0U)
        stabilizeMs = DEFAULT_STABILIZE_MS;
      if (valveHoldMs == 0U)
        valveHoldMs = DEFAULT_VALVE_HOLD_MS;

      if ((pumpPulseUs < PUMP_MIN_US) || (pumpPulseUs > PUMP_MAX_US))
      {
        pumpPulseUs = Pump_LimitPulseUs(pumpPulseUs);
        result = CAN_RESULT_LIMITED;
      }
      if (stabilizeMs > MAX_STABILIZE_MS)
      {
        stabilizeMs = MAX_STABILIZE_MS;
        result = CAN_RESULT_LIMITED;
      }
      if (valveHoldMs > MAX_VALVE_HOLD_MS)
      {
        valveHoldMs = MAX_VALVE_HOLD_MS;
        result = CAN_RESULT_LIMITED;
      }
      ContinuousTest_Start(command, pumpPulseUs, stabilizeMs, valveHoldMs);
      break;

    case CAN_ACTION_START_PUMP_ONLY:
      if ((command != CMD_MAIN_CIRCUIT) || (gTestState != TEST_STATE_IDLE))
      {
        result = CAN_RESULT_INVALID;
        break;
      }
      pumpPulseUs = ReadLe16(2U);
      valveHoldMs = ReadLe16(4U);
      if (pumpPulseUs == 0U)
        pumpPulseUs = PUMP_DEFAULT_US;
      if (valveHoldMs == 0U)
        valveHoldMs = DEFAULT_PUMP_ONLY_MS;
      if ((pumpPulseUs < PUMP_MIN_US) || (pumpPulseUs > PUMP_MAX_US))
      {
        pumpPulseUs = Pump_LimitPulseUs(pumpPulseUs);
        result = CAN_RESULT_LIMITED;
      }
      if (valveHoldMs > MAX_VALVE_HOLD_MS)
      {
        valveHoldMs = MAX_VALVE_HOLD_MS;
        result = CAN_RESULT_LIMITED;
      }
      ContinuousTest_StartPumpOnly(pumpPulseUs, valveHoldMs);
      break;

    case CAN_ACTION_START_VALVE_ONLY:
      if (gTestState != TEST_STATE_IDLE)
      {
        result = CAN_RESULT_INVALID;
        break;
      }
      /* B2~B7保留；单阀动作固定为关500-开500-关500，共5轮。 */
      ContinuousTest_StartValveOnly(command);
      break;

    default:
      result = CAN_RESULT_INVALID;
      break;
  }

  CAN0_QueueStatus(command, action, result);
  gCanRxPending = 0U;
}


/*==================== 一体化调度辅助 ====================*/
static UINT8 Integrated_TestBusy(void)
{
  return (gTestState != TEST_STATE_IDLE) ||
         (gIgniterOn != 0U) ||
         (gStarterState != STARTER_STATE_IDLE);
}

static void Integrated_StopAllTests(void)
{
  ContinuousTest_StopAll();
  Igniter_Stop();
  StarterMotor_Stop();
  gIntegratedMode = INTEGRATED_MODE_ENGINE;
}

/* 24MHz总线下约1ms软件节拍；目标板上应使用示波器复核。 */
static void Integrated_Delay1Ms(void)
{
  UINT16 index;
  for (index = 0U; index < 1200U; index++)
  {
    __asm NOP;
  }
}

static void Integrated_ServiceTest1ms(void)
{
  ContinuousTest_TimeTask1ms();
  Igniter_TimeTask1ms();
  StarterMotor_TimeTask1ms();
  if (!Integrated_TestBusy())
    gIntegratedMode = INTEGRATED_MODE_ENGINE;
}

/********************************************************************************************************
** 函数名称: main
** 功能描述: 一体化主调度，互斥执行发动机流程与部件测试流程。
********************************************************************************************************/
void main(void)
{
  InitHardWare();
  InitParamater();
  Thermocouple_Init();

  /* 原流程初始化已建立相同PWM/SPI映射；此处只建立安全执行器状态。 */
  ContinuousTest_StopAll();
  Igniter_Stop();
  StarterMotor_Stop();
  gIntegratedMode = INTEGRATED_MODE_ENGINE;

  EnableInterrupts;
  for (;;)
  {
    EngineSpeedGet();
    gMotorSpeedRpm = SelfRunInfo.gfEngineRPMGet;
    gEngineEgtC = SelfRunInfo.gfEngineEGTGet;

    CAN0_ServicePendingStatus();
    CAN0_ProcessCommand();

    if (CAN0ReciveInfo.gbCanProcessMessage == 0x10U)
    {
      /* 发动机流程切换命令均先安全退出部件测试。 */
      if ((CAN0ReciveInfo.gnCAN0_ReciveBuf[0] == FO_SelfCheckResult) ||
          (CAN0ReciveInfo.gnCAN0_ReciveBuf[0] == FO_EngineStart) ||
          (CAN0ReciveInfo.gnCAN0_ReciveBuf[0] == FO_EngineStop) ||
          (CAN0ReciveInfo.gnCAN0_ReciveBuf[0] == FO_SpeedChange) ||
          (CAN0ReciveInfo.gnCAN0_ReciveBuf[0] == FO_ColdStart) ||
          (CAN0ReciveInfo.gnCAN0_ReciveBuf[0] == FO_FakeStart))
        Integrated_StopAllTests();
      CAN0_ProcessFrame();
    }
    if (gIntegratedMode == INTEGRATED_MODE_COMPONENT_TEST)
    {
      Integrated_ServiceTest1ms();
    }
    else
    {
      EngineRunLogic();
      EngineErrorJudge();
      EngineRunProtected();
    }

    Thermocouple_TimeTask1ms();
    CAN0_ServiceRealtime1ms();
    CAN0_ServiceThermocoupleRealtime();
    Integrated_Delay1Ms();
  }
}

/********************************************************************************************************
** 函数名称: EngineRunLogic
** 功能描述: 单片机主程序，执行初始化及发动机起动、试车和停车的全过程。
** 输　　入: 无
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：无
**
-------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void EngineRunLogic(void) 
{
   switch(SelfRunInfo.gnEngineRunFlag) 
   {
     case EF_InSelfCheck         : EngineSelfCheck();      break;
     case EF_SelfCheckRegular    :                         break; // allow control command  ALLOW SCI  wait for command 
     case EF_SelfCheckUnRegular  : EngineSelfCheck();      break;

     case EF_InEngineStart       : EngineStartOnGround();  break; //start engine process 
     case EF_EngineStartRegular  : 
          ControlModelCalStep(&(PumpAdjustInfo.gnPumpPWMIncreaseCal),&(PumpAdjustInfo.gnPumpPWMChangeCounter));
          break; //waiting for speedchange command
     case EF_EngineStartUnRegular:                         break; //can't in this command start unregular automatic stop
       
     case EF_InSpeedChange       : EngineSpeedChange();    break;               
     case EF_SpeedChangeRegular:                //waiting for speed control command 
          ControlModelCalStep(&(PumpAdjustInfo.gnPumpPWMIncreaseCal),&(PumpAdjustInfo.gnPumpPWMChangeCounter));
          break;                     
     case EF_SpeedChangeUnRegular:              //waiting for speed control command 
          ControlModelCalStep(&(PumpAdjustInfo.gnPumpPWMIncreaseCal),&(PumpAdjustInfo.gnPumpPWMChangeCounter));
          break;    
     case EF_InAutoProtected:   //auto run until no error to change flag to speedchangeregular or stop command
          ControlModelCalStep(&(PumpAdjustInfo.gnPumpPWMIncreaseCal),&(PumpAdjustInfo.gnPumpPWMChangeCounter));
          break;
       
     case EF_InEngineStop         :EngineStop();                            break; //stop engine process 
     case EF_EngineStopRegular    :                                         break; // similar check regular   wait for command to change flag
     case EF_EngineStopUnRegular  :                                         break; // can't in this segment   auto to regualr
       
     case EF_InColdStart          :EngineColdStart();                       break;                            
     case EF_ColdStartRegular     :                                         break; //waiting for command 
     case EF_ColdStartUnRegular   :                                         break; //waiting for command 

     case EF_InFakeStart          :EngineFakeStart();                       break;                       
     case EF_FakeStartRegular     :                                         break; //waiting for command 
     case EF_FakeStartUnRegular   :                                         break; //waiting for command 
     default:                                                               break;     
   } 
}

/********************************************************************************************************
** 函数名称: InitParamater
** 功能描述: 初始化各个参数
** 输　　入: 无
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
void InitParamater(void) 
{
    //init lastruninfo
    LastRunInfoMethod(SM_CMD_CLEAR);
    SelfProtectConfigMethod(SM_CMD_CLEAR);
    SelfStartConfigMethod(SM_CMD_CLEAR);
    //init selfinfo actual not necesary
    if (ReadFromEEPROM(EE_ADDR_SelfInfo_mYear) == 0xFFFF)
    {
       SelfInfoMethod(SM_CMD_CLEAR);
       SelfInfoMethod(SM_CMD_WRITE); 
    } 
    else 
    {
       SelfInfoMethod(SM_CMD_READ);
    }
        
    //other struct need to init    
    CAN0ReciveInfo.gbCanProcessMessage     = 0;
    CAN0ReciveInfo.gnSourceDeviceID        = 0;
        
    SelfRunInfo.gfHeight                = 0x00;                 
    SelfRunInfo.gfMa                    = 0x00;                    
    SelfRunInfo.gfEngineRPMGet          = 0x00;           
    SelfRunInfo.gfEngineEGTGet          = 0x00;           
    SelfRunInfo.gfEngineINTGet          = 0x00;   
    SelfRunInfo.gfECUInnerTemp          = 0x00;
    SelfRunInfo.gbEngineSwitchOn        = SW_SwitchOFF;     
    SelfRunInfo.gnEngineRunFlag         = EF_InSelfCheck;  
    SelfRunInfo.gbIsRunBeforeT0         = FO_RunningBeforeT0;
    SelfRunInfo.gbProtectedCountInRun   = 0;
    SelfRunInfo.gbEngineHaveError       = 0x00;
    SelfRunInfo.gbEngineErrorTemp       = 0;
    SelfRunInfo.gnEngineErrorCounter    = 0x00; 
    SelfRunInfo.gnEngineNoErrorCounter  = 0;
    SelfRunInfo.gnWorkingTime           = 0x00;            
    SelfRunInfo.gnStartTime             = 0x00;               
    
    PumpAdjustInfo.gnPumpPWMIncreaseCal   = 0x00;       
    PumpAdjustInfo.gnPumpPWMChangeCounter = 0x00;     
    PumpAdjustInfo.gnPumpPWMOutIdel       = 0x00; 
    PumpAdjustInfo.gnEngineRPMSet         = 0x00;         
    PumpAdjustInfo.gnPumpPWMOutCurrent    = 0x00;  
    PumpAdjustInfo.Parameter_P            = 0;
    PumpAdjustInfo.Parameter_I            = 0;
    PumpAdjustInfo.Parameter_D            = 0;
    PumpAdjustInfo.Ek_0                   = 0;
    PumpAdjustInfo.Ek_1                   = 0;
    PumpAdjustInfo.Ek_2                   = 0;
    PumpAdjustInfo.maxPlugPump            = 0;
    PumpAdjustInfo.minPlugPump            = 0;
    
    AdditionTestConfig.RPMForColdStart          = 600;
    AdditionTestConfig.RPMForSpeedChange        = 40000;
    AdditionTestConfig.RPMForStable             = 2000;

    AdditionTestConfig.PumpOutWhenError         = PWMPER67 * 10 / 6 ;  //可能不支持浮点数，仿真检查！！！ ZHAN

    AdditionTestConfig.RPMDecForTProtected      = 5000;
    AdditionTestConfig.TimeDelayForSpeedChange  = 15;
    AdditionTestConfig.TimeDelayForColdStart    = 10; 
    AdditionTestConfig.TimeDelayForFakeStart_P  = 5;  
    AdditionTestConfig.PWMForColdStart          = 52;     //52*2.5=130
    AdditionTestConfig.PWMForFakeStart          = 22;    //confirm
    AdditionTestConfig.PWMForStarterInit        = 44;     //44*2.5=110
     
  
        
}
/********************************************************************************************************
** 函数名称: EngineErrorJudge EngineRunProtected
** 功能描述: 发动机错误判断及保护操作
** 输　　入: 无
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
********************************************************************************************************
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/

void EngineErrorJudge(void) 
{
   SelfRunInfo.gbEngineHaveError       = 0x00;     //无异常
   
   //所有错误
   if(CAN0ReciveInfo.gbReciveCounter <= 0)       //CAN disconnet
   {
      SelfRunInfo.gbEngineHaveError |= (ERE_CAN_DISCON << 8);
   }
   if(SelfRunInfo.gfECUInnerTemp >= SelfProtectConfig.maxTempratureInner)       
   {
      SelfRunInfo.gbEngineHaveError |= (ERE_EGTINNER_HIGH << 8);
   }
   if(SelfRunInfo.gfEngineEGTGet == 2047)       
   {
      SelfRunInfo.gbEngineHaveError |= (ERE_EGT_DISCON << 8);
   }
   //运行错误
   if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchON) &&
       (SelfRunInfo.gnEngineRunFlag != EF_InEngineStop)
      )
   {
      //起动错误
      if (SelfRunInfo.gnEngineRunFlag == EF_InEngineStart) 
      {
          // limit time
          if (SelfStartInfo.gnStartCounter <= 0)       
          { 
            SelfRunInfo.gbEngineHaveError   |= ERE_STRART_TIME_LIMIT;
          }
          //speed error
          if ((SelfStartInfo.gnCurrentStep == 2)||(SelfStartInfo.gnCurrentStep == 3)) 
          {
            if (SelfStartInfo.gnStartCounter <= 
                (SelfStartConfig.maxTimeForStart - SelfStartConfig.hotTimeIgniter - SelfStartConfig.timeForIgnition  - 1) * 100 / 2)
              SelfRunInfo.gbEngineHaveError     |=  ERE_STRART_SPEED_LOW;
          }
          // start FULE IGNITION failure
          if (SelfStartInfo.gnCurrentStep == 4) 
          {
            if (SelfStartInfo.gnStartCounter <= 
                (SelfStartConfig.maxTimeForStart - SelfStartConfig.hotTimeIgniter - SelfStartConfig.timeForIgnition  - 1) * 100 / 2)
              SelfRunInfo.gbEngineHaveError     |=  ERE_STRART_STARTFUEL_FAIL; 
          }
          
          if (SelfStartInfo.gnCurrentStep > 5) 
          {
            //Mainfuel fail
            if (SelfRunInfo.gfEngineRPMGet < SelfStartConfig.minRPMInIgnition)
            // ||(SelfRunInfo.gfEngineEGTGet < SelfStartInfo.tempTemprature - 50 )
             //  ) 
            {
              SelfRunInfo.gbEngineHaveError     |= ERE_STRART_MAINFUEL_FAIL;
            } 
            //egt too high
            if (SelfRunInfo.gfEngineEGTGet > SelfProtectConfig.maxTempratureInstart) 
            {
              SelfRunInfo.gbEngineHaveError     |= ERE_STRART_EGT_HIGH;
            }
          }
      }     // run error
      else 
      {
         //speed error LOW
        if (SelfRunInfo.gfEngineRPMGet < SelfProtectConfig.minRPMInRuntime)
        { 
          SelfRunInfo.gbEngineHaveError |= ERE_RUN_RPM_GET_LOW;
        } 
        //SPEED ERROR HIGH
        if (SelfRunInfo.gfEngineRPMGet > SelfProtectConfig.maxRPMAvaliable)
        {
           SelfRunInfo.gbEngineHaveError |= ERE_RUN_RPM_GET_HIGH;
        } 
        //SPEED ERROR EGT HIGH
        if (SelfRunInfo.gfEngineEGTGet > SelfProtectConfig.maxTempratureInRuntime) 
        {
          SelfRunInfo.gbEngineHaveError |= ERE_RUN_EGT_HIGH;
        }
      }
   } 
}


void EngineRunProtected() 
{  
    //error counter
    
    if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchON) &&
        (SelfRunInfo.gnEngineRunFlag != EF_InEngineStop)
       )
    {
       if (SelfRunInfo.gbEngineHaveError) 
       {
        if (SelfRunInfo.gbEngineErrorTemp != SelfRunInfo.gbEngineHaveError) 
        {
          SelfRunInfo.gnEngineErrorCounter = SelfProtectConfig.maxEngineErrorCounter * 100 / 2;
          SelfRunInfo.gbEngineErrorTemp    = SelfRunInfo.gbEngineHaveError;
        }
        //no error counter init
        SelfRunInfo.gnEngineNoErrorCounter = SelfProtectConfig.maxEngineNoErrorCounter * 100 / 2;
       } 
       else 
       {
          SelfRunInfo.gnEngineErrorCounter = SelfProtectConfig.maxEngineErrorCounter * 100 / 2;
          SelfRunInfo.gbEngineErrorTemp    = SelfRunInfo.gbEngineHaveError;
       }
       // protected when error
       if (SelfRunInfo.gnEngineErrorCounter <=0 ) 
       {
          //t0 can be set after speedchange 
          if (SelfRunInfo.gbIsRunBeforeT0 == FO_RunningAfterT0) 
          {
            //rpm get error can dis error  egt error   other don't process
            if (SelfRunInfo.gnEngineRunFlag != EF_InAutoProtected) 
            {
              SelfRunInfo.gnEngineRunFlag = EF_InAutoProtected;
              SelfRunInfo.gbProtectedCountInRun++;
            }
          } 
          else 
          {
            SelfRunInfo.gnEngineRunFlag = EF_InEngineStop;
            SelfStartInfo.gnCurrentStep = 0;
          }  
       } 
       //no error change auto protected to regualr less 5 times
       if ((SelfRunInfo.gbProtectedCountInRun  <= 5) &&
           (SelfRunInfo.gnEngineNoErrorCounter <= 0) && 
           (SelfRunInfo.gnEngineRunFlag == EF_InAutoProtected)
           ) 
       {
          SelfRunInfo.gnEngineRunFlag = EF_SpeedChangeRegular;
       }
       
    }  
}
/********************************************************************************************************
** 函数名称: ControlModelCalStep
** 功能描述: 计算转速调节过程中的油泵增加、减少量
** 输　　入: 无
** 输　　出: 无
** 全局变量: PumpAdjustInfo SelfRunInfo
** 全局常量：略
** 调用模块: 略
** 其它说明：假设油泵驱动与燃油流量线性关系，根据转速与流量关系简单计算线性差。
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************
**-------------------------------------------------------------------------------------------------------
** 修 改 人:         modify
** 日　　期:
********************************************************************************************************/

 //useless
float  HeightMaForPumpOut()
{

   return 1;
   /*
   float nTemps,nTemps1;
   
   nTemps1 = SelfRunInfo.gfMa/100;
   nTemps = 101325 * pow(1.0-SelfRunInfo.gfHeight/10/44.3,5.255);
   nTemps = nTemps * pow(1.0+0.2*nTemps1*nTemps1,3.5);
   nTemps = nTemps / 96608.67 * pumpOut;
   
   return nTemps; */
}



void ControlModelCalStep(INT16 *step, UINT16 *interval) 
{
  INT16 calTemp,calTt;
  float fCalTemp;
  
  //waiting for last control complete
  if (PumpAdjustInfo.gnPumpPWMChangeCounter)
     return;   
  
  if (SelfRunInfo.gnEngineRunFlag != EF_InAutoProtected) {
    return;
  }

  //protected mode  control pump out to const value
  if (SelfRunInfo.gnEngineRunFlag == EF_InAutoProtected) 
  {
      calTemp = AdditionTestConfig.PumpOutWhenError - PumpAdjustInfo.gnPumpPWMOutCurrent;
  } 
  else 
  {
    //误差更新
    PumpAdjustInfo.Ek_2 = PumpAdjustInfo.Ek_1;
    PumpAdjustInfo.Ek_1 = PumpAdjustInfo.Ek_0; 
    PumpAdjustInfo.Ek_0 = PumpAdjustInfo.gnEngineRPMSet - SelfRunInfo.gfEngineRPMGet;
    PumpAdjustInfo.Ek_0 /= 100;
    // RPMGET cal paramter P   almost linear 
    calTemp = SelfRunInfo.gfEngineRPMGet/100;
    calTemp = calTemp < 150?150:calTemp;
    calTemp = calTemp > 460?460:calTemp;//20190320
    PumpAdjustInfo.Parameter_P = calTemp * 5 /300;  //20181030
   

    PumpAdjustInfo.Parameter_I = 0;
    PumpAdjustInfo.Parameter_D = 0;    
    fCalTemp = PumpAdjustInfo.Parameter_P * PumpAdjustInfo.Ek_0 - PumpAdjustInfo.Parameter_I * PumpAdjustInfo.Ek_1 
            + PumpAdjustInfo.Parameter_D * PumpAdjustInfo.Ek_2;
    calTemp = fCalTemp;
  }
  calTt = PumpAdjustInfo.gnPumpPWMOutCurrent / 8;
  if  (abs(calTemp) > calTt) 
  {
     if  (calTemp<0)
        calTemp = calTt * -1;
     else
        calTemp = calTt;
  }
  calTt = 1;
  calTemp *= calTt; 
  PumpAdjustInfo.maxPlugPump  = SelfProtectConfig.maxPlugPump * calTt;  
  PumpAdjustInfo.minPlugPump  = SelfProtectConfig.minPlugPump * calTt; 
  *interval = abs(calTemp)/16 + 15;//20181101
  *step =  calTemp;
  
  /*根据速度、高度修正  
  if (nCoefficent < 1.0) 
  {
    PumpAdjustInfo.maxPlugPump  *=  nCoefficent; 
    PumpAdjustInfo.minPlugPump  *=  nCoefficent;
  }
  cal pwm set
  fCalTemp = 6.0 * (1.0 + PumpAdjustInfo.gnPumpVoltageSet/65535);
  fCalTemp *= PWMPER67 / 12.0;
  fCalTemp *= nCoefficent;   
  
  calTemp = PumpAdjustInfo.gnPumpPWMOutSet - PumpAdjustInfo.gnPumpPWMOutCurrent;
      
    if  (calTemp >= 150) &&() 
    {
      PumpAdjustInfo.Parameter_P = 1;           
    } 
    else  if ((calTemp > 150)&&(calTemp <= 200))
    {
      PumpAdjustInfo.Parameter_P = 1;
    }
    else  if ((calTemp > 200)&&(calTemp <= 270))
    {
      PumpAdjustInfo.Parameter_P = 1;
    } 
    else  if ((calTemp > 270)&&(calTemp <= 350))
    {
      PumpAdjustInfo.Parameter_P = 2;
    } 
    else  if ((calTemp > 350)&&(calTemp <= 450))
    {
      PumpAdjustInfo.Parameter_P = 2;
    } 
    else 
    {
      PumpAdjustInfo.Parameter_P = 2;  
    }    
  */
  
 
   
}


/********************************************************************************************************
** 函数名称: PWMChannelOut
** 功能描述: 设置各PWM通道输出值
** 输　　入: channel  输出通道 0--7
             hPercent 输出占空比高
             lPercent 输出占空比低
** 输　　出: 无
** 全局变量:  
** 全局常量：略
** 调用模块: 略
** 其它说明：无
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void PWMChannelOut(UINT8 channel,UINT8 hPercent,UINT8 lPercent) 
{
  if (hPercent > 100)
    hPercent = 100;
  if (hPercent == 100)
    lPercent = 0;
  if (lPercent >= 100)
    lPercent = 0;
  switch(channel) 
  {  
    case 0:   PWMDTY0  = hPercent * PWMPER0 / 100; break;
    case 1:  
              if (hPercent < AdditionTestConfig.PWMForStarterInit)      
                  hPercent = AdditionTestConfig.PWMForStarterInit;   
              PWMDTY1  = hPercent * PWMPER1 / 100 +  PWMPER1 / 100 * lPercent / 100; break;
    case 2:   PWMDTY2  = hPercent * PWMPER2 / 100; break;
    case 3:   PWMDTY3  = hPercent * PWMPER3 / 100; break;
    case 4:   PWMDTY4  = hPercent * PWMPER4 / 100; break;
    case 5:   PWMDTY5  = hPercent * PWMPER5 / 100; break;


    case 6:  


              //500HZ 1-2MS 即使 50%-100%   1% 0.02ms 0.5% 0.01ms

              // 24000 -  48000             480       240 
             

              //调用方法 PWMChannelOut(6,0,0) 第一个形参小于50 自动输出定频1Ms 有效值为50以上，99及以下，
              //         PWMChannelOut(6,50,50) 输出 1.01MS 
              //         PWMChannelOut(6,51,0) 输出 1.02MS  
              //         极性错误，记得更换
		if (hPercent < 50)       //最小输出0.8MS 
		{
                   hPercent = 40; 
                   lPercent = 0;
                 }
                  
              PWMDTY67 = PWMPER67 / 100 * hPercent +  PWMPER67 / 100 * lPercent / 100; //需要浮点数运算不?   确认 仿真检查 ZHANH

                                                break;
    default :                                   break;
  }
}

/********************************************************************************************************
** 函数名称: InitHardWare
** 功能描述: 设置主芯片及控制系统所用各功能模块，以便完成各项操作
** 输　　入: 无
** 输　　出: 无
** 全局变量:  
** 全局常量：略
** 调用模块: 略
** 其它说明：无
**
** 作　　者: 
** 日　　期: 
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
void InitHardWare(void) 
{
  PLLModel_Init(4,24,1);            //系统时钟定义
  IOModel_Init();                   //输入输出口定义
  PWMModel_Init(1,1,0,7);           //PWM模块定义 极性 低电平有效，左对齐 启用所有8通道
  SPIModel_Init(24,6,1,0,1,0);      //SPI口定义 6M频率 主控 上升沿 第一个沿 不启用中断 
  SPI1Model_Init(24,6,1,0,1,0);     //SPI1口初始化
  RTIModel_Init(2,1);               //实时时钟定义 启动实时时钟
  /* 通信统一使用测试固件的CAN设置；保留旧SCI函数源码但不初始化串口。 */
  PulsAccumModel_Init(0xFFFF,1,1);  //脉冲累加器定义 初值0XFFFF，事件模式 启用溢出中断
  MDCModel_Init(24,3,0xFFFF,1,1);   //模数递减器定义 3m频率  初值0XFFFF 循环工作模式 溢出中断允许
  if (!CAN0_Init())
  {
    /* 与测试固件一致：CAN初始化失败时保持全部执行器安全并停止启动。 */
    PWMDTY0 = 0U;
    PWMDTY1 = STARTER_STANDBY_COUNTS;
    PWMDTY2 = 0U;
    PWMDTY3 = 0U;
    PWMDTY4 = 0U;
    PWMDTY5 = 0U;
    PWMDTY67 = (UINT16)(PUMP_STANDBY_US * PUMP_COUNTS_PER_US);
    for (;;)
    {
      /* 等待看门狗或重新上电。 */
    }
  }
  EEPROMModel_Init();
  FLASHModel_Init();
  PWMChannelOut(6,40,0);//油泵0.8ms初始化输出 
}

/********************************************************************************************************
** 函数名称: EngineStartOnGround
** 功能描述: 执行发动机地面起动操作。
** 输　　入: 无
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
 void EngineSelfCheck(void) 
 {
    SelfRunInfo.gbEngineSwitchOn = SW_SwitchTest;
    if (CAN0ReciveInfo.gnSourceDeviceID == ID_PLANE_CONTROL) 
    {
      SelfRunInfo.gnEngineRunFlag  = EF_SelfCheckRegular;   
    } 
    else 
    {
      SelfRunInfo.gnEngineRunFlag  = EF_SelfCheckUnRegular;  
    }
    SelfRunInfo.gbEngineSwitchOn = SW_SwitchOFF;
 }



/********************************************************************************************************
** 函数名称: EngineSpeedChange
** 功能描述: 执行发动机转级操作。
** 输　　入: 无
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
void EngineSpeedChange(void)
{
  switch(SelfStartInfo.gnCurrentStep) 
  {
    case 0:
       PumpAdjustInfo.gnEngineRPMSet = AdditionTestConfig.RPMForSpeedChange;
       SelfStartInfo.gnStartCounter  = AdditionTestConfig.TimeDelayForSpeedChange * 100 /2;
       SelfStartInfo.gnCurrentStep   = 1;   
       break; 
    case 1:
       ControlModelCalStep(&(PumpAdjustInfo.gnPumpPWMIncreaseCal),&(PumpAdjustInfo.gnPumpPWMChangeCounter));
       if (SelfStartInfo.gnStartCounter <= 0)
         SelfStartInfo.gnCurrentStep   = 2;   
      break;  
    case 2:
       if ((SelfRunInfo.gfEngineRPMGet >= AdditionTestConfig.RPMForSpeedChange - AdditionTestConfig.RPMForStable)&&
           (SelfRunInfo.gfEngineRPMGet <= AdditionTestConfig.RPMForSpeedChange + AdditionTestConfig.RPMForStable)
          )
          SelfRunInfo.gnEngineRunFlag = EF_SpeedChangeRegular;
        else
          SelfRunInfo.gnEngineRunFlag = EF_SpeedChangeUnRegular; 
      break;
    default : break;  
  }
}
/********************************************************************************************************
** 函数名称: EngineColdStart
** 功能描述: 执行发动机冷吹操作。
** 输　　入: 无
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
void EngineColdStart(void)
{
  UINT8 index;
  switch(SelfStartInfo.gnCurrentStep) 
  {
    case 0: 
      SelfRunInfo.gbEngineSwitchOn = SW_SwitchTest;
      for (index = 0;index <= 6;index++)
        PWMChannelOut(index,0,0);
      SelfStartInfo.gnStartCounter  = AdditionTestConfig.TimeDelayForColdStart * 100 /2;
      PWMDTY1 = 128;   // 12.8ms 20181214
      
      SelfStartInfo.gnCurrentStep   = 1; 
      break;
    case 1:
      if (SelfStartInfo.gnStartCounter <= 0) 
      {
         PWMChannelOut(1,0,0);
         SelfStartInfo.gnCurrentStep   = 2;     
      }
      break;
    case 2:
        if (SelfRunInfo.gfEngineRPMGet >= AdditionTestConfig.RPMForColdStart)
          SelfRunInfo.gnEngineRunFlag = EF_ColdStartRegular;
        else
          SelfRunInfo.gnEngineRunFlag = EF_ColdStartUnRegular;
        SelfRunInfo.gbEngineSwitchOn = SW_SwitchOFF;
      break;
    default :break;
  }


}
/********************************************************************************************************
** 函数名称: EngineFakeStart
** 功能描述: 执行发动机地面起动操作。
** 输　　入: 无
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
void EngineFakeStart(void)
{
  UINT8 index;
  switch(SelfStartInfo.gnCurrentStep) 
  {
    case 0: 
      SelfRunInfo.gbEngineSwitchOn = SW_SwitchTest;
      for (index = 0;index <= 6;index++)
        PWMChannelOut(index,0,0);
      SelfStartInfo.gnStartCounter  = AdditionTestConfig.TimeDelayForFakeStart_P * 100 /2;
      PWMChannelOut(3,100,0);                                         // fule valve1
      PWMChannelOut(6,58,0);          // 湿起油泵1.2ms 
      SelfStartInfo.gnCurrentStep   = 1; 
      break;
    case 1:
      if (SelfStartInfo.gnStartCounter <= 0)                          // time 
      {
        PWMChannelOut(3,0,0);                                         //start fule valve
        PWMChannelOut(6,40,0);  //0.8ms
        PWMDTY1 = 130;   // 20181214 1.28ms
//        PWMChannelOut(1,AdditionTestConfig.PWMForColdStart,0);
        SelfStartInfo.gnCurrentStep   = 2;
      }
      break;
   case 2:
      SelfStartInfo.gnStartCounter  = AdditionTestConfig.TimeDelayForColdStart * 100 /2;
      SelfStartInfo.gnCurrentStep   = 3;
      break;
   case 3:
      if (SelfStartInfo.gnStartCounter <= 0) 
      {
         PWMChannelOut(1,0,0);
         SelfStartInfo.gnCurrentStep   = 4;
      }
      break;   
   case 4:
      if (SelfRunInfo.gfEngineRPMGet >= AdditionTestConfig.RPMForColdStart)
         SelfRunInfo.gnEngineRunFlag = EF_FakeStartRegular;
      else
         SelfRunInfo.gnEngineRunFlag = EF_FakeStartUnRegular;
      SelfRunInfo.gbEngineSwitchOn = SW_SwitchOFF;
      break;
   default :break;
    
  }
}


/********************************************************************************************************
** 函数名称: EngineStartOnGround
** 功能描述: 执行发动机地面起动操作。
** 输　　入: 无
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
void EngineStartOnGround(void)
{
  UINT8 index;
  
  switch(SelfStartInfo.gnCurrentStep) 
  {
    case 0:                                        //prepare to start
              SelfRunInfo.gbEngineSwitchOn = SW_SwitchON;
              for (index = 0;index <= 6;index++)//20180921
                PWMChannelOut(index,0,0);

              LastRunInfoMethod(SM_CMD_CLEAR);    
              SelfInfo.gnCountForStart++;   
              
              SelfRunInfo.gbEngineErrorTemp = 0x00;
              SelfRunInfo.gbProtectedCountInRun = 0x00;
              SelfRunInfo.gbIsRunBeforeT0 = FO_RunningBeforeT0;
              PumpAdjustInfo.gnEngineRPMSet = 0;
              PumpAdjustInfo.maxPlugPump = SelfProtectConfig.maxPlugPump;
              PumpAdjustInfo.minPlugPump = SelfProtectConfig.minPlugPump;
              
              SelfStartInfo.gnStartCounter = SelfStartConfig.maxTimeForStart * 100 / 2;
              SelfStartInfo.gnCurrentStep = 1;
              break;
    case 1:    //igniter hot                                        //output igniter
              PWMChannelOut(0,SelfStartConfig.plugIgniterFinall,0);  // 打开点火器继电器             
              SelfStartInfo.gnStartCommCounter = SelfStartConfig.hotTimeIgniter / 2 * 100;    //初始化点火器预热时间igniter hot timer init
              SelfStartInfo.gnCurrentStep = 2;
              break;           
    case 2  :  //stater start lower PREVENT SPEED EMI
              if (SelfStartInfo.gnStartCommCounter <= SelfStartConfig.hotTimeIgniter / 2 * 10) //起动电机带转 速度上升太快就放缓
              {
                PWMDTY1 = 114;//20181214 1.2ms
                SelfStartInfo.gnCurrentStep = 3;
              }
                   
                   //PWMChannelOut(1,SelfStartConfig.plugStarterOn,0);                          //  cofirm
             // if  ((SelfRunInfo.gfEngineRPMGet >= SelfStartConfig.RPMStartIgnition)
               //      &&(SelfStartInfo.gnStartCommCounter <= 0)) 
              //{
               //    PWMChannelOut(1,0,0);          //CLOSE STARTER
               //    SelfStartInfo.gnCurrentStep = 3;
             // }
              break;
    case 3  : //start fuel ignit            
              if (SelfRunInfo.gfEngineRPMGet >= SelfStartConfig.minRPMInIgnition) 
              {   
                  PWMDTY1 = 115;                                   //main fule valve   20181214 1.12ms
                  LastRunInfo.tempratureWhenStart = SelfRunInfo.gfEngineEGTGet;
                  PWMChannelOut(4,100,0);                                         //打开起动油阀 start fule valve
                  PWMChannelOut(6,60,0);  //油泵起动1.2ms 
                  if(LastRunInfo.tempratureWhenStart < 10)
                  {
                    SelfStartConfig.risenTemprature = 40;
                  } else if(LastRunInfo.tempratureWhenStart < 20)
                  {
                    SelfStartConfig.risenTemprature = 30;
                  } else
                  {
                    SelfStartConfig.risenTemprature = 15;
                  }
                  SelfStartInfo.gnCurrentStep = 4;
              }
              break;
              //  simply process
              //
              // cancel pulse main fule 
             //  cancel start ramp up  may be wrong
             // may start failure 
    case 4  : // start fule ignit success   speed and risen temprature     protect process not success
              if (abs(SelfRunInfo.gfEngineEGTGet - LastRunInfo.tempratureWhenStart) > SelfStartConfig.risenTemprature || 
              SelfRunInfo.gfEngineEGTGet > 70) 
              {
                  PWMChannelOut(6,59,0);         //油泵输出1.2ms
                  PWMChannelOut(3,100,0);        //点火主油阀打开  20190320
//                  PWMChannelOut(4,0,0);          //起动油阀关闭    20190320  20240830修改，屏蔽该行，点火油继续供应
                  PWMDTY1 = 120;                  // 起动电机带转      20181214 1.2ms           //main fule valve   
                  SelfStartInfo.tempTemprature     = SelfRunInfo.gfEngineEGTGet; 
                  SelfStartInfo.gnStartCommCounter = 600; // bakup 300 6秒等待  20240830修改
                  SelfStartInfo.gnCurrentStep      = 5;
              }
              break;
             
    case 5:   //wait for main fule 
              if (SelfStartInfo.gnStartCommCounter <= 300) // bakup 0 小于3秒后 20240830修改 
              {       //may blow off
                  PWMDTY1 = 180;    //20190320 1.52ms
                 // PWMChannelOut(1,SelfStartConfig.plugStarterAfterIgnition,0);  //starter work about 8000  
                  PWMChannelOut(4,0,0);          //起动油阀关闭    20240830修改，增加该行，关闭点火油
                  PWMChannelOut(6,59,0);           //起动机带转，增加油泵输出到1.2ms 
                  PWMChannelOut(2,100,0);        //主油阀打开  20190320
                  PWMChannelOut(3,0,0);        //点火主油阀关闭  20190320
                  PumpAdjustInfo.gnPumpPWMOutCurrent = PWMDTY67;
                  SelfStartInfo.gnCurrentStep        = 6;
              }
              break;                     
    case 6:   
              //increase mainfule make speed increase  while close ingnition system
              if (SelfRunInfo.gfEngineRPMGet < SelfStartConfig.RPMForStartChangePump) 
              {
                if (!PumpAdjustInfo.gnPumpPWMChangeCounter)
                {
                  PumpAdjustInfo.gnPumpPWMChangeCounter = SelfStartConfig.stepTimePumpIncreaseBefore;
                  PumpAdjustInfo.gnPumpPWMIncreaseCal   = SelfStartConfig.stepPumpIncreaseBefore;
                }
              }
              else
              {
                if (!PumpAdjustInfo.gnPumpPWMChangeCounter)
                {
                  PumpAdjustInfo.gnPumpPWMChangeCounter = SelfStartConfig.stepTimePumpIncreaseAfter;
                  PumpAdjustInfo.gnPumpPWMIncreaseCal   = SelfStartConfig.stepPumpIncreaseAfter;    
                }
              }  
              if (SelfRunInfo.gfEngineRPMGet >= SelfStartConfig.RPMForStopIgniter) 
              {
                PWMChannelOut(0,0,0);  //关闭点火器
                PWMChannelOut(4,0,0);  //关闭启动油阀
              }
              if  (SelfRunInfo.gfEngineRPMGet >= SelfStartConfig.RPMForStopStarter)
              {
                PWMChannelOut(1,0,0);  
              }  
              if (SelfRunInfo.gfEngineRPMGet >= SelfStartConfig.RPMForSatrtCalibration) 
              {
                PWMChannelOut(0,0,0);  //关闭点火器
                PWMChannelOut(4,0,0);  //关闭启动油阀
                PWMChannelOut(1,0,0);
                SelfStartInfo.gnStartCommCounter = SelfStartConfig.timeDelayForCalibration * 100 / 2;
                SelfStartInfo.gnCurrentStep        = 7;
              }
              break;
    case 7:   //wait for calibration 
              if (SelfStartInfo.gnStartCommCounter <= 0) 
              {
                SelfRunInfo.gnEngineRunFlag      = EF_EngineStartRegular;   //起动完成
                PumpAdjustInfo.gnEngineRPMSet    = SelfStartConfig.RPMForIdle;
                PumpAdjustInfo.gnPumpPWMOutIdel  = PumpAdjustInfo.gnPumpPWMOutCurrent;   //confirm
              }
              break;          
    default : 
       SelfStartInfo.gnCurrentStep = 0;
    break;
  }  
}

/********************************************************************************************************
** 函数名称: EngineStop
** 功能描述: 执行发动机停车操作。 强制停车中间不允许执行除数据采集外的任何操作
** 输　　入: 无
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
void EngineStop()
{
  UINT8 index;
  INT16 temp;
  //停车状态，停止所有驱动附件工作
                                  //after t0  before t0 window 3s total 10 times
  switch(SelfStartInfo.gnCurrentStep) 
  {
    case 0 :  for (index=0;index<=6;index++) //20180921
                PWMChannelOut(index,0,0);
 
                
              PumpAdjustInfo.gnEngineRPMSet = 0;  
              if (!(LastRunInfo.reasonForStop & 0x8000))
                 LastRunInfo.reasonForStop = SelfRunInfo.gbEngineHaveError;   //记录停车原因
              if (SelfRunInfo.gbIsRunBeforeT0 == FO_RunningAfterT0) 
              {
                SelfStartInfo.gnCurrentStep      = 3;
              } 
              else 
              {
                SelfStartInfo.gnStartCounter     = 6000; 
                SelfStartInfo.gnStartCommCounter = 500;
                SelfStartInfo.gnCurrentStep      = 1;
              }
              break;
              
    case 1 : if (SelfStartInfo.gnStartCommCounter <= 0)
             {
//                PWMChannelOut(1,AdditionTestConfig.PWMForColdStart,0);
                PWMDTY1 = 130;//20181214 1.28ms
                SelfStartInfo.gnStartCommCounter = 300;
                SelfStartInfo.gnCurrentStep = 2; 
             }
             break;   
    case 2 :  
              if(SelfStartInfo.gnStartCounter > 0) 
              {
                 temp = SelfProtectConfig.minTempratureInStop;
                 if  ((SelfRunInfo.gfEngineEGTGet < temp)&&(SelfStartInfo.gnStartCommCounter<=0)) 
                 {
                     SelfStartInfo.gnCurrentStep = 3;
                 } 
                 else 
                 {
                   if ((SelfStartInfo.gnStartCommCounter <= 0) &&(PWMDTY1 <= 112 ))     //20181214 1.04ms
                   {
                      PWMDTY1 = 130;//20181214 1.28ms
                      PWMChannelOut(3,100,0);   
                      PWMChannelOut(6,60,0);  //油泵1.2ms 
 //                     PWMChannelOut(1,AdditionTestConfig.PWMForColdStart,0);
                      SelfStartInfo.gnStartCommCounter = 300;
                   } 
                   else if ((SelfStartInfo.gnStartCommCounter <= 0) &&(PWMDTY1 >= 120 ))  // 20181214 1.12ms
                   {
                      PWMChannelOut(3,0,0);   
                      PWMChannelOut(6,40,0);  //油泵停止 
                      PWMChannelOut(1,0,0);
                      SelfStartInfo.gnStartCommCounter = 700;
                   }
                 }
              } 
              else 
              {
                 SelfStartInfo.gnCurrentStep = 3;
              }
              break;
    case 3 :  
              PWMChannelOut(1,0,0);//起动电机停止
              PWMChannelOut(2,0,0);   
              PWMChannelOut(6,40,0);  //油泵停止 
              //WRITE EERPOM LASTRUNINFO
              LastRunInfoMethod(SM_CMD_WRITE);
              WriteToEEPROM(EE_ADDR_SelfInfo_gnTimeForWorking,SelfInfo.gnTimeForWorking);  
              WriteToEEPROM(EE_ADDR_SelfInfo_gnTimeForStartIn,SelfInfo.gnTimeForStartIn);  
              WriteToEEPROM(EE_ADDR_SelfInfo_gnCountForStart,SelfInfo.gnCountForStart);
              SelfRunInfo.gnEngineRunFlag  = EF_EngineStopRegular;
              SelfRunInfo.gbIsRunBeforeT0  = FO_RunningBeforeT0;
              SelfRunInfo.gbEngineSwitchOn = SW_SwitchOFF; 
              break;
    default : 
        SelfStartInfo.gnCurrentStep = 0;
    break;
  }
}


/********************************************************************************************************
** 函数名称: EngineSpeedGet
** 功能描述: 发动机转速计算函数。
** 输　　入: 无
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
//**-------------------------------------------------------------------------------------------------------
//** 持续改进:本方法只是正常情况下的转速计算方法，没有考虑到滤波等问题 
//** 日　　期: 
//********************************************************************************************************
//发动机转速=脉冲个数/测量时间/7*60
//          =脉冲个数/（1/3*N2*10^6)/7*60
//          =  

UINT16 Sort16(UINT16 X[],UINT8 N)
{
   UINT8 i, j;
   UINT16 temp;
   UINT32 hTemp;
  
  for(i=1;i<N;i++) 
  {
    for(j=1;j<N-i;j++) 
    {
      if(X[j]>X[j+1]) 
      { 
        temp = X[j];
        X[j] = X[j+1];
        X[j+1] = temp;
      }      
    }
  }
  
  hTemp = X[1];
  hTemp+=X[2];
  hTemp+=X[3];
  hTemp /= 3;
   temp= hTemp;
 return temp;
}

INT16 ISort16(INT16 X[],UINT8 N)
{
   UINT8 i, j;
   UINT16 temp;
  
  
  for(i=1;i<N;i++) 
  {
    for(j=1;j<N-i;j++) 
    {
      if(X[j]>X[j+1]) 
      { 
        temp = X[j];
        X[j] = X[j+1];
        X[j+1] = temp;
      }      
    }
  }
 return (X[1] + X[2] + X[3])/3;
}



//转速测量 同时完成排气温度采样和电池电压采样，由于排气温度由通讯获得不用软件滤波

void EngineSpeedGet(void) 
{    
     
  float sTemp;
  
  if (SpeedGetInfo.gbCanCalSpeed)          
  {
    SpeedGetInfo.gbCanCalSpeed = 0;          
    if (SpeedGetInfo.gnPulseCount != 0)    
    {  
      sTemp = ((SpeedGetInfo.gnModuleFlowCount-SpeedGetInfo.gnAlreadyFlowCount)*65536+(0xFFFF-SpeedGetInfo.gnModuleCurrentValue));  //一次转速测量的时间，单位为us
      sTemp = sTemp * pow(10,-6);
      sTemp = sTemp / SpeedGetInfo.gnPulseCount;
      sTemp = 60 / (sTemp / 3);
      sTemp /= SpeedGetInfo.gnPulseCountInOneCircle;
    }
    else            
    {
      sTemp = 0;  
    }       
    SpeedGetInfo.gnEngineRPMArray[SpeedGetInfo.gnEngineRPMCount] = sTemp;
    EngineGetEGT(&SpeedGetInfo.gnEngineEGTArray[SpeedGetInfo.gnEngineRPMCount],
                 &SpeedGetInfo.gnEngineINTArray[SpeedGetInfo.gnEngineRPMCount],
                 &SpeedGetInfo.gnECUInTempArray[SpeedGetInfo.gnEngineRPMCount]);  
    SpeedGetInfo.gnEngineRPMCount++;
    
    // 滤波计算新的发动机转速
    if (SpeedGetInfo.gnEngineRPMCount >= 5) 
    {
      SelfRunInfo.gfEngineRPMGet         = Sort16(SpeedGetInfo.gnEngineRPMArray,SpeedGetInfo.gnEngineRPMCount);      
      SelfRunInfo.gfEngineEGTGet         = ISort16(SpeedGetInfo.gnEngineEGTArray,SpeedGetInfo.gnEngineRPMCount);
      SelfRunInfo.gfEngineINTGet         = ISort16(SpeedGetInfo.gnEngineINTArray,SpeedGetInfo.gnEngineRPMCount);      
      //根据当前传感器取大值   
      if (SelfRunInfo.gfEngineEGTGet == 2047)
       SelfRunInfo.gfEngineEGTGet = SelfRunInfo.gfEngineINTGet;
      if ((SelfRunInfo.gfEngineEGTGet!=2047) &&(SelfRunInfo.gfEngineINTGet))
        SelfRunInfo.gfEngineEGTGet       = SelfRunInfo.gfEngineEGTGet> SelfRunInfo.gfEngineINTGet?SelfRunInfo.gfEngineEGTGet:SelfRunInfo.gfEngineINTGet;  
      SelfRunInfo.gfECUInnerTemp         = ISort16(SpeedGetInfo.gnECUInTempArray,SpeedGetInfo.gnEngineRPMCount);
      SpeedGetInfo.gnEngineRPMCount      = 0;  
    }
    SpeedGetInfo.gnStartPulseArrive      = 0;     //
    SpeedGetInfo.gnAlreadyFlowCount      = 0;
    SpeedGetInfo.gnModuleFlowCount       = 0;
    SpeedGetInfo.gnPulseCount            = SelfRunInfo.gfEngineRPMGet/SpeedGetInfo.gnPulseConst + 1;
    PACTL_PAOVI = 1;  //使能溢出中断  
    PACN32 = 0xFFFF;  //等待同步脉冲
    MCCTL_MCEN  = 1;  //开始计数 
  }      
}
/********************************************************************************************************
** 函数名称: Pulse_Over_Flow
** 功能描述: 脉冲累加器溢出中断程序
** 输　　入: 无
** 输　　出: 无
** 全局变量: 略
** 全局常量：略
** 调用模块: 略
** 其它说明：第一个上升沿到达时，在最长限制时间内，如果选择此时，重新开始最长限制时间 计时，则有可能出现
             极端情况：最长限制时间即将到临，上升沿到达，则开始重新计时，虽然这样不影响转速计算，但是最长
             限制时间可能拉长一倍，因此选择，在上升沿到达时，只重新对本次计时 重新开始 ，则
             最长限制时间将 拉长（ 0---65535）*0.33333us ，及 最长限制时间 为:
               (12~13)*65536*1/3 us= 0.26214s ~~~~ 0.283989s
             上述情况为：最长限制时间内所需 脉冲未全部到达情况，该情况发生在以下情况下：
             1。低转速 比如 4HZ以下；
             2。转速极快下降，比如：从最高转速迅速降到慢车
             3。测量未完成时，转速信号丢失！
             正常情况下所需测量脉冲都在该最长限制时间内！  
**
** 作　　者: 
** 日　　期:
**-------------------------------------------------------------------------------------------------------
** 修 改 人: 
** 日　　期: 
********************************************************************************************************/
#pragma CODE_SEG NON_BANKED
void interrupt 17 Pulse_Over_Flow() 
{  
  if (SpeedGetInfo.gnStartPulseArrive)  //所需脉冲数全部到达
  {  
    PACTL_PAOVI                       = 0;      //disable PA interrupt.
    SpeedGetInfo.gnModuleCurrentValue = MCCNT;  //read time 
    MCCTL_MCEN                        = 0;      //disable module counter 写0 时，将自动回位 0xFFFF！
    SpeedGetInfo.gbCanCalSpeed        = 1;      //等待转速计算  
  } 
  else    //同步脉冲到达
  {
    SpeedGetInfo.gnStartPulseArrive = 1;
    SpeedGetInfo.gnPulseCount       = SelfRunInfo.gfEngineRPMGet/SpeedGetInfo.gnPulseConst + 1; 
    PACN32                          = 0xFFFF - SpeedGetInfo.gnPulseCount + 1;  //装载 要计算脉冲数
    SpeedGetInfo.gnAlreadyFlowCount = SpeedGetInfo.gnModuleFlowCount;
    MCCTL_MCEN                      = 0;      //重新装载初值            
    MCCTL_MCEN                      = 1;      //开始计数    
  }
  PAFLG_PAOVF          = 1; //write 1 to clear interrupt flag.
}
#pragma CODE_SEG DEFAULT

/********************************************************************************************************
** 函数名称: Module_DownTo_Zero
** 功能描述: 递减计数器到零中断
             当时钟为3MHz时，模数递减计数器回零溢出一次的时间为
             t=1/3*65536*10^(-3)=21.845ms
** 输　　入: 无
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
//MDC goto zero interrupt 

//模数递减计数器溢出中断一次的时间为65536*1/3*10^(-6)=21.845ms
#pragma CODE_SEG NON_BANKED
void interrupt 26 Module_DownTo_Zero() 
{  
  //最大时间限制到，时间为1/3*65536*5*10^(-3)= 305.83ms
  if ((SpeedGetInfo.gnModuleFlowCount > 8))   //3MHZ // 20180819 4改为8 
  {
    SpeedGetInfo.gnPulseCount = PACN32 - (0xFFFF - SpeedGetInfo.gnPulseCount + 1); //PACN32 脉冲数 = 当前计数 - 初始装载值   
    SpeedGetInfo.gnModuleCurrentValue = MCCNT;                  //read time 
    PACTL_PAOVI = 0;                               // disable PA overflow interrupt.
    MCCTL_MCEN  = 0;                               // disable Module counter;
    SpeedGetInfo.gbCanCalSpeed = 1;                             // 等待转速计算  
  } 
  else 
  { 
    SpeedGetInfo.gnModuleFlowCount += 1;    //模数递减计数器溢出次数计数
  }
  MCFLG_MCZF = 1;                           //写1清模数计数器下溢出中断标志
}
#pragma CODE_SEG DEFAULT
/********************************************************************************************************
** 函数名称: ISR_time_clock
** 功能描述: 时钟中断服务程序，定时间隔为0.02048秒。
** 输　　入: 无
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
#pragma CODE_SEG NON_BANKED
void interrupt 7 ISR_time_clock()
{
  if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchON) &&
       (SelfRunInfo.gnEngineRunFlag != EF_InEngineStop)
     )
  {
    if (SelfRunInfo.gnEngineRunFlag == EF_EngineStartRegular ||
        SelfRunInfo.gnEngineRunFlag == EF_InSpeedChange ||
        SelfRunInfo.gnEngineRunFlag == EF_SpeedChangeRegular ||
        SelfRunInfo.gnEngineRunFlag == EF_SpeedChangeUnRegular)
    {
      // PID speed control in the 4 speed-control states
      PumpAdjustInfo.gnPumpPWMIncreaseCal = (INT16)PumpPID_Tick(
          (float)PumpAdjustInfo.gnEngineRPMSet,
          (float)SelfRunInfo.gfEngineRPMGet,
          (float)PumpAdjustInfo.gnPumpPWMOutCurrent,
          (float)PumpAdjustInfo.minPlugPump,
          (float)PumpAdjustInfo.maxPlugPump);     // fix 1: semicolon
    } else {
      PumpPID_Stop();
    }

    //要改 RPM 错误 要考虑
    if (PumpAdjustInfo.gnPumpPWMIncreaseCal != 0) 
    {
      if (!SelfRunInfo.gbEngineHaveError) 
      {
        if ((SelfRunInfo.gfEngineRPMGet <= SelfProtectConfig.minRPMInRuntime) && (PumpAdjustInfo.gnPumpPWMIncreaseCal < 0))
          PumpAdjustInfo.gnPumpPWMIncreaseCal = 0;
        if ((SelfRunInfo.gfEngineRPMGet >= SelfProtectConfig.maxRPMAllowed) && (PumpAdjustInfo.gnPumpPWMIncreaseCal > 0))
          PumpAdjustInfo.gnPumpPWMIncreaseCal = 0;  
      }
      if ((PumpAdjustInfo.gnPumpPWMIncreaseCal < 0) && (PumpAdjustInfo.gnPumpPWMOutCurrent < abs(PumpAdjustInfo.gnPumpPWMIncreaseCal)))
          PumpAdjustInfo.gnPumpPWMIncreaseCal = 0;
      PumpAdjustInfo.gnPumpPWMOutCurrent += PumpAdjustInfo.gnPumpPWMIncreaseCal;
      if (PumpAdjustInfo.gnPumpPWMOutCurrent > PumpAdjustInfo.maxPlugPump)
        PumpAdjustInfo.gnPumpPWMOutCurrent = PumpAdjustInfo.maxPlugPump;
      if (PumpAdjustInfo.gnPumpPWMOutCurrent < PumpAdjustInfo.minPlugPump)
        PumpAdjustInfo.gnPumpPWMOutCurrent = PumpAdjustInfo.minPlugPump;
      PWMDTY67 = PumpAdjustInfo.gnPumpPWMOutCurrent;
      PumpAdjustInfo.gnPumpPWMIncreaseCal = 0;
    } 
    SelfRunInfo.gnStartTime++;
    if(SelfRunInfo.gnStartTime >= 50)     //  total starin time 
    {
      SelfRunInfo.gnStartTime = 0; 
      SelfInfo.gnTimeForStartIn++;
      LastRunInfo.allRunTime++;
      if (SelfRunInfo.gnEngineRunFlag == EF_InEngineStart) 
        LastRunInfo.startRunTime++;    
    }
    if (LastRunInfo.RunFlag < SelfRunInfo.gnEngineRunFlag)
      LastRunInfo.RunFlag = SelfRunInfo.gnEngineRunFlag; 
    if (LastRunInfo.maxPumpPWM < PWMDTY67)
      LastRunInfo.maxPumpPWM = PWMDTY67; 
    if (LastRunInfo.maxRPM < SelfRunInfo.gfEngineRPMGet)
      LastRunInfo.maxRPM = SelfRunInfo.gfEngineRPMGet;   
    if (LastRunInfo.maxTempratureInRun < SelfRunInfo.gfEngineEGTGet)
      LastRunInfo.maxTempratureInRun = SelfRunInfo.gfEngineEGTGet;
    if (LastRunInfo.maxRPMSet < PumpAdjustInfo.gnEngineRPMSet)
      LastRunInfo.maxRPMSet = PumpAdjustInfo.gnEngineRPMSet;
  } else {
    PumpPID_Stop();
  }
  
  SelfRunInfo.gnWorkingTime++;            //total working time
  if(SelfRunInfo.gnWorkingTime >= 3000) 
  {
    SelfInfo.gnTimeForWorking++;
    SelfRunInfo.gnWorkingTime = 0;    
  }
  if (PumpAdjustInfo.gnPumpPWMChangeCounter)
    PumpAdjustInfo.gnPumpPWMChangeCounter--;
  if (SelfStartInfo.gnStartCounter)
    SelfStartInfo.gnStartCounter--;
  if (SelfStartInfo.gnStartCommCounter)
    SelfStartInfo.gnStartCommCounter--;
  if (SelfRunInfo.gnEngineErrorCounter)
    SelfRunInfo.gnEngineErrorCounter--;
  if (SelfRunInfo.gnEngineNoErrorCounter)
    SelfRunInfo.gnEngineNoErrorCounter--;
  if (CAN0ReciveInfo.gbReciveCounter)
    CAN0ReciveInfo.gbReciveCounter--;
  
  CRGFLG = 0x80;     // 清实时中断标志位
}
#pragma CODE_SEG DEFAULT

/********************************************************************************************************
** 函数名称: CAN0_SendFrame
** 功能描述: CAN口0信息返回子程序。
** 输　　入: 无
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
** 修改内容：
**********************************************************************************************/
void CAN0_SendFrame(void)
{
  UINT8 index;
  UINT8 bufferMask;
  UINT16 frameCounter;

  bufferMask = (UINT8)(CAN0TFLG & 0x07U);
  if (bufferMask == 0U)
    return;

  CAN0TBSEL = bufferMask;
  bufferMask = CAN0TBSEL;
  frameCounter = (UINT16)(CAN0ReciveInfo.gnFrameCounter & 0x0FFFU);

  /* 与测试固件统一：应答ID族为0x08268000 | RequestCounter。 */
  CAN0TXIDR0 = 0x41U;
  CAN0TXIDR1 = 0x3DU;
  CAN0TXIDR2 = (UINT8)(frameCounter >> 7);
  CAN0TXIDR3 = (UINT8)((frameCounter & 0x7FU) << 1);
  for (index = 0U; index < CAN0SendInfo.gnFrameDataLength; index++)
    *(&CAN0TXDSR0 + index) = CAN0SendInfo.gnCAN0_SendBuf[index];
  CAN0TXDLR = CAN0SendInfo.gnFrameDataLength;
  CAN0TXTBPR = 0U;
  CAN0TFLG = bufferMask;
}
/********************************************************************************************************
** 函数名称: SCI0_SendMessage
** 功能描述: 串口口0信息返回子程序。
** 输　　入: 无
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
** 修改内容：
**********************************************************************************************/

void SCI0_SendMessage(UINT8 nFlag) 
{
  UINT8 i;
  UINT8 nTxBuf[30];
  UINT8 nBufCount;

  nBufCount  = -1;
  nTxBuf[0]  = 0xFF;
  nTxBuf[1]  = 0xFF;
  nTxBuf[2]  = nFlag;
  switch (nFlag) 
  {
   //send self info
   case 0x10:   
         nTxBuf[3] = SelfInfo.mYear & 0xFF;
         nTxBuf[4] = SelfInfo.mYear >> 8;        
         nTxBuf[5] = SelfInfo.mMonth;
         nTxBuf[6] = SelfInfo.mDay;
         nTxBuf[7] = SelfInfo.versionSoftware & 0xFF;
         nTxBuf[8] = SelfInfo.versionSoftware >> 8;
         nTxBuf[9] = SelfInfo.versionHardware & 0xFF;
         nTxBuf[10] = SelfInfo.versionHardware >> 8;     
         nTxBuf[11] = SelfInfo.orderBatch & 0xFF; 
         nTxBuf[12] = SelfInfo.orderBatch >> 8;        
         nTxBuf[13] = SelfInfo.orderSort & 0xFF;  
         nTxBuf[14] = SelfInfo.orderSort >> 8;       
         nTxBuf[15] = SelfInfo.gnTimeForWorking & 0xFF; 
         nTxBuf[16] = SelfInfo.gnTimeForWorking >> 8; 
         nTxBuf[17] = SelfInfo.gnTimeForStartIn & 0xFF; 
         nTxBuf[18] = SelfInfo.gnTimeForStartIn >> 8;
         nTxBuf[19] = SelfInfo.gnCountForStart  & 0xFF;
         nTxBuf[20] = SelfInfo.gnCountForStart >> 8;   
         nTxBuf[21] = 0;
         nBufCount = 22;
      break;
    //send lastruninfo   
    case 0x20:
         nTxBuf[3] = LastRunInfo.allRunTime & 0xFF;
         nTxBuf[4] = LastRunInfo.allRunTime >> 8;  
         nTxBuf[5] = LastRunInfo.startRunTime & 0xFF;
         nTxBuf[6] = LastRunInfo.startRunTime >> 8;  
         nTxBuf[7] = LastRunInfo.RunFlag;
         nTxBuf[8] = LastRunInfo.reasonForStop & 0xFF;
         nTxBuf[9] = LastRunInfo.reasonForStop >> 8; 
         nTxBuf[10] = LastRunInfo.RPMChangeCount;
         nTxBuf[11] = LastRunInfo.maxTempratureInRun & 0xFF;
         nTxBuf[12] = LastRunInfo.maxTempratureInRun >> 8;
         nTxBuf[13] = LastRunInfo.tempratureWhenStart & 0xFF;
         nTxBuf[14] = LastRunInfo.tempratureWhenStart >> 8;
         nTxBuf[15] = LastRunInfo.maxRPM & 0xFF;
         nTxBuf[16] = LastRunInfo.maxRPM >> 8; 
         nTxBuf[17] = LastRunInfo.maxPumpPWM & 0xFF;
         nTxBuf[18] = LastRunInfo.maxPumpPWM >> 8; 
         nTxBuf[19] = LastRunInfo.maxRPMSet & 0xFF;
         nTxBuf[20] = LastRunInfo.maxRPMSet >> 8; 
         nTxBuf[21] = LastRunInfo.IsRunAfterT0;
         nBufCount = 22;
      break;
    default: break;
  }  
  //计算并发送数据
  for (i = 0;i < nBufCount;i++)
  {
    SCI0DRL = nTxBuf[i];
    while (!SCI0SR1_TDRE);    // 等待TDRE标志为真（数据发送完毕）
    if ((i >= 2) && (i != nBufCount-1))
      nTxBuf[nBufCount-1] = nTxBuf[nBufCount-1] ^ nTxBuf[i];          
  }  
}

/********************************************************************************************************
** 函数名称: SCI0_ProcessMessages
** 功能描述: 处理串口0缓冲区数组
** 输　　入: 无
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
void CAN0_ProcessFrame(void) 
{

  UINT8 index;
  UINT16 calTemp;
  
  if (CAN0ReciveInfo.gbCanProcessMessage == 0x10) 
  {
     //根据当前运行状态 响应不同的命令 仅为切换状态 状态真实变化为主函数
     switch(CAN0ReciveInfo.gnCAN0_ReciveBuf[0]) 
     {
        case FO_SelfCheckResult :                    // FREE 自检
             // one order one back        alway inselfcheck
             //  prevent repeat   same order must change to implement
             if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchOFF) && 
                 (SelfRunInfo.gnEngineRunFlag != EF_SelfCheckRegular) && 
                 (SelfRunInfo.gnEngineRunFlag != EF_SelfCheckUnRegular)
                )
             {
                SelfRunInfo.gnEngineRunFlag  =  EF_InSelfCheck;    
             }
             break;      
             
        case FO_PumpControl :       //only speedchangeregular
             if (SelfRunInfo.gnEngineRunFlag == EF_SpeedChangeRegular)
             { 
                //物理转速控制
                calTemp =  CAN0ReciveInfo.gnCAN0_ReciveBuf[2] *  256;
                calTemp += CAN0ReciveInfo.gnCAN0_ReciveBuf[1];
                
                if ((calTemp >=SelfProtectConfig.MinSpeedPercentage) &&(calTemp <=SelfProtectConfig.MaxSpeedPercentage)) 
                {
                  calTemp *= 46;//20190320
                  //calTemp *= 30;
                  //calTemp += 15000;//20181022
                  
                  if(PumpAdjustInfo.gnEngineRPMSet != calTemp)
                  {
                    PumpAdjustInfo.gnEngineRPMSet = calTemp;
                    LastRunInfo.RPMChangeCount++;
                  }   
                }
                //t0 can't in one run 
                if ((SelfRunInfo.gbIsRunBeforeT0 != FO_RunningAfterT0) && 
                    (CAN0ReciveInfo.gnCAN0_ReciveBuf[4] == FO_RunningAfterT0))
                {
                   SelfRunInfo.gbIsRunBeforeT0 = FO_RunningAfterT0;   
                }
                //0 to 0.99MA
                if (CAN0ReciveInfo.gnCAN0_ReciveBuf[5] < 100) 
                {
                   SelfRunInfo.gfMa     = CAN0ReciveInfo.gnCAN0_ReciveBuf[5];
                }
                //0 to 9.0KM
                if (CAN0ReciveInfo.gnCAN0_ReciveBuf[6] < 100) 
                {
                   SelfRunInfo.gfHeight = CAN0ReciveInfo.gnCAN0_ReciveBuf[6];
                }
             }      
             break;          
        case FO_EngineStart :                  //起动
             if (SelfRunInfo.gbEngineSwitchOn == SW_SwitchOFF) 
             {
                SelfRunInfo.gnEngineRunFlag  =  EF_InEngineStart; // run steady 
                SelfStartInfo.gnCurrentStep  = 0;
             }
             break;
        case FO_EngineStop :                  //停车
             if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchON) &&
                 (SelfRunInfo.gnEngineRunFlag  != EF_InEngineStop))
             {
                LastRunInfo.reasonForStop   |= (0x80 << 8);  
                SelfRunInfo.gnEngineRunFlag = EF_InEngineStop;  //STOP STEADY     
                SelfStartInfo.gnCurrentStep = 0;
             }    
             break;
        case FO_SpeedChange :                 //SPEED CHANGE
             if (SelfRunInfo.gnEngineRunFlag == EF_EngineStartRegular)
             {
                SelfRunInfo.gnEngineRunFlag = EF_InSpeedChange;  //STOP STEADY
                SelfStartInfo.gnCurrentStep = 0;
             }
             break;
        case FO_ColdStart :   
             if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchOFF) &&
                 (SelfRunInfo.gnEngineRunFlag != EF_ColdStartRegular) && 
                 (SelfRunInfo.gnEngineRunFlag != EF_ColdStartUnRegular)
                )
             {
                SelfRunInfo.gnEngineRunFlag = EF_InColdStart;  //STOP STEADY
                SelfStartInfo.gnCurrentStep = 0;
             }
             break;
        case FO_FakeStart :
             if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchOFF) &&
                 (SelfRunInfo.gnEngineRunFlag != EF_FakeStartRegular) && 
                 (SelfRunInfo.gnEngineRunFlag != EF_FakeStartUnRegular)
                )
             {
                SelfRunInfo.gnEngineRunFlag = EF_InFakeStart;  //STOP STEADY
                SelfStartInfo.gnCurrentStep = 0;
             }
             break;    
        default : break;
     }
     
     // 根据当前状态返回数据     如返回数据间隔不满足 可将本段代码提取发送
     CAN0SendInfo.gnSourceDeviceID = ID_ENGINE_ECU;
     CAN0SendInfo.gnTargetDeviceID = ID_PLANE_CONTROL;   
     CAN0SendInfo.gnFrameOrder     = CAN0ReciveInfo.gnFrameOrder;
     CAN0SendInfo.gnExternFlag     = FF_ExternalFlag;  
     CAN0SendInfo.gnFrameCounter   = CAN0ReciveInfo.gnFrameCounter;  
     CAN0SendInfo.gnRemoteRequest  = FF_RemoteRequest;
     CAN0SendInfo.gnFrameDataLength = 0x08;
     
     if (CAN0ReciveInfo.gnCAN0_ReciveBuf[3] < 0x02) 
     {
         CAN0SendInfo.gnFrameSteady    =  FF_FrameFirst;
         CAN0SendInfo.gnCAN0_SendBuf[0] = SelfRunInfo.gnEngineRunFlag;  
         CAN0SendInfo.gnCAN0_SendBuf[1] = 0;
         if (SelfRunInfo.gnEngineRunFlag == EF_InEngineStop) 
         {
            if (!(LastRunInfo.reasonForStop>>15)) 
               CAN0SendInfo.gnCAN0_SendBuf[1] |= 0x01;
         }
         if (SelfRunInfo.gbEngineHaveError)
            CAN0SendInfo.gnCAN0_SendBuf[1] |= 0x02;
         if ((SelfRunInfo.gbEngineHaveError & (ERE_EGT_DISCON << 8)) ||
             (SelfRunInfo.gbEngineHaveError & 0x60))
            CAN0SendInfo.gnCAN0_SendBuf[1] |= 0x04;
         CAN0SendInfo.gnCAN0_SendBuf[2] = SelfRunInfo.gbEngineHaveError & 0xFF;
         CAN0SendInfo.gnCAN0_SendBuf[3] = SelfRunInfo.gbEngineHaveError >> 8; 
         CAN0SendInfo.gnCAN0_SendBuf[4] = SelfInfo.versionSoftware & 0xFF;
         CAN0SendInfo.gnCAN0_SendBuf[5] = SelfInfo.versionSoftware >> 8;
         CAN0SendInfo.gnCAN0_SendBuf[6] = SelfRunInfo.gbIsRunBeforeT0 ;
         //附件输出状态
         CAN0SendInfo.gnCAN0_SendBuf[7] = 0;
         for(index=0;index<7;index++) 
         {
            if (index ==1) 
            {
               if  (*(&PWMDTY0 + index) > 10)
                CAN0SendInfo.gnCAN0_SendBuf[7] |= 1<<index;
            } 
            else 
            {
               if  (*(&PWMDTY0 + index) > 0)
                CAN0SendInfo.gnCAN0_SendBuf[7] |= 1<<index;
            }
         }  
     } 
     else 
     {
         CAN0SendInfo.gnFrameSteady    =  FF_FrameEnd;
         CAN0SendInfo.gnCAN0_SendBuf[0] = SelfRunInfo.gfEngineRPMGet & 0xFF;
         CAN0SendInfo.gnCAN0_SendBuf[1] = SelfRunInfo.gfEngineRPMGet >> 8;
         CAN0SendInfo.gnCAN0_SendBuf[2] = SelfRunInfo.gfEngineEGTGet & 0xFF;
         CAN0SendInfo.gnCAN0_SendBuf[3] = SelfRunInfo.gfEngineEGTGet >> 8 ;
         if(PWMDTY67 <= 21600){
         CAN0SendInfo.gnCAN0_SendBuf[4] = 0x00 & 0xFF;
         CAN0SendInfo.gnCAN0_SendBuf[5] = 0x00 >> 8;
         }
         else{
         CAN0SendInfo.gnCAN0_SendBuf[4] = (PWMDTY67 - 21600) / 5 & 0xFF;
         CAN0SendInfo.gnCAN0_SendBuf[5] = (PWMDTY67 - 21600) / 5 >> 8;
         }
         CAN0SendInfo.gnCAN0_SendBuf[6] = PumpAdjustInfo.gnEngineRPMSet & 0xFF;
         CAN0SendInfo.gnCAN0_SendBuf[7] = PumpAdjustInfo.gnEngineRPMSet >> 8;
     }     
     CAN0_SendFrame(); 
     CAN0ReciveInfo.gbCanProcessMessage = 0x00;
     CAN0RFLG = 0x01;    /* Clear RXF */
  }
}

/********************************************************************************************************
** 函数名称: CAN0_Recceiver
** 功能描述: CAN口0接收中断服务程序
** 输　　入: 无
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
#pragma CODE_SEG NON_BANKED 

void interrupt 37 ISR_CAN0Error(void)
{
  ContinuousTest_ReportFault(TEST_FAULT_CAN);
  gIgniterCanErrorFlag = 1U;
  Igniter_Stop();
  StarterMotor_ReportFault(STARTER_FAULT_CAN_ERROR);
  gIntegratedMode = INTEGRATED_MODE_ENGINE;

  if ((SelfRunInfo.gbEngineSwitchOn == SW_SwitchON) &&
      (SelfRunInfo.gnEngineRunFlag != EF_InEngineStop))
  {
    LastRunInfo.reasonForStop |= (0x80U << 8);
    SelfRunInfo.gnEngineRunFlag = EF_InEngineStop;
    SelfStartInfo.gnCurrentStep = 0U;
  }
  CAN0RFLG = 0x02U;
}
  
void interrupt 38 CAN0_RecceiverFull(void)
{
  UINT8 index;
  UINT8 command;
  UINT16 frameCounter;

  CAN0RIER_RXFIE = 0;
  if ((CAN0RXIDR0 == 0x14U) &&
      (CAN0RXIDR1 == 0x3CU) &&
      ((CAN0RXIDR2 & 0xE0U) == 0x80U) &&
      ((CAN0RXIDR3 & 0x01U) == 0U) &&
      ((CAN0RXDLR & 0x0FU) == CAN_DATA_LENGTH))
  {
    command = CAN0RXDSR0;
    frameCounter =
      (UINT16)(((UINT16)(CAN0RXIDR2 & 0x1FU) << 7) |
               ((UINT16)CAN0RXIDR3 >> 1));

    if (IsSupportedCommand(command))
    {
      if (!gCanRxPending)
      {
        for (index = 0U; index < CAN_DATA_LENGTH; index++)
          gCanRxData[index] = *(&CAN0RXDSR0 + index);
        gCanRxFrameCounter = frameCounter;
        gCanRxPending = 1U;
      }
    }
    else if (CAN0ReciveInfo.gbCanProcessMessage == 0U)
    {
      CAN0ReciveInfo.gnSourceDeviceID = CAN0RXIDR0 >> 4;
      CAN0ReciveInfo.gnTargetDeviceID = CAN0RXIDR0 & 0x0FU;
      CAN0ReciveInfo.gnFrameSteady = CAN0RXIDR1 >> 5;
      CAN0ReciveInfo.gnExternFlag = (CAN0RXIDR1 & 0x18U) >> 3;
      CAN0ReciveInfo.gnFrameOrder =
        (UINT8)(((CAN0RXIDR1 & 0x07U) << 3) | (CAN0RXIDR2 >> 5));
      CAN0ReciveInfo.gnFrameCounter = frameCounter;
      CAN0ReciveInfo.gnRemoteRequest = CAN0RXIDR3 & 0x01U;
      CAN0ReciveInfo.gnFrameDataLength = CAN_DATA_LENGTH;
      for (index = 0U; index < CAN_DATA_LENGTH; index++)
        CAN0ReciveInfo.gnCAN0_ReciveBuf[index] = *(&CAN0RXDSR0 + index);
      CAN0ReciveInfo.gbCanProcessMessage = 0x10U;
      CAN0ReciveInfo.gbReciveCounter =
        SelfProtectConfig.maxCANDisconnectTime * 100U / 2U;
    }
  }
  CAN0RFLG = CAN0RFLG_RXF_MASK;
  CAN0RIER_RXFIE = 1;
}     
#pragma CODE_SEG DEFAULT 
/********************************************************************************************************
** 函数名称: SCI0_ProcessMessages
** 功能描述: 串口0接收处理函数
** 输　　入: 无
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
void SCI0_ProcessMessages() 
{
   UINT8 tempData;
  
  if ( SCI0ReciveInfo.gbCanProcessMessage == 0x10) 
  {
      SCI0ReciveInfo.gbCanProcessMessage  = 0; 
      tempData = SCI0ReciveInfo.gnSCI0_RxBuf[0] ^
                 SCI0ReciveInfo.gnSCI0_RxBuf[1] ^
                 SCI0ReciveInfo.gnSCI0_RxBuf[2] ^
                 SCI0ReciveInfo.gnSCI0_RxBuf[3]; 
      if (SCI0ReciveInfo.gnSCI0_RxBuf[4] ==  tempData) 
      {
       //获取帧类型
       tempData = SCI0ReciveInfo.gnSCI0_RxBuf[0];
       switch(tempData) 
       { 
          //LASTRUNINFO TRANS THROW SCI
          case 0x10: 
               SCI0_SendMessage(0x10);           
               break;   
          case 0x20: 
               SCI0_SendMessage(0x20);           
               break;   
          //附件控制指令 空闲状态允许               
          case 0x30:
            if (SelfRunInfo.gbEngineSwitchOn == SW_SwitchOFF) 
            {  
              if (SCI0ReciveInfo.gnSCI0_RxBuf[1]  == 0x01)
                PWMChannelOut(0,SCI0ReciveInfo.gnSCI0_RxBuf[2],SCI0ReciveInfo.gnSCI0_RxBuf[3]);
              if (SCI0ReciveInfo.gnSCI0_RxBuf[1]  == 0x02)
                PWMChannelOut(1,SCI0ReciveInfo.gnSCI0_RxBuf[2],SCI0ReciveInfo.gnSCI0_RxBuf[3]);
              if (SCI0ReciveInfo.gnSCI0_RxBuf[1]  == 0x04)
                PWMChannelOut(2,SCI0ReciveInfo.gnSCI0_RxBuf[2],SCI0ReciveInfo.gnSCI0_RxBuf[3]);
              if (SCI0ReciveInfo.gnSCI0_RxBuf[1]  == 0x08)
                PWMChannelOut(3,SCI0ReciveInfo.gnSCI0_RxBuf[2],SCI0ReciveInfo.gnSCI0_RxBuf[3]);
              if (SCI0ReciveInfo.gnSCI0_RxBuf[1]  == 0x10)
                PWMChannelOut(4,SCI0ReciveInfo.gnSCI0_RxBuf[2],SCI0ReciveInfo.gnSCI0_RxBuf[3]);
              if (SCI0ReciveInfo.gnSCI0_RxBuf[1]  == 0x20)
                PWMChannelOut(5,SCI0ReciveInfo.gnSCI0_RxBuf[2],SCI0ReciveInfo.gnSCI0_RxBuf[3]);
              if (SCI0ReciveInfo.gnSCI0_RxBuf[1]  == 0x40)
                PWMChannelOut(6,SCI0ReciveInfo.gnSCI0_RxBuf[2],SCI0ReciveInfo.gnSCI0_RxBuf[3]);
            }
         break;      
         default: break; 
       }
      }    
    SCI0CR2_RIE = 1;      //一帧数据处理完毕，重新接收下一帧数据
  }
}


/********************************************************************************************************
** 函数名称: SCI0_Recceiver
** 功能描述: 串口0接收中断服务程序
** 输　　入: 无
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
#pragma CODE_SEG NON_BANKED
void interrupt 20 SCI0_Recceiver()
{

   UINT8  tempRxData;
  
  SCI0CR2_RIE = 0;	                         // 暂时禁止串口0中断
  tempRxData = SCI0SR1;                      // 通过读串口0状态寄存器来清除其标志（不能写0）
  tempRxData = SCI0DRL;                      // 读取串口0缓冲区中的数据
  if (!SCI0ReciveInfo.gbCanRxdData) 
  {     
    if ((tempRxData == 0xFF) &&(SCI0ReciveInfo.gnSCI0_RxBuf[0] == 0xFF))
    {
      SCI0ReciveInfo.gbCanRxdData = 1;
      SCI0ReciveInfo.gnRxdCnt =0;
      SCI0ReciveInfo.gnSCI0_RxBuf[0] = 0;
      SCI0ReciveInfo.gnSCI0_RxBuf[1] = 0;
      SCI0ReciveInfo.gnSCI0_RxBuf[2] = 0;
      SCI0ReciveInfo.gnSCI0_RxBuf[3] = 0;
      SCI0ReciveInfo.gnSCI0_RxBuf[4] = 0;
    } 
    else 
    {  
      SCI0ReciveInfo.gnSCI0_RxBuf[0] = tempRxData; 
    }
  } 
  else                                         // 避免 是转速设置命令时，使接收缓冲区混乱
  {
    SCI0ReciveInfo.gnSCI0_RxBuf[SCI0ReciveInfo.gnRxdCnt] = tempRxData;       // 将接收数据放进接收缓冲区
    SCI0ReciveInfo.gnRxdCnt++;                                // 接收数据个数累加1
  }                            
  //数据全部到达则等待处理数据，并暂时屏蔽中断 
  if (SCI0ReciveInfo.gnRxdCnt >= 5) 
  {
     SCI0ReciveInfo.gbCanRxdData = 0;
     SCI0ReciveInfo.gnRxdCnt =0;
     SCI0ReciveInfo.gbCanProcessMessage = 0x10;
  } 
  else 
  {
     SCI0CR2_RIE = 1;	
  }
}

#pragma CODE_SEG DEFAULT
 
  
  
  
/********************************************************************************************************
** 函数名称: EngineGetEGT
** 功能描述: 通过SPI读取从温度芯片MAX传来的温度内部温度数值。
** 输　　入: tempratureOuter-----------温度
**           tempratureInner-----内部温度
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
            
void EngineGetEGT(INT16 *Tt4,INT16 *Tt1,INT16 *TtIn)
{ 
  UINT16 timeout=500;  
  INT16 EGT1 = 0, EGT2 = 0;  
  UINT8 temp = 0, SIGN = 0; 	
  
  PTS_PTS7 = 0;             //温度1
  SPI0DR = 0x01; 
  while ((SPI0SR_SPIF == 0) && (timeout>0)) 
  {
     timeout--;
  }        
  temp = SPI0SR;   
  EGT1 = SPI0DR; 
  SIGN = EGT1>>7;          	                                  
  SPI0DR = 0x01;
  while ((SPI0SR_SPIF == 0) && (timeout>0)) 
  {
     timeout--;
  }     
 	temp=SPI0SR;	//   
  EGT2=SPI0DR;  //读一次状态寄存器，读一次数据寄存器，将清接收中断标志
  EGT1 = (EGT1 << 8) + EGT2;          
  if( SIGN > 0) 
  {
    EGT1 =  ~(EGT1-1);  
  }  
  EGT1 = EGT1 >> 4; 
  if (SIGN > 0)
    EGT1 = EGT1 * -1; 
  *Tt4 = EGT1; 
                            //温度In
  
  SPI0DR = 0x01;
  while ((SPI0SR_SPIF == 0)&&(timeout)) 
  {
     timeout--;
  }   
 	temp=SPI0SR;	   
  EGT1=SPI0DR;
  SIGN = EGT1>>7;  
  SPI0DR = 0x01;
  while ((SPI0SR_SPIF == 0)&&(timeout)) 
  {
     timeout--;
  }   
  PTS_PTS7 = 1;
 	temp = SPI0SR;	   
  EGT2 = SPI0DR;
  EGT1 = (EGT1 << 8) + EGT2;
  if (SIGN > 0)
    EGT1 = ~(EGT1-1);  
  EGT1 = EGT1 >> 8;
  if (SIGN > 0)
    EGT1 = EGT1 * -1;
  *TtIn = EGT1;
  
  
  
  PTH_PTH3 = 0;                //温度2
  SPI1DR = 0x01;  
  while ((SPI1SR_SPIF == 0) && (timeout>0)) 
  {
     timeout--;
  }        
  temp = SPI1SR;   
  EGT1 = SPI1DR; 
  SIGN = EGT1>>7;          	                                  
  SPI1DR = 0x01;
  while ((SPI1SR_SPIF == 0) && (timeout>0))
  {
     timeout--;
  }   
  
 	temp=SPI1SR;	//   
  EGT2=SPI1DR;  //读一次状态寄存器，读一次数据寄存器，将清接收中断标志
  EGT1 = (EGT1 << 8) + EGT2;          
  if ( SIGN > 0) 
  {
    EGT1 =  ~(EGT1-1);  
  } 
  EGT1 = EGT1 >> 4;
  
  if (SIGN > 0)
    EGT1 = EGT1 * -1;
  *Tt1 = EGT1;
  PTH_PTH3 = 1;
}
     
            
/********************************************************************************************************
** 函数名称: EraseEEPROM
** 功能描述: 擦除指定地址或全部EEPROM存储器子程序。
** 输　　入: nAddr-----------要擦除的EEPROM地址，对于DG128，允许的地址有0x0000-0x07FF，对于DG256，允许的地址
**                           有0x0000-0x0FFF；
**          bEraseSector-----指示是否要擦除指定地址所在的扇区，1表示擦除扇区，0表示擦除整个EEPROM。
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
void EraseEEPROM(volatile UINT16 *nAddr, UINT16 bEraseSector)
{  
                 // 
}

/********************************************************************************************************
** 函数名称: WriteToEEPROM
** 功能描述: 在指定的EEPROM存储器地址处编程子程序。写入前必须擦除，擦除后的单元内容为0xFF
** 输　　入: nAddr-----------要编程的EEPROM地址，对于DG128，允许的地址有0x0000-0x07FF，对于DG256，允许的地址
**                           有0x0000-0x0FFF；
**          nData------------要写入指定地址处的数据。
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
void WriteToEEPROM(volatile UINT16 *nAddr, UINT16 nData)
{ 
  UINT16 Timeout = 500;
  
   if((ESTAT_ACCERR)||(ESTAT_PVIOL)) 
   {
      ESTAT_PVIOL  = 0x01;  //write 1 clear pviol erorr flag
      ESTAT_ACCERR = 0x01; //write 1 clear access erorr flag;     
      while ((ESTAT_PVIOL)&&(ESTAT_ACCERR)&&(Timeout)) 
      {
        Timeout--;
      }
   }                  
  if ((!ESTAT_ACCERR)&&(!ESTAT_PVIOL)&&(ESTAT_CBEIF)&&(EPROT_EPOPEN)) 
  {
      *nAddr = nData;
      ECMD = EE_CMD_PROGRAM;                    // 
      ESTAT_CBEIF= 1; 
      while((!ESTAT_CCIF)&&(Timeout)) 
      {
         Timeout--;
      }
  } 
}

/********************************************************************************************************
** 函数名称: ReadFromEEPROM
** 功能描述: 从指定的EEPROM存储器地址处读取数据子程序。
** 输　　入: nAddr-----------要读数的EEPROM地址，对于DG128，E2PROM大小为2048字节，允许的地址有0x0000-0x07FF，
                                                 对于DG2562PROM大小为2048字节，允许的地址有0x0000-0x0FFF
**                          
**          nData------------读出的指定地址处的数据。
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
UINT16 ReadFromEEPROM(volatile UINT16 *nAddr)
{
  return (*nAddr);                          // 返回指定EEPROM中地址处的数据
}


void LastRunInfoMethod(UINT8 method)        //method 1 clear 2 read 3 write
{
    switch(method) 
    {
      case SM_CMD_CLEAR : 
            LastRunInfo.allRunTime           = 0;           
            LastRunInfo.startRunTime         = 0;         
            LastRunInfo.RunFlag              = 0;              
            LastRunInfo.reasonForStop        = 0; 
            LastRunInfo.RPMChangeCount       = 0;        
            LastRunInfo.maxTempratureInRun   = 0;    
            LastRunInfo.tempratureWhenStart  = 0;        
            LastRunInfo.maxRPM               = 0;                
            LastRunInfo.maxPumpPWM           = 0; 
            LastRunInfo.maxRPMSet            = 0;
            LastRunInfo.IsRunAfterT0         = 0;
        break;
        case SM_CMD_READ:
            LastRunInfo.allRunTime          = ReadFromEEPROM(EE_ADDR_LastRunInfo_allRunTime);
            LastRunInfo.startRunTime        = ReadFromEEPROM(EE_ADDR_LastRunInfo_startRunTime);
            LastRunInfo.RunFlag             = ReadFromEEPROM(EE_ADDR_LastRunInfo_RunFlag) & 0xFF;
            LastRunInfo.reasonForStop       = ReadFromEEPROM(EE_ADDR_LastRunInfo_reasonForStop);
            LastRunInfo.RPMChangeCount      = ReadFromEEPROM(EE_ADDR_LastRunInfo_RPMChangeCount) & 0xFF;
            LastRunInfo.maxTempratureInRun  = ReadFromEEPROM(EE_ADDR_LastRunInfo_maxTempratureInRun);
            LastRunInfo.tempratureWhenStart = ReadFromEEPROM(EE_ADDR_LastRunInfo_tempratureWhenStart);
            LastRunInfo.maxRPM              = ReadFromEEPROM(EE_ADDR_LastRunInfo_maxRPM);
            LastRunInfo.maxPumpPWM          = ReadFromEEPROM(EE_ADDR_LastRunInfo_maxPumpPWM);
            LastRunInfo.maxRPMSet           = ReadFromEEPROM(EE_ADDR_LastRunInfo_maxRPMSet);
            LastRunInfo.IsRunAfterT0        = ReadFromEEPROM(EE_ADDR_LastRunInfo_RunAfterT0) & 0xFF;            
        break;
        case SM_CMD_WRITE:
            WriteToEEPROM(EE_ADDR_LastRunInfo_allRunTime,LastRunInfo.allRunTime);
            WriteToEEPROM(EE_ADDR_LastRunInfo_startRunTime,LastRunInfo.startRunTime);
            WriteToEEPROM(EE_ADDR_LastRunInfo_RunFlag,LastRunInfo.RunFlag);
            WriteToEEPROM(EE_ADDR_LastRunInfo_reasonForStop,LastRunInfo.reasonForStop);
            WriteToEEPROM(EE_ADDR_LastRunInfo_RPMChangeCount,LastRunInfo.RPMChangeCount);
            WriteToEEPROM(EE_ADDR_LastRunInfo_maxTempratureInRun,LastRunInfo.maxTempratureInRun);
            WriteToEEPROM(EE_ADDR_LastRunInfo_tempratureWhenStart,LastRunInfo.tempratureWhenStart);
            WriteToEEPROM(EE_ADDR_LastRunInfo_maxRPM,LastRunInfo.maxRPM);
            WriteToEEPROM(EE_ADDR_LastRunInfo_maxPumpPWM,LastRunInfo.maxPumpPWM);
            WriteToEEPROM(EE_ADDR_LastRunInfo_maxRPMSet,LastRunInfo.maxRPMSet);
            WriteToEEPROM(EE_ADDR_LastRunInfo_RunAfterT0,LastRunInfo.IsRunAfterT0);
 
        break;
        default : break;
    }
}

void SelfInfoMethod(UINT8 method) 
{
    switch(method) 
    {
      case SM_CMD_CLEAR :  
          SelfInfo.mYear                 = 2019;
          SelfInfo.mMonth                = 03;
          SelfInfo.mDay                  = 22;
          SelfInfo.versionSoftware       = 302;
          SelfInfo.versionHardware       = 301;
          SelfInfo.orderBatch            = 1;
          SelfInfo.orderSort             = 10;
          SelfInfo.gnTimeForWorking      = 0;
          SelfInfo.gnTimeForStartIn      = 0;
          SelfInfo.gnCountForStart       = 0; 
      break;
      case SM_CMD_READ:  
          SelfInfo.mYear  = ReadFromEEPROM(EE_ADDR_SelfInfo_mYear);  
          SelfInfo.mMonth = ReadFromEEPROM(EE_ADDR_SelfInfo_mMonth) & 0xFF;  
          SelfInfo.mDay   = ReadFromEEPROM(EE_ADDR_SelfInfo_mDay) & 0xFF;  
          SelfInfo.versionSoftware  = ReadFromEEPROM(EE_ADDR_SelfInfo_versionSoftware);  
          SelfInfo.versionHardware  = ReadFromEEPROM(EE_ADDR_SelfInfo_versionHardware);  
          SelfInfo.orderBatch       = ReadFromEEPROM(EE_ADDR_SelfInfo_orderBatch);  
          SelfInfo.orderSort        = ReadFromEEPROM(EE_ADDR_SelfInfo_orderSort);  
          SelfInfo.gnTimeForWorking = ReadFromEEPROM(EE_ADDR_SelfInfo_gnTimeForWorking);  
          SelfInfo.gnTimeForStartIn = ReadFromEEPROM(EE_ADDR_SelfInfo_gnTimeForStartIn);  
          SelfInfo.gnCountForStart  = ReadFromEEPROM(EE_ADDR_SelfInfo_gnCountForStart);
      break;
      case SM_CMD_WRITE:    
          WriteToEEPROM(EE_ADDR_SelfInfo_mYear, SelfInfo.mYear);  
          WriteToEEPROM(EE_ADDR_SelfInfo_mMonth,SelfInfo.mMonth);  
          WriteToEEPROM(EE_ADDR_SelfInfo_mDay,  SelfInfo.mDay);  
          WriteToEEPROM(EE_ADDR_SelfInfo_versionSoftware,SelfInfo.versionSoftware);  
          WriteToEEPROM(EE_ADDR_SelfInfo_versionHardware,SelfInfo.versionHardware);  
          WriteToEEPROM(EE_ADDR_SelfInfo_orderBatch,SelfInfo.orderBatch);  
          WriteToEEPROM(EE_ADDR_SelfInfo_orderSort,SelfInfo.orderSort);  
          WriteToEEPROM(EE_ADDR_SelfInfo_gnTimeForWorking,SelfInfo.gnTimeForWorking);  
          WriteToEEPROM(EE_ADDR_SelfInfo_gnTimeForStartIn,SelfInfo.gnTimeForStartIn);  
          WriteToEEPROM(EE_ADDR_SelfInfo_gnCountForStart,SelfInfo.gnCountForStart);
      break;
      default          :    break;
    }
}
void SelfProtectConfigMethod(UINT8 method)
{
    switch(method) 
    {
      case SM_CMD_CLEAR :   
          SelfProtectConfig.maxRPMAllowed          = 47000;  // 允许的最大转速  
          SelfProtectConfig.maxRPMAvaliable        = 47000;  // 可提供的最大转速
          SelfProtectConfig.minRPMInRuntime        = 14000;  // 起动完成后允许的最小转速
          SelfProtectConfig.MaxSpeedPercentage     = 1000;   // 转速百分百最大值 1000 每一格代表30转
          SelfProtectConfig.MinSpeedPercentage     = 0;      // 转速百分百最小值 0
          SelfProtectConfig.maxRPMDistance         = 30000;  // 暂时无用    
          SelfProtectConfig.maxTempratureInstart   = 1100;   // 起动过程中允许的最大温度
          SelfProtectConfig.maxTempratureInRuntime = 1000;   // 运行过程中允许的最大温度
          SelfProtectConfig.maxTempratureInner     = 70;     // ECU内部允许的最高温度
          SelfProtectConfig.minTempratureInStop    = 60;     // 停车过程中允许起动电机停止冷吹的最低温度

          SelfProtectConfig.maxPlugPump            = 45600;  // 油泵最大输出 1.9ms 100%   
          SelfProtectConfig.minPlugPump            = 26400;  // 油泵最小输出 1.1ms
     
          SelfProtectConfig.maxEngineErrorCounter  = 2;      // 允许错误发生的最长时间 2秒
          SelfProtectConfig.maxCANDisconnectTime   = 1;      // 错误时间 1秒 加上后2秒得到错误的时间总共3秒
          SelfProtectConfig.maxEngineNoErrorCounter  = 8;

      break;
      case SM_CMD_READ:     
          SelfProtectConfig.maxRPMAllowed          = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxRPMAllowed);    
          SelfProtectConfig.maxRPMAvaliable        = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxRPMAvaliable);  
          SelfProtectConfig.minRPMInRuntime        = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_minRPMInRuntime); 
          SelfProtectConfig.maxRPMDistance         = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxRPMDistance);      
          SelfProtectConfig.maxTempratureInstart   = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxTempratureInstart);   
          SelfProtectConfig.maxTempratureInRuntime = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxTempratureInRuntime); 
          SelfProtectConfig.minTempratureInStop    = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_minTempratureInStop);   
          SelfProtectConfig.maxPlugPump            = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxPlugPump);            
          SelfProtectConfig.minPlugPump            = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_minPlugPump);           
          SelfProtectConfig.maxEngineErrorCounter  = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxErrorTimer);
          SelfProtectConfig.maxCANDisconnectTime   = ReadFromEEPROM(EE_ADDR_SelfProtectConfig_maxCANDisTimer);
      break;
      case SM_CMD_WRITE:    
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxRPMAllowed,SelfProtectConfig.maxRPMAllowed);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxRPMAvaliable,SelfProtectConfig.maxRPMAvaliable);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_minRPMInRuntime,SelfProtectConfig.minRPMInRuntime);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxRPMDistance,SelfProtectConfig.maxRPMDistance);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxTempratureInstart,SelfProtectConfig.maxTempratureInstart);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxTempratureInRuntime,SelfProtectConfig.maxTempratureInRuntime);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_minTempratureInStop,SelfProtectConfig.minTempratureInStop);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxPlugPump,SelfProtectConfig.maxPlugPump);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_minPlugPump,SelfProtectConfig.minPlugPump);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxErrorTimer,SelfProtectConfig.maxEngineErrorCounter);
          WriteToEEPROM(EE_ADDR_SelfProtectConfig_maxCANDisTimer,SelfProtectConfig.maxCANDisconnectTime);
      break;
      default          :    break;      
    }
}

void SelfStartConfigMethod(UINT8 method)
{
    switch(method) 
    {
      case SM_CMD_CLEAR :   
          SelfStartConfig.maxTimeForStart            = 100;  // 点火起动总耗时
          SelfStartConfig.hotTimeIgniter             = 15;  // 点火器通电时间，最大30秒 
          SelfStartConfig.timeForIgnition            = 40; // 点火时间
          
          SelfStartConfig.plugPumpOn                 = 20;  // 点火启动时油泵控制量1
          SelfStartConfig.plugPumpSencondOn          = 20;  // 点火启动时油泵控制量2
          SelfStartConfig.plugPumpThirdOn            = 20;  // 点火启动时油泵控制量3
          
          SelfStartConfig.plugStarterAfterIgnition   = 7; // percent confirm
          SelfStartConfig.stepPumpIncreaseBefore     = 10;                            //ZHAN 
          SelfStartConfig.stepTimePumpIncreaseBefore = 30;// backup 25
          SelfStartConfig.stepPumpIncreaseAfter      = 10;                            //ZHAN
          SelfStartConfig.stepTimePumpIncreaseAfter  = 15;
          SelfStartConfig.timeDelayForCalibration    = 4;         
          SelfStartConfig.RPMStartIgnition           = 2000;
          SelfStartConfig.RPMForStopIgniter          = 8000;    //8000
          SelfStartConfig.RPMForStopStarter          = 10000;
          SelfStartConfig.RPMForStartChangePump      = 12000;
          SelfStartConfig.RPMForSatrtCalibration     = 18000;
          SelfStartConfig.RPMForIdle                 = 25000;//慢车转速
          SelfStartConfig.minRPMInIgnition           = 500;// 点火带转最低转速
          SelfStartConfig.risenTemprature            = 10;
          SpeedGetInfo.gnPulseConst                  = 512;
          SpeedGetInfo.gnPulseCountInOneCircle       = 2;// 20180819
          // 暂时不用的参数
          SelfStartConfig.plugIgniterStart           = 20;  // 点火器打开驱动占空比 20%
          SelfStartConfig.plugIgniterFinall          = 60; // 点火器最终驱动占空比 100%       
          SelfStartConfig.plugStarterOn              = 6;   //点火时起动电机占空比 12%    电机起动时，同时起动起动油阀 
      break;
      case SM_CMD_READ: 
          SelfStartConfig.maxTimeForStart   = ReadFromEEPROM(EE_ADDR_SelfStartConfig_maxTimeForStart) & 0xFF;            
          SelfStartConfig.plugIgniterStart  = ReadFromEEPROM(EE_ADDR_SelfStartConfig_plugIgniterStart) & 0xFF;           
          SelfStartConfig.plugIgniterFinall = ReadFromEEPROM(EE_ADDR_SelfStartConfig_plugIgniterFinall) & 0xFF;          
          SelfStartConfig.hotTimeIgniter    = ReadFromEEPROM(EE_ADDR_SelfStartConfig_hotTimeIgniter) & 0xFF;            
          SelfStartConfig.plugStarterOn     = ReadFromEEPROM(EE_ADDR_SelfStartConfig_plugStarterOn) & 0xFF;              
          SelfStartConfig.plugPumpOn        = ReadFromEEPROM(EE_ADDR_SelfStartConfig_plugPumpOn) & 0xFF;                
          SelfStartConfig.plugPumpSencondOn = ReadFromEEPROM(EE_ADDR_SelfStartConfig_plugPumpSencondOn) & 0xFF;         
          SelfStartConfig.plugPumpThirdOn   = ReadFromEEPROM(EE_ADDR_SelfStartConfig_plugPumpThirdOn) & 0xFF;            

          SelfStartConfig.timeForIgnition             = ReadFromEEPROM(EE_ADDR_SelfStartConfig_timeForIgnition) & 0xFF;            
          SelfStartConfig.plugStarterAfterIgnition    = ReadFromEEPROM(EE_ADDR_SelfStartConfig_plugStarterAfterIgnition) & 0xFF;   
          SelfStartConfig.stepPumpIncreaseBefore      = ReadFromEEPROM(EE_ADDR_SelfStartConfig_stepPumpIncreaseBefore) & 0xFF;     
          SelfStartConfig.stepTimePumpIncreaseBefore  = ReadFromEEPROM(EE_ADDR_SelfStartConfig_stepTimePumpIncreaseBefore) & 0xFF; 
          SelfStartConfig.stepPumpIncreaseAfter       = ReadFromEEPROM(EE_ADDR_SelfStartConfig_stepPumpIncreaseAfter) & 0xFF;      
          SelfStartConfig.stepTimePumpIncreaseAfter   = ReadFromEEPROM(EE_ADDR_SelfStartConfig_stepTimePumpIncreaseAfter) & 0xFF;  
          SelfStartConfig.timeDelayForCalibration = ReadFromEEPROM(EE_ADDR_SelfStartConfig_timeDelayForCalibration) & 0xFF;    
          
          SelfStartConfig.RPMStartIgnition        = ReadFromEEPROM(EE_ADDR_SelfStartConfig_RPMStartIgnition);          
          SelfStartConfig.RPMForStopIgniter       = ReadFromEEPROM(EE_ADDR_SelfStartConfig_RPMForStopIgniter);          
          SelfStartConfig.RPMForStopStarter       = ReadFromEEPROM(EE_ADDR_SelfStartConfig_RPMForStopStarter);          
          SelfStartConfig.RPMForStartChangePump   = ReadFromEEPROM(EE_ADDR_SelfStartConfig_RPMForStartChangePump);      
          SelfStartConfig.RPMForSatrtCalibration  = ReadFromEEPROM(EE_ADDR_SelfStartConfig_RPMForSatrtCalibration);     
          SelfStartConfig.RPMForIdle              = ReadFromEEPROM(EE_ADDR_SelfStartConfig_RPMForIdle);                 
          SelfStartConfig.minRPMInIgnition        = ReadFromEEPROM(EE_ADDR_SelfStartConfig_minRPMInIgnition);           
          SelfStartConfig.risenTemprature         = ReadFromEEPROM(EE_ADDR_SelfStartConfig_risenTemprature);            
          
          SpeedGetInfo.gnPulseConst            = ReadFromEEPROM(EE_ADDR_SpeedGetInfo_gnPulseConst);                  
          SpeedGetInfo.gnPulseCountInOneCircle = ReadFromEEPROM(EE_ADDR_SpeedGetInfo_gnPulseCountInOneCircle) & 0xFF;     
      break;
      case SM_CMD_WRITE: 
          WriteToEEPROM(EE_ADDR_SelfStartConfig_maxTimeForStart,SelfStartConfig.maxTimeForStart);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_plugIgniterStart,SelfStartConfig.plugIgniterStart);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_plugIgniterFinall,SelfStartConfig.plugIgniterFinall);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_hotTimeIgniter,SelfStartConfig.hotTimeIgniter);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_plugStarterOn,SelfStartConfig.plugStarterOn);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_plugPumpOn,SelfStartConfig.plugPumpOn);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_plugPumpSencondOn,SelfStartConfig.plugPumpSencondOn);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_plugPumpThirdOn,SelfStartConfig.plugPumpThirdOn);
          
          WriteToEEPROM(EE_ADDR_SelfStartConfig_timeForIgnition,SelfStartConfig.timeForIgnition);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_plugStarterAfterIgnition,SelfStartConfig.plugStarterAfterIgnition);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_stepPumpIncreaseBefore,SelfStartConfig.stepPumpIncreaseBefore);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_stepTimePumpIncreaseBefore,SelfStartConfig.stepTimePumpIncreaseBefore);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_stepPumpIncreaseAfter,SelfStartConfig.stepPumpIncreaseAfter);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_stepTimePumpIncreaseAfter,SelfStartConfig.stepTimePumpIncreaseAfter);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_timeDelayForCalibration,SelfStartConfig.timeDelayForCalibration);
          
          WriteToEEPROM(EE_ADDR_SelfStartConfig_RPMStartIgnition,SelfStartConfig.RPMStartIgnition);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_RPMForStopIgniter,SelfStartConfig.RPMForStopIgniter);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_RPMForStopStarter,SelfStartConfig.RPMForStopStarter);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_RPMForStartChangePump,SelfStartConfig.RPMForStartChangePump);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_RPMForSatrtCalibration,SelfStartConfig.RPMForSatrtCalibration);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_RPMForIdle,SelfStartConfig.RPMForIdle);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_minRPMInIgnition,SelfStartConfig.minRPMInIgnition);
          WriteToEEPROM(EE_ADDR_SelfStartConfig_risenTemprature,SelfStartConfig.risenTemprature);
          
          WriteToEEPROM(EE_ADDR_SpeedGetInfo_gnPulseConst,SpeedGetInfo.gnPulseConst);
          WriteToEEPROM(EE_ADDR_SpeedGetInfo_gnPulseCountInOneCircle,SpeedGetInfo.gnPulseCountInOneCircle);
      break;
      default          :    break;
    }
}
