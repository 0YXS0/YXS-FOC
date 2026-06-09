#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>
#include "main.h"
#include "PID.h"
#include "SerialProtocol.h"
typedef enum __MotorMode
{
    MM_NULL = 0,	// 空模式
    MM_DetectingResistance,	// 检测电机电阻
    MM_DetectingInductance,	// 检测电机电感
    MM_EncoderCalibration,	// 检测编码器
    MM_AnticoggingCalibration,	// 抗齿槽力矩校准
    MM_CurrentControl,	// 电流控制
    MM_SpeedControl,	// 速度控制
    MM_PositionControl,	// 角度控制
    MM_OpenLoopVF,  // 开环VF控制
    MM_OpenLoopIF,  // 开环IF控制

    MM_Error = 0xFF	// 错误
}MotorMode;	// 电机模式

/// @brief 电阻检测状态
typedef struct _DetectingResistanceInfo
{
    int8_t State;
    int8_t ret;
    int8_t Dir;
    uint32_t LoopCount;
    float DetectingCurrent;
    float MaxDetectingVoltage;
} DetectingResistanceInfo_t;

/// @brief 电感检测状态
typedef struct _DetectingInductanceInfo
{
    int8_t State;
    int8_t ret;
    int8_t Dir;
    uint32_t LoopCount;
    float Current[2];
    float DetectingVoltage;
} DetectingInductanceInfo_t;

/// @brief 编码器校准状态
typedef struct _EncoderCalibrationInfo
{
    uint8_t State;
    int8_t ret;
    uint32_t LoopCount;
    int32_t Diff;
    int32_t StartCount;
    float AccAngle;
    float AccCount;
    float SampleValuesSum;
    int32_t Count;
} EncoderCalibrationInfo_t;

/// @brief 抗齿槽校准状态
typedef struct _AnticoggingCalibrationInfo
{
    int8_t ret;
    uint8_t State;
    uint32_t LoopCount;
    uint32_t Index;
    float Diff;
    float Increment;
} AnticoggingCalibrationInfo_t;

typedef struct _MotorInfo
{
    uint8_t MotorID;    // 电机ID
    uint8_t PolePairs;  // 电机极对数
    int8_t Direction;   // 电机转向
    int16_t ReductionRatio;  // 减速比
    MotorMode CurMode;  // 当前模式
    MotorMode NextMode; // 下一个模式
    uint32_t MAXPulse;  // PWM定时器最大计数值
    float Resistance;   // 电机电阻
    float Inductance;   // 电机电感
    float MaxCurrent;   // 最大电流(电机能够承受的最大电流)
    float MaxSpeed; // 最大速度(电机能够达到的最大速度)
    float Udc;  // 母线电压
    float Temp; // 温度
    float Angle;    // 电机电角度

    float OpenLoopTargetAngle_VF;   // VF控制目标角度
    float OpenLoopTargetAngle_IF;   // IF控制目标角度
    float TargetCurrent;    // 目标电流
    float LimitCurrent; // 限制电流(用户设定的最大电流)
    float TargetSpeed;  // 目标速度
    float AxisSpeed;  // 减速器输出轴速度
    float AxisTargetSpeed;  // 减速器输出轴目标速度
    float LimitSpeed;   // 限制速度(用户设定的最大速度)
    float AxisLimitSpeed;   // 减速器输出轴限制速度
    float TargetAngle;   // 目标角度
    float AxisAngle;  // 减速器输出轴单圈绝对角度
    float AxisAccAngle; // 减速器输出轴累积角度
    float AxisTargetAngle;   // 减速器输出轴目标角度
    uint8_t IsOpenAntiCoggingFlag;  // 是否开启抗齿槽力矩
    uint8_t AnticoggingCalibratedFlag;    // 抗齿槽力矩校准标志(0:已校准,!0:未校准)
    uint8_t HeartbeatFlag;  // 心跳是否开启标志
    uint8_t HeartbeatCycle; // 心跳周期(单位:ms)
    float AnticogongTorqueTable[ANTICOGING_TABLE_NUM]; // 抗齿槽力矩表
    WarningType WarningInfo;    // 警告信息
    ErrorType ErrorInfo;    // 错误信息

    float Ia;   // U相电流
    float Ib;   // V相电流
    float Ic;   // W相电流
    float Ialpha;   // alpha轴
    float Ibeta;    // beta轴
    float Id;   // d轴
    float Iq;   // q轴

    float sinValue; // 角度sin值
    float cosValue; // 角度cos值
    PIDInfo PIDInfoIQ; // q轴电流环PID
    PIDInfo PIDInfoID; // d轴电流环PID
    PIDInfo PIDInfoSpeed;   // 速度环PID
    PIDInfo PIDInfoPosition;    // 角度环PID

    float Ualpha;   // alpha轴
    float Ubeta;    // beta轴
    float Uq;   // q轴
    float Ud;   // d轴
    float Ua;   // U相电压
    float Ub;   // V相电压
    float Uc;   // W相电压

    uint32_t PulseA;    // U相PWM占空比
    uint32_t PulseB;    // V相PWM占空比
    uint32_t PulseC;    // W相PWM占空比

    uint8_t Interface4PMode;    // 板载4P接口模式(0=烧录, 1=串口)

    DetectingResistanceInfo_t DetRes;        // 电阻检测状态
    DetectingInductanceInfo_t DetInd;        // 电感检测状态
    EncoderCalibrationInfo_t EncCal;         // 编码器校准状态
    AnticoggingCalibrationInfo_t AntiCogCal; // 抗齿槽校准状态

    SP_Context_t sp;			// 串口协议上下文
}MotorInfo;

void OpenPWM(void); //开启PWM
void ClosePWM(void);    //关闭PWM
void ClarkeTransf(MotorInfo* info);    //Clarke变换
void RevClarkeTransf(MotorInfo* info);    //逆Clarke变换  
void ParkTransf(MotorInfo* info);  //Park变换  
void RevParkTransf(MotorInfo* info);  //逆Park变换
void SVPWM(MotorInfo* info);    //SVPWM
void ApplyMotorInfo(MotorInfo* info);  //将电机信息应用到电机
void DetectingResistance_Init(MotorInfo* info, float DetectingCurrent, float MaxDetectingVoltage);    //初始化电阻检测
int8_t DetectingResistance_Step(MotorInfo* info);   //步进电阻检测
int8_t DetectingResistance_Exit(MotorInfo* info);   //退出电阻检测
void DetectingInductance_Init(MotorInfo* info, float DetectingVoltage);    //初始化电感检测
int8_t DetectingInductance_Step(MotorInfo* info);   //步进电感检测
int8_t DetectingInductance_Exit(MotorInfo* info);   //退出电感检测
void EncoderOffsetCalibration_Init(MotorInfo* info);    //初始化编码器校准
int8_t EncoderOffsetCalibration_Step(MotorInfo* info);   //步进编码器校准
int8_t EncoderOffsetCalibration_Exit(MotorInfo* info);   //退出编码器校准
void AnticoggingCalibration_Init(MotorInfo* info);    //初始化抗齿槽校准
int8_t AnticoggingCalibration_Step(MotorInfo* info);   //步进抗齿槽校准
int8_t AnticoggingCalibration_Exit(MotorInfo* info);   //退出抗齿槽校准
void UpdatePIDInfo(MotorInfo* info);    //更新PID参数
void CheckMotorInfoVality(MotorInfo* info);   //检测电机信息有效性并更新PID参数

#endif // __MOTOR_H




