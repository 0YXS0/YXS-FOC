#ifndef __MAIN_H
#define __MAIN_H

#include <stdint.h>
#include "define.h"

/// 定义系统信息
#define TIMER_PRESCALER 3  // 定时器预分频数
#define TIMER_PERIOD 1000  // 定时器周期
#define FOC_CONTROL_FREQ 20000	// FOC控制频率 = PWM频率(中央对齐模式,频率减半)(120MHz / 3 / 2 / 1000 = 20kHz)
#define FOC_CONTROL_PERIOD (1.0F / FOC_CONTROL_FREQ)    // FOC控制周期
#define CONFIG_CHANGED_FLAG_ADDR (0x0803B000)   // 配置改变标志位地址
#define SYSTEM_CONFIG_INFO_ADDR (CONFIG_CHANGED_FLAG_ADDR + 1)  // 系统配置信息地址
#define ANTICOGING_TABLE_ADDR (0x0803B800)  // 抗齿槽力矩表地址
#define MCU_UID_ADDR (0x1FFFF7E8)            // GD32F30x 96位唯一ID基址

// 定义编码器信息
#define ENCODER_PULSE 16383	// 编码器最大计数值(2^n-1)(n代表编码器位数)
#define ANTICOGING_TABLE_NUM 4096	// 抗齿槽力矩表大小(<=4096)
_Static_assert(ANTICOGING_TABLE_NUM <= 4096, "ANTICOGING_TABLE_NUM must be less than or equal to 4096");
#define ANTICOGING_INCREMENT (int8_t)((ENCODER_PULSE + 1) / ANTICOGING_TABLE_NUM)	// 抗齿槽力矩对应位置增量
#define Encoder_DT FOC_CONTROL_PERIOD // 编码器数值更新周期

// 定义检测信息
#define MAX_POLEPAIRS 30    // 极对数最大值
#define DETECTINGRESISTANCE_KI 20.0F    // 检测电机电阻积分增益 

typedef enum __WarningType
{
    Warning_Null = 0,   // 空警告
    Warning_PowerLowVoltage,    // 电源电压过低
    Warning_TemperatureHigh,    // 温度过高
}WarningType; //警告类型

typedef enum __ErrorType
{
    Error_Null = 0,	// 空错误
    Error_EncoderReadError, // 编码器读取错误
    Error_PowerLowVoltage,  // 电源电压过低
    Error_PowerHighVoltage, // 电源电压过高
    Error_PolePairsError,   // 极对数错误
    Error_ResistanceError,  // 电阻错误
    Error_InductanceError,  // 电感错误
    Error_EncoderOffsetError,   // 编码器偏置错误
    Error_DirectionError,   // 方向错误
    Error_MaxCurrentError,  // 最大电流错误
    Error_TemperatureHigh,  // 温度过高

    // /// @brief 电阻检测错误
    // Error_DetectingResistance_Unknown = 210,    // 检测电机电阻-未知错误
    // Error_DetectingResistance_OverVoltage,  // 检测电机电阻-过压
    // Error_DetectingResistance_LargeCurrentError,    // 检测电机电阻-电流误差过大
    // Error_DetectingResistance_END,  // 检测电机电阻错误结束标志

    // /// @brief 电感检测错误
    // Error_DetectingInductance_Unknown = 225,    // 检测电机电感-未知错误
    // Error_DetectingInductance_END,  // 检测电机电感错误结束标志

    // /// @brief 编码器校准错误
    // Error_EncoderOffsetCalibration_Unknown = 240,   // 编码器校准-未知错误
    // Error_EncoderOffsetCalibration_OverTime,    // 编码器校准-超时
    // Error_EncoderOffsetCalibration_EncoderError,    // 编码器校准-编码器错误
    // Error_EncoderOffsetCalibration_PolePairsError,  // 编码器校准-极对数错误
    // Error_EncoderOffsetCalibration_END, // 编码器校准错误结束编标志

    Error_Unknown = 0xFF,   // 未知错误
}ErrorType; //错误类型

#pragma pack(1)
typedef struct
{
    uint8_t MotorID;    //电机ID
    uint8_t PolePairs;  //电机极对数
    int8_t Direction;   //电机转向
    float Resistance;   //电机电阻
    float Inductance;   //电机电感
    int32_t EncoderOffset;  //编码器偏置
    uint8_t MotorMode;	//电机模式
    int16_t ReductionRatio;  // 电机减速箱减速比
    uint8_t IsOpenAntiCoggingFlag;	//是否开启抗齿槽力矩
    uint8_t AnticoggingCalibratedFlag;	//抗齿槽力矩校准标志(1:已校准,0:未校准)
    float MaxCurrent;	//最大电流
    float MaxSpeed;	//最大速度
    float SpeedKp;	//速度环P参数
    float SpeedKi;	//速度环I参数
    float PositionKp;	//位置环P参数
    float PositionKi;	//位置环I参数
    uint8_t HeartbeatFlag;	//心跳是否开启标志
    uint8_t HeartbeatCycle;	//心跳周期(单位:ms)
}SystemConfigInfo;	//系统配置信息
#pragma pack()
extern volatile SystemConfigInfo const* const SystemInfo;

#endif // __MAIN_H


