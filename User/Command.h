#ifndef __COMMAND_H
#define __COMMAND_H

#include "gd32f30x_can.h"
#include "SerialProtocol.h"

typedef enum __DataIndex
{
    DataIndex_MotorID = 0,
    DataIndex_CurMode,
    DataIndex_PolePairs,
    DataIndex_Resistance,
    DataIndex_Inductance,
    DataIndex_Udc,
    DataIndex_Temp,
    DataIndex_Current,
    DataIndex_TargetCurrent,
    DataIndex_LimitCurrent,
    DataIndex_Speed,
    DataIndex_TargetSpeed,
    DataIndex_LimitSpeed,
    DataIndex_Position,
    DataIndex_TargetPosition,
    DataIndex_IsOpenAntiCoggingFlag,
    DataIndex_AnticoggingCalibratedFlag,
    DataIndex_WarningInfo,
    DataIndex_ErrorInfo,
    DataIndex_HeartbeatCycle,
}DataIndex;

typedef enum __CanCommand
{
    CanCommand_Hearbeat = 0x00, // 心跳
    CanCommand_setMotorMode,    // 设置电机模式
    CanCommand_setTargetPosition,   // 设置目标位置
    CanCommand_setTargetSpeed,  // 设置目标速度
    CanCommand_setTargetCurrent,    // 设置目标电流(力矩)
    CanCommand_setLimitSpeedANDCurrent, // 设置速度和电流限制
    CanCommand_SaveConfig,  // 保存配置
    CanCommand_setHeartbeat,   // 设置心跳周期
    CanCommand_setAntiCogging, // 开启抗齿槽力矩补偿

    CanCommand_InterfaceModeSelect = 0x1D, // 选择板载4P接口的模式
    CanCommand_readData = 0x1E, // 读取数据
    CanCommand_returnData = 0x1F,   // 返回数据
}CanCommand;

void canSendHeartbeatFrame(void);
void CanCommandAnalyze(can_receive_message_struct* msg);

/// @brief 注册串口协议的应用层命令和变量映射表
void SP_RegisterAppCommands(SP_Context_t* ctx);

#endif /* __COMMAND_H */
