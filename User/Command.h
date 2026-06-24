#ifndef __COMMAND_H
#define __COMMAND_H

#include "gd32f30x_can.h"
#include "SerialProtocol.h"
#include "CAN.h"

typedef enum __CanCommand
{
    CanCmd_Heartbeat        = 0x00,  // 从机心跳帧
    CanCmd_EmergencyStop    = 0x01,  // 紧急停止
    CanCmd_HostBroadcast    = 0x02,  // 主机广播帧
    CanCmd_SoftReset        = 0x03,  // 软复位
    CanCmd_ConnectRequest   = 0x04,  // 连接请求
    CanCmd_ConnectResponse  = 0x05,  // 连接响应
    CanCmd_NodeDiscovery    = 0x06,  // 主动节点发现
    CanCmd_HostConnect      = 0x07,  // 主机主动连接
    CanCmd_ReadVar          = 0x08,  // 读取变量
    CanCmd_ReadResponse     = 0x09,  // 读取响应
    CanCmd_WriteVar         = 0x0A,  // 写入变量
    CanCmd_WriteResponse    = 0x0B,  // 写入响应
    CanCmd_SaveConfig       = 0x0C,  // 保存配置到Flash
    CanCmd_Disconnect       = 0x0D,  // 断开连接
}CanCommand;

void CanCommandAnalyze(CAN_Context_t* ctx, can_receive_message_struct* msg);
void SP_RegisterAppCommands(SP_Context_t* ctx);
void CAN_WatchdogCheck(CAN_Context_t* ctx);

#endif /* __COMMAND_H */
