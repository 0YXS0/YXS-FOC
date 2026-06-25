#ifndef __CAN_PROTOCOL_H
#define __CAN_PROTOCOL_H

#include "gd32f30x_can.h"
#include "Variable.h"
#include "lwrb/lwrb.h"

/// @brief CAN协议命令码
typedef enum __CanCommand
{
    CanCmd_Heartbeat = 0x00,  // 从机心跳帧
    CanCmd_EmergencyStop = 0x01,  // 紧急停止
    CanCmd_HostBroadcast = 0x02,  // 主机广播帧
    CanCmd_SoftReset = 0x03,  // 软复位
    CanCmd_ConnectRequest = 0x04,  // 连接请求
    CanCmd_ConnectResponse = 0x05,  // 连接响应
    CanCmd_NodeDiscovery = 0x06,  // 主动节点发现
    CanCmd_HostConnect = 0x07,  // 主机主动连接
    CanCmd_ReadVar = 0x08,  // 读取变量
    CanCmd_ReadResponse = 0x09,  // 读取响应
    CanCmd_WriteVar = 0x0A,  // 写入变量
    CanCmd_WriteResponse = 0x0B,  // 写入响应
    CanCmd_SaveConfig = 0x0C,  // 保存配置到Flash
    CanCmd_Disconnect = 0x0D,  // 断开连接
}CanCommand;

/*------------------CAN连接状态------------------*/
typedef enum _CAN_ConnState
{
    CAN_STATE_DISCONNECTED = 0,  // 未连接（监听中，可发起连接）
    CAN_STATE_CONNECTED    = 1,  // 已连接（正常工作，发送心跳）
    CAN_STATE_SILENT       = 2,  // 静默（被拒绝/超时后，仅监听）
} CAN_ConnState_t;

/*------------------前向声明------------------*/
typedef struct _CAN_Context CAN_Context_t;

/* 命令处理器类型 */
typedef void (*CAN_CmdHandler_t)(CAN_Context_t* ctx, can_receive_message_struct* msg);

typedef struct
{
    uint8_t           cmd;
    CAN_CmdHandler_t  handler;
} CAN_CmdEntry_t;

/*------------------CAN协议上下文------------------*/
typedef struct _CAN_Context
{
    const VarContext_t* var_ctx;                // 指向共享变量上下文的指针
    lwrb_t*             rx_rb;                  // 接收环形缓冲区
    const CAN_CmdEntry_t* cmd_table;            // 命令分派表
    uint8_t             cmd_count;              // 命令表条目数
    uint8_t             id;                     // CAN节点ID
    CAN_ConnState_t     state;
    uint8_t             warning_changed_flag;   // 心跳帧 WarningChangedFlag
    uint8_t             heartbeat_data_index;   // 心跳 Data 字段对应的变量索引（默认25=Iq）
    uint8_t             can_watchdog_triggered; // CAN看门狗触发标志
    uint64_t            host_broadcast_last_ms; // 最后收到 0x02 主机广播帧的时间戳
    uint8_t             host_broadcast_missed;  // 连续丢失广播帧计数
    uint8_t             conn_retry_count;       // 连接重试次数
    uint64_t            conn_next_retry_ms;     // 下次重试时间戳（0=不重试）
    uint32_t            conn_backoff_ms;        // 当前退避时间(ms)
    uint64_t            listened_ids_bitmap;    // 监听到的已占用 NodeID 位图
} CAN_Context_t;

/*------------------协议层 API------------------*/
void CAN_ProtocolInit(CAN_Context_t* ctx, uint8_t id, VarContext_t* vctx, lwrb_t* rx_rb);
void CAN_ReconfigFilter(CAN_Context_t* ctx, CAN_ConnState_t state);
void CAN_SendHeartbeat(CAN_Context_t* ctx, uint8_t cur_mode, uint16_t error_info);
void CAN_SendWriteResponse(CAN_Context_t* ctx, uint8_t req_cmd, uint8_t result);
void CAN_SendReadResponse(CAN_Context_t* ctx, const uint8_t* data, uint8_t len);

void CAN_HeartbeatCheck(CAN_Context_t* ctx, uint8_t heartbeat_flag, uint8_t heartbeat_cycle,
                         uint8_t cur_mode, uint16_t error_info);
void CAN_HostBroadcastCheck(CAN_Context_t* ctx, uint8_t heartbeat_cycle);
void CAN_ConnStateMachine(CAN_Context_t* ctx);
void CAN_WatchdogCheck(CAN_Context_t* ctx);
void CAN_Process(CAN_Context_t* ctx);
void CAN_RegisterCmdTable(CAN_Context_t* ctx, const CAN_CmdEntry_t* table, uint8_t count);
void CanCommandAnalyze(CAN_Context_t* ctx, can_receive_message_struct* msg);

#endif
