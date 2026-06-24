#ifndef __CAN_H
#define __CAN_H

#include "gd32f30x_can.h"

/*------------------CAN连接状态------------------*/
typedef enum _CAN_ConnState
{
    CAN_STATE_DISCONNECTED = 0,  // 未连接（监听中，可发起连接）
    CAN_STATE_CONNECTED    = 1,  // 已连接（正常工作，发送心跳）
    CAN_STATE_SILENT       = 2,  // 静默（被拒绝/超时后，仅监听）
} CAN_ConnState_t;

/*------------------CAN协议上下文------------------*/
typedef struct  _CAN_Context
{
    void*           var_base;               // 指向 MotorInfo 的指针（CAN_PARENT宏使用）
    uint8_t         id;                     // CAN节点ID
    CAN_ConnState_t state;
    uint8_t         warning_changed_flag;   // 心跳帧 WarningChangedFlag（写入索引13时清除）
    uint8_t         heartbeat_data_index;   // 心跳 Data 字段对应的变量索引（默认25=Iq）
    uint8_t         can_watchdog_triggered; // CAN看门狗触发标志
    uint64_t        host_broadcast_last_ms; // 最后收到 0x02 主机广播帧的时间戳
    uint8_t         host_broadcast_missed;  // 连续丢失广播帧计数
    uint8_t         conn_retry_count;       // 连接重试次数
    uint64_t        conn_next_retry_ms;     // 下次重试时间戳（0=不重试）
    uint32_t        conn_backoff_ms;        // 当前退避时间(ms)
    uint64_t        listened_ids_bitmap;    // 监听到的已占用 NodeID 位图（bit 0-63）
} CAN_Context_t;

/*------------------API------------------*/
void CanConfig(CAN_Context_t* ctx, uint8_t id, void* var_base);  // 初始化CAN0
int8_t CanSend(uint32_t can_periph, can_trasnmit_message_struct* m);  // 发送CAN数据帧
void CAN_Process(CAN_Context_t* ctx);                    // CAN帧处理（主循环调用）
void CAN_HeartbeatCheck(CAN_Context_t* ctx);             // 心跳定时发送检查（主循环调用）
void CAN_HostBroadcastCheck(CAN_Context_t* ctx);         // 主机广播超时检查（主循环调用）
void CAN_ConnStateMachine(CAN_Context_t* ctx);            // 连接状态机推进（主循环调用）
void CAN_RegisterAppCommands(CAN_Context_t* ctx, void* var_base, uint8_t id);  // CAN协议初始化注册

/* 以下函数供 Command.c 的CAN命令处理器调用 */
void CAN_SendHeartbeat(CAN_Context_t* ctx);                           // 发送心跳帧
void CAN_SendWriteResponse(CAN_Context_t* ctx, uint8_t req_cmd, uint8_t result);  // 发送0x0B写入响应
void CAN_SendReadResponse(CAN_Context_t* ctx, const uint8_t* data, uint8_t len);  // 发送0x09读取响应
void CAN_ReconfigFilter(CAN_Context_t* ctx, CAN_ConnState_t state);   // 按连接状态重配过滤器

#endif // __CAN_H
