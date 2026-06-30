#include "Command.h"
#include "string.h"
#include "main.h"
#include "motor.h"
#include "Encoder.h"
#include "Flash.h"
#include "Time.h"
#include "USART.h"
#include "CAN.h"
#include "Log.h"

extern MotorInfo motor;

static uint8_t spv_read_warning(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    (void)type;
    *(uint16_t*)out = *(const uint16_t*)addr;
    *out_len = 2;
    return 0;
}

static uint8_t spv_read_error(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    (void)type;
    *(uint16_t*)out = *(const uint16_t*)addr;
    *out_len = 2;
    return 0;
}

static uint8_t spv_read_sysconfig(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    (void)type;
    if(*out_len == 0) { *out_len = sizeof(SystemConfigInfo); return 0; }
    const uint8_t* src = (const uint8_t*)addr;  // addr = FLASH_BASE + offset
    uint16_t len = *out_len;
    if((uint32_t)(src - (const uint8_t*)SYSTEM_CONFIG_INFO_ADDR) + len > sizeof(SystemConfigInfo))
        len = sizeof(SystemConfigInfo) - (uint16_t)(src - (const uint8_t*)SYSTEM_CONFIG_INFO_ADDR);
    memcpy(out, src, len);
    *out_len = len;
    return 0;
}

static uint8_t spv_read_logs(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    (void)addr; (void)type;
    uint8_t max_entries = (uint8_t)*out_len;
    if(max_entries == 0) { *out_len = 256; return 0; }  // 查询: 最多256条(512B)
    if(max_entries > 128) max_entries = 128;
    uint8_t count = Log_Read((uint16_t*)out, max_entries);
    *out_len = count * 2;  // 每条日志 2B
    return 0;
}

/*------------------偏移宏 (编译期常量) ------------------*/
#define M_OFF(field)         offsetof(MotorInfo, field)
#define M_OFF_PID(pid, p)    (offsetof(MotorInfo, pid) + offsetof(PIDInfo, p))
#define M_OFF_SP(field)      (offsetof(MotorInfo, sp) + offsetof(SP_Context_t, field))

/*------------------变量映射表 (按协议索引 0-68)------------------*/
const VarInfo_t var_map[ ] = {
    [0] = { VAR_TYPE_UINT8,   1, M_OFF(MotorID),                   NULL, NULL },         // 电机ID
    [1] = { VAR_TYPE_UINT8,   0, M_OFF(PolePairs),                 NULL, NULL },         // 电机极对数
    [2] = { VAR_TYPE_INT8,    0, M_OFF(Direction),                 NULL, NULL },         // 电机转向
    [3] = { VAR_TYPE_INT16,   1, M_OFF(ReductionRatio),            NULL, NULL },         // 减速器减速比
    [4] = { VAR_TYPE_UINT32,  0, M_OFF(MAXPulse),                  NULL, NULL },         // PWM最大计数值
    [5] = { VAR_TYPE_FLOAT,   0, M_OFF(Resistance),                NULL, NULL },         // 电机相电阻
    [6] = { VAR_TYPE_FLOAT,   0, M_OFF(Inductance),                NULL, NULL },         // 电机相电感
    [7] = { VAR_TYPE_FLOAT,   0, M_OFF(MaxCurrent),                NULL, NULL },         // 最大电流
    [8] = { VAR_TYPE_FLOAT,   0, M_OFF(MaxSpeed),                  NULL, NULL },         // 最大速度
    [9] = { VAR_TYPE_UINT8,   0, M_OFF(CurMode),                   NULL, NULL },         // 当前模式
    [10] = { VAR_TYPE_UINT8,  1, M_OFF(NextMode),                  NULL, NULL },         // 目标模式
    [11] = { VAR_TYPE_FLOAT,  0, M_OFF(Udc),                       NULL, NULL },         // 母线电压
    [12] = { VAR_TYPE_FLOAT,  0, M_OFF(Temp),                      NULL, NULL },         // 温度
    [13] = { VAR_TYPE_UINT16, 0, M_OFF(WarningInfo),   spv_read_warning, NULL },         // 警告信息
    [14] = { VAR_TYPE_UINT16, 0, M_OFF(ErrorInfo),       spv_read_error, NULL },         // 错误信息
    // [15] = { VAR_TYPE_UINT8,  0, NULL,         spv_read_detect_progress, NULL },         // 检测进度
    // [16] = { VAR_TYPE_UINT16, 0, NULL,          spv_read_detect_elapsed, NULL },         // 检测已用时间
    [17] = { VAR_TYPE_FLOAT,  1, M_OFF(TargetCurrent),             NULL, NULL },         // 目标电流
    [18] = { VAR_TYPE_FLOAT,  1, M_OFF(LimitCurrent),              NULL, NULL },         // 限制电流
    [19] = { VAR_TYPE_FLOAT,  0, M_OFF(Ia),                        NULL, NULL },         // U相电流
    [20] = { VAR_TYPE_FLOAT,  0, M_OFF(Ib),                        NULL, NULL },         // V相电流
    [21] = { VAR_TYPE_FLOAT,  0, M_OFF(Ic),                        NULL, NULL },         // W相电流
    [22] = { VAR_TYPE_FLOAT,  0, M_OFF(Ialpha),                    NULL, NULL },         // α轴电流
    [23] = { VAR_TYPE_FLOAT,  0, M_OFF(Ibeta),                     NULL, NULL },         // β轴电流
    [24] = { VAR_TYPE_FLOAT,  0, M_OFF(Id),                        NULL, NULL },         // d轴电流
    [25] = { VAR_TYPE_FLOAT,  0, M_OFF(Iq),                        NULL, NULL },         // q轴电流
    [26] = { VAR_TYPE_FLOAT,  0, M_OFF(AxisSpeed),                 NULL, NULL },         // 输出轴速度
    [27] = { VAR_TYPE_FLOAT,  1, M_OFF(TargetSpeed),               NULL, NULL },         // 目标速度
    [28] = { VAR_TYPE_FLOAT,  1, M_OFF(AxisTargetSpeed),           NULL, NULL },         // 输出轴目标速度
    [29] = { VAR_TYPE_FLOAT,  1, M_OFF(LimitSpeed),                NULL, NULL },         // 限制速度
    [30] = { VAR_TYPE_FLOAT,  1, M_OFF(AxisLimitSpeed),            NULL, NULL },         // 输出轴限制速度
    [31] = { VAR_TYPE_FLOAT,  0, M_OFF(Angle),                     NULL, NULL },         // 电角度
    [32] = { VAR_TYPE_FLOAT,  1, M_OFF(TargetAngle),               NULL, NULL },         // 目标电角度
    [33] = { VAR_TYPE_FLOAT,  0, M_OFF(AxisAngle),                 NULL, NULL },         // 输出轴单圈角度
    [34] = { VAR_TYPE_FLOAT,  0, M_OFF(AxisAccAngle),              NULL, NULL },         // 输出轴累积角度
    [35] = { VAR_TYPE_FLOAT,  1, M_OFF(AxisTargetAngle),           NULL, NULL },         // 输出轴目标角度
    [36] = { VAR_TYPE_FLOAT,  0, M_OFF(Ualpha),                    NULL, NULL },         // α轴电压
    [37] = { VAR_TYPE_FLOAT,  0, M_OFF(Ubeta),                     NULL, NULL },         // β轴电压
    [38] = { VAR_TYPE_FLOAT,  0, M_OFF(Uq),                        NULL, NULL },         // q轴电压
    [39] = { VAR_TYPE_FLOAT,  0, M_OFF(Ud),                        NULL, NULL },         // d轴电压
    [40] = { VAR_TYPE_FLOAT,  0, M_OFF(Ua),                        NULL, NULL },         // U相电压
    [41] = { VAR_TYPE_FLOAT,  0, M_OFF(Ub),                        NULL, NULL },         // V相电压
    [42] = { VAR_TYPE_FLOAT,  0, M_OFF(Uc),                        NULL, NULL },         // W相电压
    [43] = { VAR_TYPE_UINT32, 0, M_OFF(PulseA),                    NULL, NULL },         // U相PWM
    [44] = { VAR_TYPE_UINT32, 0, M_OFF(PulseB),                    NULL, NULL },         // V相PWM
    [45] = { VAR_TYPE_UINT32, 0, M_OFF(PulseC),                    NULL, NULL },         // W相PWM
    // [46] = { VAR_TYPE_FLOAT,  1, NULL, spv_read_openloop_angle,    spv_write_openloop},  // 开环目标角度
    [47] = { VAR_TYPE_UINT8,  1, M_OFF(IsOpenAntiCoggingFlag),     NULL, NULL },         // 抗齿槽开关
    [48] = { VAR_TYPE_UINT8,  0, M_OFF(AnticoggingCalibratedFlag), NULL, NULL },         // 抗齿槽已校准
    [49] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoIQ, Kp),         NULL, NULL },         // q轴电流环Kp
    [50] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoIQ, Ki),         NULL, NULL },         // q轴电流环Ki
    [51] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoIQ, Kd),         NULL, NULL },         // q轴电流环Kd
    [52] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoID, Kp),         NULL, NULL },         // d轴电流环Kp
    [53] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoID, Ki),         NULL, NULL },         // d轴电流环Ki
    [54] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoID, Kd),         NULL, NULL },         // d轴电流环Kd
    [55] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoSpeed, Kp),      NULL, NULL },         // 速度环Kp
    [56] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoSpeed, Ki),      NULL, NULL },         // 速度环Ki
    [57] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoSpeed, Kd),      NULL, NULL },         // 速度环Kd
    [58] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoPosition, Kp),   NULL, NULL },         // 位置环Kp
    [59] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoPosition, Ki),   NULL, NULL },         // 位置环Ki
    [60] = { VAR_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoPosition, Kd),   NULL, NULL },         // 位置环Kd
    [61] = { VAR_TYPE_UINT8,  1, M_OFF(HeartbeatFlag),             NULL, NULL },         // CAN心跳开关
    [62] = { VAR_TYPE_UINT8,  1, M_OFF(HeartbeatCycle),            NULL, NULL },         // CAN心跳周期
    [63] = { VAR_TYPE_UINT8,  1, M_OFF(Interface4PMode),           NULL, NULL },         // 4P接口模式
    [64] = { VAR_TYPE_UINT16, 1, M_OFF_SP(watchdog_timeout_ms),    NULL, NULL },         // 通信看门狗超时
    [65] = { VAR_TYPE_UINT32, 0, M_OFF_SP(valid_frame_count),      NULL, NULL },         // 有效帧计数
    [66] = { VAR_TYPE_UINT32, 0, M_OFF_SP(crc_error_count),        NULL, NULL },         // CRC错误计数
    [67] = { VAR_TYPE_ARRAY,  1, 0,                 spv_read_sysconfig, NULL },         // SystemConfigInfo
    [68] = { VAR_TYPE_ARRAY,  0, 0,                      spv_read_logs, NULL },         // LogDatas
};
const uint8_t VAR_COUNT = (sizeof(var_map) / sizeof(var_map[0]));

/** @brief 通过 ctx->var_ctx->var_base 获取父 MotorInfo 指针（CAN和SP通用） */
#define PARENT(ctx) ((MotorInfo*)((ctx)->var_ctx->var_base))

/*------------------CAN 命令处理函数------------------*/

/// @brief 0x01 紧急停止
static void CAN_CmdEmergencyStop(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    if(msg->rx_dlen < 4) return;
    uint32_t magic = *(uint32_t*)msg->rx_data;
    if(magic != 0x53544F50) return;
    MotorInfo* m = PARENT(ctx);
    ClosePWM();
    m->NextMode = MM_NULL;
}

/// @brief 0x02 主机广播帧
static void CAN_CmdHostBroadcast(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    (void)msg;
    ctx->host_broadcast_last_ms = GetNowTime_ms();
    ctx->host_broadcast_missed = 0;
}

/// @brief 0x03 软复位
static void CAN_CmdSoftReset(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    (void)ctx;
    if(msg->rx_dlen < 4) return;
    uint32_t magic = *(uint32_t*)msg->rx_data;
    if(magic != 0x52455354) return;

    CAN_SendWriteResponse(ctx, CanCmd_SoftReset, 0x00);
    UsartFlushBuffer();
    Delay_ms(5);
    ClosePWM();
    __disable_irq();
    NVIC_SystemReset();
}

/// @brief 0x04 连接请求 (收到其他从机的请求，记录其NodeID)
static void CAN_CmdConnectRequest(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    uint8_t rx_node = (msg->rx_sfid >> 5) & 0x3F;
    ctx->listened_ids_bitmap |= ((uint64_t)1 << rx_node);
}

/// @brief 0x05 连接响应
static void CAN_CmdConnectResponse(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    if(msg->rx_dlen < 5) return;

    uint32_t* uid = (uint32_t*)MCU_UID_ADDR;
    uint32_t rx_uid = msg->rx_data[0] | ((uint32_t)msg->rx_data[1] << 8)
                    | ((uint32_t)msg->rx_data[2] << 16) | ((uint32_t)msg->rx_data[3] << 24);
    if(rx_uid != uid[0]) return;

    MotorInfo* m = PARENT(ctx);
    uint8_t assigned_id = msg->rx_data[4];
    if(assigned_id >= 0x01 && assigned_id <= 0x3F)
    {
        m->MotorID = assigned_id;
        ctx->id = assigned_id;
        ctx->state = CAN_STATE_CONNECTED;
        ctx->conn_retry_count = 0;
        ctx->conn_next_retry_ms = 0;
        CAN_ReconfigFilter(ctx, CAN_STATE_CONNECTED);
        CAN_SendHeartbeat(ctx, m->CurMode, m->ErrorInfo.us);
    }
    else
    {
        ctx->state = CAN_STATE_SILENT;
        ctx->conn_retry_count = 0;
        ctx->conn_next_retry_ms = 0;
        CAN_ReconfigFilter(ctx, CAN_STATE_SILENT);
    }
}

/// @brief 0x06 主动节点发现
static void CAN_CmdNodeDiscovery(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    (void)msg;
    if(ctx->state == CAN_STATE_SILENT)
    {
        ctx->state = CAN_STATE_DISCONNECTED;
        ctx->conn_retry_count = 0;
        ctx->conn_next_retry_ms = 0;
        CAN_ReconfigFilter(ctx, CAN_STATE_DISCONNECTED);
    }
}

/// @brief 0x07 主机主动连接
static void CAN_CmdHostConnect(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    if(msg->rx_dlen < 5) return;

    uint32_t* uid = (uint32_t*)MCU_UID_ADDR;
    uint32_t rx_uid = msg->rx_data[0] | ((uint32_t)msg->rx_data[1] << 8)
                    | ((uint32_t)msg->rx_data[2] << 16) | ((uint32_t)msg->rx_data[3] << 24);
    if(rx_uid != uid[0]) return;

    MotorInfo* m = PARENT(ctx);
    uint8_t assigned_id = msg->rx_data[4];
    if(assigned_id >= 0x01 && assigned_id <= 0x3F)
    {
        m->MotorID = assigned_id;
        ctx->id = assigned_id;
        ctx->state = CAN_STATE_CONNECTED;
        ctx->conn_retry_count = 0;
        ctx->conn_next_retry_ms = 0;
        CAN_ReconfigFilter(ctx, CAN_STATE_CONNECTED);
        CAN_SendHeartbeat(ctx, m->CurMode, m->ErrorInfo.us);
    }
}

/// @brief 0x08 读取变量
static void CAN_CmdReadVar(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    MotorInfo* m = PARENT(ctx);
    uint8_t resp[8];
    uint8_t resp_len = 0;

    for(uint8_t i = 0; i < msg->rx_dlen; i++)
    {
        uint8_t idx = msg->rx_data[i];
        if(idx >= VAR_COUNT) continue;

        uint8_t type_size = VarTypeSize(ctx->var_ctx->var_map[idx].type);
        if(type_size == 0 || type_size > 4) continue;

        if(resp_len + type_size > 8) break;

        uint16_t value_len = type_size;
        if(VarRead(ctx->var_ctx, idx, &resp[resp_len], &value_len) != 0)
            continue;

        resp_len += (uint8_t)value_len;

        if(idx == 13)
            ctx->warning_changed_flag = 0;
    }

    if(resp_len > 0)
        CAN_SendReadResponse(ctx, resp, resp_len);
}

/// @brief 0x0A 写入变量
static void CAN_CmdWriteVar(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    if(msg->rx_dlen < 2) return;

    uint8_t var_idx = msg->rx_data[0];
    if(var_idx >= VAR_COUNT)
    {
        CAN_SendWriteResponse(ctx, CanCmd_WriteVar, 0x02);
        return;
    }

    MotorInfo* m = PARENT(ctx);
    uint8_t type_size = VarTypeSize(ctx->var_ctx->var_map[var_idx].type);
    if(type_size == 0)
    {
        CAN_SendWriteResponse(ctx, CanCmd_WriteVar, 0x01);
        return;
    }

    uint8_t data_len = msg->rx_dlen - 1;
    if(data_len < type_size)
    {
        CAN_SendWriteResponse(ctx, CanCmd_WriteVar, 0x01);
        return;
    }

    uint8_t result = VarWrite(ctx->var_ctx, var_idx, &msg->rx_data[1], type_size);
    if(result == 0 && var_idx == 0)
        m->sp.device_addr = m->MotorID;

    CAN_SendWriteResponse(ctx, CanCmd_WriteVar, result);
}

/// @brief 0x0C 保存配置到Flash
static void CAN_CmdSaveConfig(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    (void)msg;
    MotorInfo* m = PARENT(ctx);
    uint8_t result = 0;

    ClosePWM();
    m->TargetCurrent = 0.0f;

    uint8_t buf[sizeof(SystemConfigInfo) + 1];
    buf[0] = 0;
    SystemConfigInfo* info = (SystemConfigInfo*)&buf[1];
    info->MotorID = m->MotorID;
    info->PolePairs = m->PolePairs;
    info->Direction = m->Direction;
    info->Resistance = m->Resistance;
    info->Inductance = m->Inductance;
    info->MotorMode = m->CurMode;
    info->ReductionRatio = m->ReductionRatio;
    info->EncoderOffset = Encoder.OffsetCount;
    info->MaxCurrent = m->MaxCurrent;
    info->MaxSpeed = m->MaxSpeed;
    info->SpeedKp = m->PIDInfoSpeed.Kp;
    info->SpeedKi = m->PIDInfoSpeed.Ki;
    info->PositionKp = m->PIDInfoPosition.Kp;
    info->PositionKi = m->PIDInfoPosition.Ki;
    info->AnticoggingCalibratedFlag = m->AnticoggingCalibratedFlag;
    info->IsOpenAntiCoggingFlag = m->IsOpenAntiCoggingFlag;
    info->HeartbeatFlag = m->HeartbeatFlag;
    info->HeartbeatCycle = m->HeartbeatCycle;

    FMCErasePages(CONFIG_CHANGED_FLAG_ADDR, 1);
    FMCWriteBytes(CONFIG_CHANGED_FLAG_ADDR, buf, sizeof(buf));
    FMCWriteWords(ANTICOGING_TABLE_ADDR, (uint32_t*)m->AnticogongTorqueTable, ANTICOGING_TABLE_NUM);

    CAN_SendWriteResponse(ctx, CanCmd_SaveConfig, result);
}

/// @brief 0x0D 断开连接
static void CAN_CmdDisconnect(CmdContext_t* cmd_ctx)
{
    CAN_Context_t* ctx = (CAN_Context_t*)cmd_ctx->data;
    can_receive_message_struct* msg = ctx->rx_msg;
    (void)msg;
    ctx->state = CAN_STATE_SILENT;
    ctx->conn_retry_count = 0;
    ctx->conn_next_retry_ms = 0;
    CAN_ReconfigFilter(ctx, CAN_STATE_SILENT);
    CAN_SendWriteResponse(ctx, CanCmd_Disconnect, 0x00);
}

/*------------------CAN 命令分派表------------------*/

/* 按 cmd 升序排列 (供二分查找) */
const CmdEntry_t can_cmd_table[ ] = {
    { CanCmd_EmergencyStop,   CAN_CmdEmergencyStop },
    { CanCmd_HostBroadcast,   CAN_CmdHostBroadcast },
    { CanCmd_SoftReset,       CAN_CmdSoftReset },
    { CanCmd_ConnectRequest,  CAN_CmdConnectRequest },
    { CanCmd_ConnectResponse, CAN_CmdConnectResponse },
    { CanCmd_NodeDiscovery,   CAN_CmdNodeDiscovery },
    { CanCmd_HostConnect,     CAN_CmdHostConnect },
    { CanCmd_ReadVar,         CAN_CmdReadVar },
    { CanCmd_WriteVar,        CAN_CmdWriteVar },
    { CanCmd_SaveConfig,      CAN_CmdSaveConfig },
    { CanCmd_Disconnect,      CAN_CmdDisconnect },
};
const uint8_t CAN_CMD_COUNT = (sizeof(can_cmd_table) / sizeof(can_cmd_table[0]));

void CAN_WatchdogCheck(CAN_Context_t* ctx)
{
    if(!ctx->can_watchdog_triggered) return;
    ctx->can_watchdog_triggered = 0;
    if(ctx->wdg_action_fn)
        ctx->wdg_action_fn((MotorInfo*)ctx->var_ctx->var_base);
}

/// @brief 处理 0x00 紧急停止
static void SP_CmdEmergencyStop(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    if(ctx->frame_len < 4) return;
    uint32_t magic = *(uint32_t*)ctx->frame_data;
    if(magic != 0x53544F50) return;

    ClosePWM( );
    PARENT(ctx)->NextMode = MM_NULL;
}

/// @brief 处理 0x03 保存配置
static void SP_CmdSave(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    uint8_t resp[2];
    uint8_t result = 0;
    MotorInfo* m = PARENT(ctx);

    ClosePWM( );
    m->TargetCurrent = 0.0f;

    uint8_t buf[sizeof(SystemConfigInfo) + 1];
    buf[0] = 0;
    SystemConfigInfo* info = (SystemConfigInfo*)&buf[1];
    info->MotorID = m->MotorID;
    info->PolePairs = m->PolePairs;
    info->Direction = m->Direction;
    info->Resistance = m->Resistance;
    info->Inductance = m->Inductance;
    info->MotorMode = m->CurMode;
    info->ReductionRatio = m->ReductionRatio;
    info->EncoderOffset = Encoder.OffsetCount;
    info->MaxCurrent = m->MaxCurrent;
    info->MaxSpeed = m->MaxSpeed;
    info->SpeedKp = m->PIDInfoSpeed.Kp;
    info->SpeedKi = m->PIDInfoSpeed.Ki;
    info->PositionKp = m->PIDInfoPosition.Kp;
    info->PositionKi = m->PIDInfoPosition.Ki;
    info->AnticoggingCalibratedFlag = m->AnticoggingCalibratedFlag;
    info->IsOpenAntiCoggingFlag = m->IsOpenAntiCoggingFlag;
    info->HeartbeatFlag = m->HeartbeatFlag;
    info->HeartbeatCycle = m->HeartbeatCycle;

    FMCErasePages(CONFIG_CHANGED_FLAG_ADDR, 1);
    FMCWriteBytes(CONFIG_CHANGED_FLAG_ADDR, buf, sizeof(buf));
    FMCWriteWords(ANTICOGING_TABLE_ADDR, (uint32_t*)m->AnticogongTorqueTable, ANTICOGING_TABLE_NUM);

    resp[0] = SP_GetStatusFlags(ctx);
    resp[1] = result;
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_SAVE_RESP, ctx->frame_seqid, resp, 2);
}

/// @brief 处理 0x05 批量写入变量
static void SP_CmdWriteVar(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    uint8_t resp[1 + 2 * SP_MAX_STREAM_VARS];
    uint8_t resp_len = 1;
    resp[0] = SP_GetStatusFlags(ctx);

    uint8_t pos = 0;
    uint8_t remaining = ctx->frame_len;

    while(remaining >= 1)
    {
        uint8_t var_idx = ctx->frame_data[pos++];
        remaining--;

        if(var_idx >= VAR_COUNT)
        {
            resp[resp_len++] = var_idx;
            resp[resp_len++] = SP_NAK_INVALID_INDEX;
            break;
        }

        uint8_t type_size = VarTypeSize(ctx->var_ctx->var_map[var_idx].type);
        if(type_size == 0)
        {/// 变长类型暂不支持批量写入
            resp[resp_len++] = var_idx;
            resp[resp_len++] = SP_NAK_UNSUPPORTED_CMD;
            break;
        }

        if(remaining < type_size)
        {
            resp[resp_len++] = var_idx;
            resp[resp_len++] = SP_NAK_INVALID_LEN;
            break;
        }

        uint8_t r = VarWrite(ctx->var_ctx, var_idx, &ctx->frame_data[pos], type_size);
        pos += type_size;
        remaining -= type_size;

        if(var_idx == 0)
            ctx->device_addr = PARENT(ctx)->MotorID;  // 同步更新设备地址，确保后续通信正确

        resp[resp_len++] = var_idx;
        resp[resp_len++] = r;
    }

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_WRITE_VAR_RESP, ctx->frame_seqid, resp, resp_len);
}

/// @brief 处理 0x0D 批量读取变量
static void SP_CmdReadVar(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    uint8_t resp[1 + SP_MAX_DATA_LEN];
    uint16_t data_len = 0;
    resp[0] = SP_GetStatusFlags(ctx);

    for(uint8_t i = 0; i < ctx->frame_len; i++)
    {
        uint8_t idx = ctx->frame_data[i];
        uint16_t value_len = 0;
        uint16_t remaining = SP_MAX_DATA_LEN - data_len;
        if(remaining < 8) break;

        if(VarRead(ctx->var_ctx, idx, &resp[1 + data_len], &value_len) == 0)
            data_len += value_len;
        else // 读取失败时直接返回，防止返回错位数据
            break;
    }

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_RETURN_VAR, ctx->frame_seqid, resp, (uint8_t)(1 + data_len));
}

/// @brief 处理 0x07 系统复位
static void SP_CmdReset(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    if(ctx->frame_len < 4)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }
    uint32_t magic = *(uint32_t*)ctx->frame_data;
    if(magic != 0x52455354)    // 校验魔数 "REST"
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint8_t resp = SP_GetStatusFlags(ctx);
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_RESET_RESP, ctx->frame_seqid, &resp, 1);

    UsartFlushBuffer( );
    Delay_ms(5);
    ClosePWM( );
    __disable_irq( );
    NVIC_SystemReset( );
}

/// @brief 处理 0x0F 数据流配置
static void SP_CmdStreamCfg(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    if(ctx->frame_len < 2)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint16_t period = ctx->frame_data[0] | ((uint16_t)ctx->frame_data[1] << 8);
    uint8_t var_count = ctx->frame_len - 2;

    uint8_t resp[2 + SP_MAX_STREAM_VARS];

    if(period == 0xFFFF)
    {/// 停止数据流
        ctx->stream.active = 0;
        resp[0] = SP_GetStatusFlags(ctx);
        resp[1] = ctx->stream.seqid;
        memcpy(&resp[2], ctx->stream.var_indices, ctx->stream.var_count);
        SP_SendFrame(ctx, ctx->frame_from, SP_CMD_STREAM_CFG_RESP, ctx->frame_seqid,
                     resp, (uint8_t)(2 + ctx->stream.var_count));
        return;
    }

    if(period == 0xFFFE)
    {/// 查询当前配置
        resp[0] = SP_GetStatusFlags(ctx);
        resp[1] = ctx->stream.seqid;
        memcpy(&resp[2], ctx->stream.var_indices, ctx->stream.var_count);
        SP_SendFrame(ctx, ctx->frame_from, SP_CMD_STREAM_CFG_RESP, ctx->frame_seqid,
                     resp, (uint8_t)(2 + ctx->stream.var_count));
        return;
    }

    /* 启动数据流 */
    if(var_count > SP_MAX_STREAM_VARS) var_count = SP_MAX_STREAM_VARS;
    ctx->stream.period_ms = period;
    ctx->stream.var_count = var_count;
    memcpy(ctx->stream.var_indices, &ctx->frame_data[2], var_count);
    ctx->stream.active = 1;
    ctx->stream.seqid = 0;
    ctx->stream.next_send_time_ms = 0;
    ctx->stream.target_addr = ctx->frame_from;

    uint16_t total = 1;
    for(uint8_t i = 0; i < var_count; i++)
    {
        uint8_t sz = VarTypeSize(ctx->var_ctx->var_map[ctx->stream.var_indices[i]].type);
        total += (sz > 0) ? sz : 4;
    }
    ctx->stream.frame_data_size = total;

    resp[0] = SP_GetStatusFlags(ctx);
    resp[1] = 0;
    memcpy(&resp[2], ctx->stream.var_indices, var_count);
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_STREAM_CFG_RESP, ctx->frame_seqid,
                 resp, (uint8_t)(2 + var_count));
}

/// @brief 处理 0x14 批量变量组读取
static void SP_CmdBatchRead(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    uint8_t data[1 + SP_MAX_DATA_LEN];
    uint16_t data_len = 0;
    data[0] = SP_GetStatusFlags(ctx);

    for(uint8_t i = 0; i < ctx->stream.var_count; i++)
    {
        uint16_t value_len = 0;
        uint16_t remaining = SP_MAX_DATA_LEN - data_len;
        if(remaining < 8) break;

        if(VarRead(ctx->var_ctx, ctx->stream.var_indices[i], &data[1 + data_len], &value_len) == 0)
            data_len += value_len;
        else // 读取失败直接返回，防止返回错位数据
            break;
    }

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_BATCH_READ_RESP, ctx->frame_seqid,
                 data, (uint8_t)(1 + data_len));
}

/// @brief 处理 0x21 Ping
static void SP_CmdPing(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    uint8_t resp = SP_GetStatusFlags(ctx);
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_PING_RESP, ctx->frame_seqid, &resp, 1);
}

/*------------------长数据读写------------------*/

#define SP_LONG_READ_CHUNK  248
#define SP_LONG_WRITE_CHUNK 243

/// @brief 处理 0x0B 长数据读取 (逐片流式，无中间缓冲)
static void SP_CmdLongRead(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    if(ctx->frame_len < 3)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint8_t  var_idx  = ctx->frame_data[0];
    uint16_t read_len = ctx->frame_data[1] | ((uint16_t)ctx->frame_data[2] << 8);
    const VarInfo_t* v = &ctx->var_ctx->var_map[var_idx];

    if(!v->read_fn)
    {
        SP_SendNak(ctx, SP_NAK_UNSUPPORTED_CMD);
        return;
    }

    /* 查询总大小 */
    uint16_t total_len = 0;
    if(v->read_fn(NULL, v->type, NULL, &total_len) != 0)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_INDEX); return;
    }

    if(read_len == 0 || read_len > total_len) read_len = total_len;

    // 计算总片数
    uint8_t total_frags = (uint8_t)((read_len + SP_LONG_READ_CHUNK - 1) / SP_LONG_READ_CHUNK);

    for(uint8_t frag = 0; frag < total_frags; frag++)
    {
        uint16_t off = (uint16_t)frag * SP_LONG_READ_CHUNK; // 总偏移量
        uint16_t chunk = SP_LONG_READ_CHUNK;    // 当前片大小
        if(off + chunk > read_len) chunk = read_len - off;

        uint8_t resp[3 + SP_LONG_READ_CHUNK];
        resp[0] = SP_GetStatusFlags(ctx);
        resp[1] = total_frags;
        resp[2] = frag;

        uint16_t actual = chunk;
        v->read_fn((const uint8_t*)ctx->var_ctx->var_base + v->offset + off, v->type, &resp[3], &actual);

        SP_SendFrame(ctx, ctx->frame_from, SP_CMD_LONG_READ_RESP, ctx->frame_seqid,
            resp, (uint8_t)(3 + actual));
    }
}

/// @brief 处理 0x12 长数据写入 (逐片流式，无累积缓冲)
static void SP_CmdLongWrite(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    if(ctx->frame_len < 5)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint8_t  var_idx = ctx->frame_data[0];
    uint8_t  total_frags = ctx->frame_data[3];
    uint8_t  frag_seq    = ctx->frame_data[4];
    uint16_t frag_len    = ctx->frame_len - 5;
    const VarInfo_t* v = &ctx->var_ctx->var_map[var_idx];

    if(!v->write_fn) { SP_SendNak(ctx, SP_NAK_UNSUPPORTED_CMD); return; }

    uint16_t off = (uint16_t)frag_seq * SP_LONG_WRITE_CHUNK;
    uint8_t result = v->write_fn((uint8_t*)ctx->var_ctx->var_base + v->offset + off,
        v->type, &ctx->frame_data[5], frag_len);

    uint8_t resp[2] = { SP_GetStatusFlags(ctx), result };
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_LONG_WRITE_RESP, ctx->frame_seqid, resp, 2);
}

/*------------------设备发现与UID------------------*/

/// @brief 处理 0x09 设备发现 (广播)
static void SP_CmdDiscovery(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    MotorInfo* m = PARENT(ctx);

    for(uint8_t i = 0; i < ctx->frame_len; i++)
    {
        if(ctx->frame_data[i] == m->MotorID) return;
    }

    uint32_t delay_us = (GetNowTime_us( ) ^ m->MotorID) % 200001;
    Delay_us(delay_us);

    uint8_t resp[1 + 1 + 1 + 12];
    resp[0] = SP_GetStatusFlags(ctx);
    resp[1] = m->MotorID;
    resp[2] = 0x10;
    memcpy(&resp[3], (const void*)MCU_UID_ADDR, 12);

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_DISCOVERY_RESP, 0, resp, sizeof(resp));
}

/// @brief 处理 0x01 UID 定位写入
static void SP_CmdUIDWrite(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    /* 格式: [var_idx(1B)] [value] [MCU_UID(12B)] */
    if(ctx->frame_len < 14)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint8_t var_idx = ctx->frame_data[0];

    /* 获取变量类型确定 value 长度 */
    if(var_idx >= VAR_COUNT)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_INDEX);
        return;
    }

    uint8_t type_size = VarTypeSize(ctx->var_ctx->var_map[var_idx].type);
    if(type_size == 0)
    {
        SP_SendNak(ctx, SP_NAK_UNSUPPORTED_CMD);
        return;
    }

    /* 计算 UID 在 frame_data 中的偏移量 */
    uint8_t uid_offset = 1 + type_size;
    if(ctx->frame_len < uid_offset + 12)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    /* 对比 MCU UID */
    if(memcmp(&ctx->frame_data[uid_offset], (const void*)MCU_UID_ADDR, 12) != 0)
        return;  // UID 不匹配，不回复

    /* UID 匹配，执行单变量写入 */
    uint8_t result = VarWrite(ctx->var_ctx, var_idx, &ctx->frame_data[1], type_size);

    uint8_t resp[2] = { SP_GetStatusFlags(ctx), result };
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_UID_WRITE_RESP, ctx->frame_seqid, resp, 2);
}

/*------------------事件通知------------------*/

/// @brief 处理 0x1F 事件通知配置
static void SP_CmdEventCfg(CmdContext_t* cmd_ctx)
{
    SP_Context_t* ctx = (SP_Context_t*)cmd_ctx->data;
    if(ctx->frame_len < 3)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    ctx->event_enabled = ctx->frame_data[0];
    ctx->event_mask = ctx->frame_data[1] | ((uint16_t)ctx->frame_data[2] << 8);
    ctx->event_sn = 0;
    ctx->event_target_addr = ctx->frame_from;

    uint8_t resp[5] = {
        SP_GetStatusFlags(ctx),
        ctx->event_enabled,
        ctx->frame_data[1],
        ctx->frame_data[2],
        0  // result=success
    };
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_EVENT_CFG_RESP, ctx->frame_seqid, resp, 5);
}

/*------------------应用层回调 (供协议框架) ------------------*/

/// @brief 看门狗安全动作（CAN和串口共享）
void Wdg_SafetyAction(void* param)
{
    MotorInfo* m = (MotorInfo*)param;
    switch(m->CurMode)
    {
    case MM_CurrentControl: m->TargetCurrent = 0.0f; break;
    case MM_SpeedControl:   m->AxisTargetSpeed = 0.0f; break;
    case MM_PositionControl: break;
    case MM_DetectingResistance:
    case MM_DetectingInductance:
    case MM_EncoderCalibration:
    case MM_AnticoggingCalibration:
    case MM_OpenLoopVF:
    case MM_OpenLoopIF:
        m->NextMode = MM_NULL; break;
    default: break;
    }
    m->wdg_trigger_time_ms = (uint32_t)GetNowTime_ms( );
    Log_Error(LogIndex_Wdg_Timeout);
    { uint8_t reason = 0; SP_EventNotify(&m->sp, SP_EVENT_WDG_TIMEOUT, &reason, 1); }
}

uint8_t sp_get_status_flags(const SP_Context_t* ctx)
{
    MotorInfo* m = PARENT(ctx);
    uint8_t f = 0;
    if(m->WarningInfo.us) f |= SP_FLAG_WARNING;
    if(m->ErrorInfo.us)   f |= SP_FLAG_ERROR;
    return f;
}

void sp_watchdog_trigger(const SP_Context_t* ctx)
{
    MotorInfo* m = PARENT(ctx);
    switch(m->CurMode)
    {
    case MM_CurrentControl:
        m->TargetCurrent = 0.0f;
        break;

    case MM_SpeedControl:
        m->AxisTargetSpeed = 0.0f;
        break;

    case MM_PositionControl:
        break;

    case MM_DetectingResistance:
    case MM_DetectingInductance:
    case MM_EncoderCalibration:
    case MM_AnticoggingCalibration:
    case MM_OpenLoopVF:
    case MM_OpenLoopIF:
        m->NextMode = MM_NULL;
        break;

    default: break;
    }

    m->wdg_trigger_time_ms = (uint32_t)GetNowTime_ms();  // 记录触发时刻，供主循环延时停机
    Log_Error(LogIndex_Wdg_Timeout);
    { uint8_t reason = 0; SP_EventNotify((SP_Context_t*)ctx, SP_EVENT_WDG_TIMEOUT, &reason, 1); }
}

/*------------------命令表------------------*/

/* 命令表须按 cmd 升序排列 (供二分查找) */
const CmdEntry_t sp_cmd_table[ ] = {
    { SP_CMD_EMERGENCY_STOP,  SP_CmdEmergencyStop },  /* 0x00 */
    { SP_CMD_UID_WRITE,       SP_CmdUIDWrite },       /* 0x01 */
    { SP_CMD_SAVE,            SP_CmdSave },           /* 0x03 */
    { SP_CMD_WRITE_VAR,       SP_CmdWriteVar },       /* 0x05 */
    { SP_CMD_RESET,           SP_CmdReset },          /* 0x07 */
    { SP_CMD_DISCOVERY,       SP_CmdDiscovery },      /* 0x09 */
    { SP_CMD_LONG_READ,       SP_CmdLongRead },       /* 0x0B */
    { SP_CMD_READ_VAR,        SP_CmdReadVar },        /* 0x0D */
    { SP_CMD_STREAM_CFG,      SP_CmdStreamCfg },      /* 0x0F */
    { SP_CMD_LONG_WRITE,      SP_CmdLongWrite },      /* 0x12 */
    { SP_CMD_BATCH_READ,      SP_CmdBatchRead },      /* 0x14 */
    { SP_CMD_EVENT_CFG,       SP_CmdEventCfg },       /* 0x1F */
    { SP_CMD_PING,            SP_CmdPing },           /* 0x21 */
};
const uint8_t SP_CMD_COUNT = (sizeof(sp_cmd_table) / sizeof(sp_cmd_table[0]));
