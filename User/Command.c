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

/*------------------外部引用------------------*/
extern MotorInfo motor;
extern EncoderInfo Encoder;

/*------------------CAN 代码------------------*/

/// @brief can发送心跳帧
void canSendHeartbeatFrame(void)
{
    static can_trasnmit_message_struct m;
    m.tx_sfid = motor.MotorID << 5 | CanCommand_Hearbeat;
    m.tx_ff = CAN_FF_STANDARD;
    m.tx_ft = CAN_FT_DATA;
    m.tx_dlen = 7;
    m.tx_data[0] = motor.CurMode;
    switch(motor.CurMode)
    {
    case MM_CurrentControl:
        memcpy(m.tx_data + 1, &motor.Iq, 4);
        break;
    case MM_SpeedControl:
        memcpy(m.tx_data + 1, &motor.AxisSpeed, 4);
        break;
    case MM_PositionControl:
        memcpy(m.tx_data + 1, &motor.AxisAccAngle, 4);
        break;
    default:
        memset(m.tx_data + 1, 0x00, 4);
        break;
    }
    m.tx_data[5] = motor.WarningInfo;
    m.tx_data[6] = motor.ErrorInfo;
    CanSend(CAN0, &m);
}

/// @brief 依据接收到的数据索引帧拼接数据并发送
static void canReturnDataConcatenation(can_receive_message_struct* msg)
{
    int count = 0;
    static can_trasnmit_message_struct m;
    for(uint8_t i = 0; i < msg->rx_dlen; i++)
    {
        switch(msg->rx_data[i])
        {
        case DataIndex_MotorID:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.MotorID;
            break;
        case DataIndex_CurMode:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.CurMode;
            break;
        case DataIndex_PolePairs:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.PolePairs;
            break;
        case DataIndex_Resistance:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Resistance, 4);
            count += 4;
            break;
        case DataIndex_Inductance:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Inductance, 4);
            count += 4;
            break;
        case DataIndex_Udc:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Udc, 4);
            count += 4;
            break;
        case DataIndex_Temp:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Temp, 4);
            count += 4;
            break;
        case DataIndex_Current:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Iq, 4);
            count += 4;
            break;
        case DataIndex_TargetCurrent:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.TargetCurrent, 4);
            count += 4;
            break;
        case DataIndex_LimitCurrent:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.LimitCurrent, 4);
            count += 4;
            break;
        case DataIndex_Speed:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisSpeed, 4);
            count += 4;
            break;
        case DataIndex_TargetSpeed:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisTargetSpeed, 4);
            count += 4;
            break;
        case DataIndex_LimitSpeed:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisLimitSpeed, 4);
            count += 4;
            break;
        case DataIndex_Position:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisAccAngle, 4);
            count += 4;
            break;
        case DataIndex_TargetPosition:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisTargetAngle, 4);
            count += 4;
            break;
        case DataIndex_IsOpenAntiCoggingFlag:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.IsOpenAntiCoggingFlag;
            break;
        case DataIndex_AnticoggingCalibratedFlag:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.AnticoggingCalibratedFlag;
            break;
        case DataIndex_WarningInfo:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.WarningInfo;
            break;
        case DataIndex_ErrorInfo:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.ErrorInfo;
            break;
        case DataIndex_HeartbeatCycle:
            if(count > 7) goto end;
            break;
        default:
            goto end;
        }
    }
end:
    m.tx_sfid = motor.MotorID << 5 | CanCommand_returnData;
    m.tx_ff = CAN_FF_STANDARD;
    m.tx_ft = CAN_FT_DATA;
    m.tx_dlen = count;
    CanSend(CAN0, &m);
}

/// @brief can命令解析
void CanCommandAnalyze(can_receive_message_struct* msg)
{
    switch(msg->rx_sfid & 0x0000001F)
    {
    case CanCommand_setMotorMode:
        motor.NextMode = (MotorMode)msg->rx_data[0];
        break;
    case CanCommand_setTargetPosition:
        motor.AxisTargetAngle = *(float*)(msg->rx_data);
        break;
    case CanCommand_setTargetSpeed:
        motor.AxisTargetSpeed = *(float*)(msg->rx_data);
        break;
    case CanCommand_setTargetCurrent:
        motor.TargetCurrent = *(float*)(msg->rx_data);
        break;
    case CanCommand_setLimitSpeedANDCurrent:
        motor.AxisLimitSpeed = *(float*)(msg->rx_data);
        motor.LimitCurrent = *(float*)(msg->rx_data + 4);
        break;
    case CanCommand_SaveConfig:
        break;
    case CanCommand_setHeartbeat:
        break;
    case CanCommand_setAntiCogging:
        motor.IsOpenAntiCoggingFlag = msg->rx_data[0];
        break;
    case CanCommand_readData:
        canReturnDataConcatenation(msg);
        break;
    case CanCommand_InterfaceModeSelect:
        break;
    default:
        break;
    }
}

/*------------------串口协议: 变量读写辅助函数------------------*/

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

// static uint8_t spv_read_openloop_angle(const SP_Context_t* ctx, const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
// {
//     (void)ctx; (void)addr; (void)type;
//     float val = (motor.CurMode == MM_OpenLoopIF)
//                 ? motor.OpenLoopTargetAngle_IF
//                 : motor.OpenLoopTargetAngle_VF;
//     *(float*)out = val;
//     *out_len = 4;
//     return 0;
// }

// static uint8_t spv_write_openloop_angle(const SP_Context_t* ctx, void* addr, uint8_t type, const uint8_t* data, uint16_t len)
// {
//     (void)ctx; (void)addr; (void)type;
//     if(len < 4) return SP_NAK_INVALID_LEN;
//     uint32_t raw = data[0] | ((uint32_t)data[1] << 8) |
//                    ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
//     float val = *(float*)&raw;
//     if(motor.CurMode == MM_OpenLoopIF)
//         motor.OpenLoopTargetAngle_IF = val;
//     else
//         motor.OpenLoopTargetAngle_VF = val;
//     return 0;
// }

static uint8_t spv_read_sysconfig(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    (void)addr; (void)type;
    const uint8_t* src = (const uint8_t*)(SYSTEM_CONFIG_INFO_ADDR);
    *out_len = sizeof(SystemConfigInfo);
    memcpy(out, src, *out_len);
    return 0;
}

static uint8_t spv_read_logs(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    (void)addr; (void)type;
    uint8_t len = (uint8_t)*out_len;
    if(len == 0) return SP_NAK_INVALID_LEN;
    if(len > 128) len = 128; // 限制最大读取长度
    Log_Read((uint16_t*)out, len);
    *out_len = len;
    return 0;
}

/*------------------偏移宏 (编译期常量) ------------------*/
#define M_OFF(field)         offsetof(MotorInfo, field)
#define M_OFF_PID(pid, p)    (offsetof(MotorInfo, pid) + offsetof(PIDInfo, p))
#define M_OFF_SP(field)      (offsetof(MotorInfo, sp) + offsetof(SP_Context_t, field))

/*------------------变量映射表 (按协议索引 0-68)------------------*/
static const SP_VarInfo_t sp_var_map[ ] = {
    [0] = { SP_TYPE_UINT8,   1, M_OFF(MotorID),                   NULL, NULL },         // 电机ID
    [1] = { SP_TYPE_UINT8,   0, M_OFF(PolePairs),                 NULL, NULL },         // 电机极对数
    [2] = { SP_TYPE_INT8,    0, M_OFF(Direction),                 NULL, NULL },         // 电机转向
    [3] = { SP_TYPE_INT16,   1, M_OFF(ReductionRatio),            NULL, NULL },         // 减速器减速比
    [4] = { SP_TYPE_UINT32,  0, M_OFF(MAXPulse),                  NULL, NULL },         // PWM最大计数值
    [5] = { SP_TYPE_FLOAT,   0, M_OFF(Resistance),                NULL, NULL },         // 电机相电阻
    [6] = { SP_TYPE_FLOAT,   0, M_OFF(Inductance),                NULL, NULL },         // 电机相电感
    [7] = { SP_TYPE_FLOAT,   0, M_OFF(MaxCurrent),                NULL, NULL },         // 最大电流
    [8] = { SP_TYPE_FLOAT,   0, M_OFF(MaxSpeed),                  NULL, NULL },         // 最大速度
    [9] = { SP_TYPE_UINT8,   0, M_OFF(CurMode),                   NULL, NULL },         // 当前模式
    [10] = { SP_TYPE_UINT8,  1, M_OFF(NextMode),                  NULL, NULL },         // 目标模式
    [11] = { SP_TYPE_FLOAT,  0, M_OFF(Udc),                       NULL, NULL },         // 母线电压
    [12] = { SP_TYPE_FLOAT,  0, M_OFF(Temp),                      NULL, NULL },         // 温度
    [13] = { SP_TYPE_UINT16, 0, M_OFF(WarningInfo),   spv_read_warning, NULL },         // 警告信息
    [14] = { SP_TYPE_UINT16, 0, M_OFF(ErrorInfo),       spv_read_error, NULL },         // 错误信息
    // [15] = { SP_TYPE_UINT8,  0, NULL,         spv_read_detect_progress, NULL },         // 检测进度
    // [16] = { SP_TYPE_UINT16, 0, NULL,          spv_read_detect_elapsed, NULL },         // 检测已用时间
    [17] = { SP_TYPE_FLOAT,  1, M_OFF(TargetCurrent),             NULL, NULL },         // 目标电流
    [18] = { SP_TYPE_FLOAT,  1, M_OFF(LimitCurrent),              NULL, NULL },         // 限制电流
    [19] = { SP_TYPE_FLOAT,  0, M_OFF(Ia),                        NULL, NULL },         // U相电流
    [20] = { SP_TYPE_FLOAT,  0, M_OFF(Ib),                        NULL, NULL },         // V相电流
    [21] = { SP_TYPE_FLOAT,  0, M_OFF(Ic),                        NULL, NULL },         // W相电流
    [22] = { SP_TYPE_FLOAT,  0, M_OFF(Ialpha),                    NULL, NULL },         // α轴电流
    [23] = { SP_TYPE_FLOAT,  0, M_OFF(Ibeta),                     NULL, NULL },         // β轴电流
    [24] = { SP_TYPE_FLOAT,  0, M_OFF(Id),                        NULL, NULL },         // d轴电流
    [25] = { SP_TYPE_FLOAT,  0, M_OFF(Iq),                        NULL, NULL },         // q轴电流
    [26] = { SP_TYPE_FLOAT,  0, M_OFF(AxisSpeed),                 NULL, NULL },         // 输出轴速度
    [27] = { SP_TYPE_FLOAT,  1, M_OFF(TargetSpeed),               NULL, NULL },         // 目标速度
    [28] = { SP_TYPE_FLOAT,  1, M_OFF(AxisTargetSpeed),           NULL, NULL },         // 输出轴目标速度
    [29] = { SP_TYPE_FLOAT,  1, M_OFF(LimitSpeed),                NULL, NULL },         // 限制速度
    [30] = { SP_TYPE_FLOAT,  1, M_OFF(AxisLimitSpeed),            NULL, NULL },         // 输出轴限制速度
    [31] = { SP_TYPE_FLOAT,  0, M_OFF(Angle),                     NULL, NULL },         // 电角度
    [32] = { SP_TYPE_FLOAT,  1, M_OFF(TargetAngle),               NULL, NULL },         // 目标电角度
    [33] = { SP_TYPE_FLOAT,  0, M_OFF(AxisAngle),                 NULL, NULL },         // 输出轴单圈角度
    [34] = { SP_TYPE_FLOAT,  0, M_OFF(AxisAccAngle),              NULL, NULL },         // 输出轴累积角度
    [35] = { SP_TYPE_FLOAT,  1, M_OFF(AxisTargetAngle),           NULL, NULL },         // 输出轴目标角度
    [36] = { SP_TYPE_FLOAT,  0, M_OFF(Ualpha),                    NULL, NULL },         // α轴电压
    [37] = { SP_TYPE_FLOAT,  0, M_OFF(Ubeta),                     NULL, NULL },         // β轴电压
    [38] = { SP_TYPE_FLOAT,  0, M_OFF(Uq),                        NULL, NULL },         // q轴电压
    [39] = { SP_TYPE_FLOAT,  0, M_OFF(Ud),                        NULL, NULL },         // d轴电压
    [40] = { SP_TYPE_FLOAT,  0, M_OFF(Ua),                        NULL, NULL },         // U相电压
    [41] = { SP_TYPE_FLOAT,  0, M_OFF(Ub),                        NULL, NULL },         // V相电压
    [42] = { SP_TYPE_FLOAT,  0, M_OFF(Uc),                        NULL, NULL },         // W相电压
    [43] = { SP_TYPE_UINT32, 0, M_OFF(PulseA),                    NULL, NULL },         // U相PWM
    [44] = { SP_TYPE_UINT32, 0, M_OFF(PulseB),                    NULL, NULL },         // V相PWM
    [45] = { SP_TYPE_UINT32, 0, M_OFF(PulseC),                    NULL, NULL },         // W相PWM
    // [46] = { SP_TYPE_FLOAT,  1, NULL, spv_read_openloop_angle,    spv_write_openloop},  // 开环目标角度
    [47] = { SP_TYPE_UINT8,  1, M_OFF(IsOpenAntiCoggingFlag),     NULL, NULL },         // 抗齿槽开关
    [48] = { SP_TYPE_UINT8,  0, M_OFF(AnticoggingCalibratedFlag), NULL, NULL },         // 抗齿槽已校准
    [49] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoIQ, Kp),         NULL, NULL },         // q轴电流环Kp
    [50] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoIQ, Ki),         NULL, NULL },         // q轴电流环Ki
    [51] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoIQ, Kd),         NULL, NULL },         // q轴电流环Kd
    [52] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoID, Kp),         NULL, NULL },         // d轴电流环Kp
    [53] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoID, Ki),         NULL, NULL },         // d轴电流环Ki
    [54] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoID, Kd),         NULL, NULL },         // d轴电流环Kd
    [55] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoSpeed, Kp),      NULL, NULL },         // 速度环Kp
    [56] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoSpeed, Ki),      NULL, NULL },         // 速度环Ki
    [57] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoSpeed, Kd),      NULL, NULL },         // 速度环Kd
    [58] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoPosition, Kp),   NULL, NULL },         // 位置环Kp
    [59] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoPosition, Ki),   NULL, NULL },         // 位置环Ki
    [60] = { SP_TYPE_FLOAT,  1, M_OFF_PID(PIDInfoPosition, Kd),   NULL, NULL },         // 位置环Kd
    [61] = { SP_TYPE_UINT8,  1, M_OFF(HeartbeatFlag),             NULL, NULL },         // CAN心跳开关
    [62] = { SP_TYPE_UINT8,  1, M_OFF(HeartbeatCycle),            NULL, NULL },         // CAN心跳周期
    [63] = { SP_TYPE_UINT8,  1, M_OFF(Interface4PMode),           NULL, NULL },         // 4P接口模式
    [64] = { SP_TYPE_UINT16, 1, M_OFF_SP(watchdog_timeout_ms),    NULL, NULL },         // 通信看门狗超时
    [65] = { SP_TYPE_UINT32, 0, M_OFF_SP(valid_frame_count),      NULL, NULL },         // 有效帧计数
    [66] = { SP_TYPE_UINT32, 0, M_OFF_SP(crc_error_count),        NULL, NULL },         // CRC错误计数
    [67] = { SP_TYPE_ARRAY,  1, 0,                 spv_read_sysconfig, NULL },         // SystemConfigInfo
    [68] = { SP_TYPE_ARRAY,  0, 0,                      spv_read_logs, NULL },         // LogDatas
};
#define SP_VAR_COUNT (sizeof(sp_var_map) / sizeof(sp_var_map[0]))

/*------------------命令处理函数------------------*/

/// @brief 处理 0x00 紧急停止
static void SP_CmdEmergencyStop(SP_Context_t* ctx)
{
    if(ctx->frame_len < 4) return;
    uint32_t magic = *(uint32_t*)ctx->frame_data;
    if(magic != 0x53544F50) return;    // 校验魔数 "STOP"

    ClosePWM( );
    motor.NextMode = MM_NULL;
}

/// @brief 处理 0x03 保存配置
static void SP_CmdSave(SP_Context_t* ctx)
{
    uint8_t resp[2];
    uint8_t result = 0;

    ClosePWM( );
    motor.TargetCurrent = 0.0f;

    /* 直接在 Flash 写入缓冲区中构造 SystemConfigInfo */
    uint8_t buf[sizeof(SystemConfigInfo) + 1];
    buf[0] = 0;  /* CONFIG_CHANGED_FLAG: 0=有效配置 */
    SystemConfigInfo* info = (SystemConfigInfo*)&buf[1];
    info->MotorID = motor.MotorID;
    info->PolePairs = motor.PolePairs;
    info->Direction = motor.Direction;
    info->Resistance = motor.Resistance;
    info->Inductance = motor.Inductance;
    info->MotorMode = motor.CurMode;
    info->ReductionRatio = motor.ReductionRatio;
    info->EncoderOffset = Encoder.OffsetCount;
    info->MaxCurrent = motor.MaxCurrent;
    info->MaxSpeed = motor.MaxSpeed;
    info->SpeedKp = motor.PIDInfoSpeed.Kp;
    info->SpeedKi = motor.PIDInfoSpeed.Ki;
    info->PositionKp = motor.PIDInfoPosition.Kp;
    info->PositionKi = motor.PIDInfoPosition.Ki;
    info->AnticoggingCalibratedFlag = motor.AnticoggingCalibratedFlag;
    info->IsOpenAntiCoggingFlag = motor.IsOpenAntiCoggingFlag;
    info->HeartbeatFlag = motor.HeartbeatFlag;
    info->HeartbeatCycle = motor.HeartbeatCycle;

    FMCErasePages(CONFIG_CHANGED_FLAG_ADDR, 1);
    FMCWriteBytes(CONFIG_CHANGED_FLAG_ADDR, buf, sizeof(buf));
    FMCWriteWords(ANTICOGING_TABLE_ADDR, (uint32_t*)motor.AnticogongTorqueTable,
                  ANTICOGING_TABLE_NUM);

    resp[0] = SP_GetStatusFlags(ctx);
    resp[1] = result;
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_SAVE_RESP, ctx->frame_seqid, resp, 2);
}

/// @brief 处理 0x05 批量写入变量
static void SP_CmdWriteVar(SP_Context_t* ctx)
{
    uint8_t resp[1 + 2 * 64];
    uint8_t resp_len = 1;
    resp[0] = SP_GetStatusFlags(ctx);

    uint8_t pos = 0;
    uint8_t remaining = ctx->frame_len;

    while(remaining >= 1)
    {
        uint8_t var_idx = ctx->frame_data[pos++];
        remaining--;

        if(var_idx >= SP_VAR_COUNT)
        {
            resp[resp_len++] = var_idx;
            resp[resp_len++] = SP_NAK_INVALID_INDEX;
            break;
        }

        uint8_t type_size = SP_VarTypeSize(ctx->var_map[var_idx].type);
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

        uint8_t r = SP_WriteVariable(ctx, var_idx, &ctx->frame_data[pos], type_size);
        pos += type_size;
        remaining -= type_size;

        if(var_idx == 0)
            SP_SetDeviceAddr(ctx, motor.MotorID);

        resp[resp_len++] = var_idx;
        resp[resp_len++] = r;
    }

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_WRITE_VAR_RESP, ctx->frame_seqid, resp, resp_len);
}

/// @brief 处理 0x0D 批量读取变量
static void SP_CmdReadVar(SP_Context_t* ctx)
{
    uint8_t resp[1 + SP_MAX_DATA_LEN];
    uint16_t data_len = 0;
    resp[0] = SP_GetStatusFlags(ctx);

    for(uint8_t i = 0; i < ctx->frame_len; i++)
    {
        uint8_t idx = ctx->frame_data[i];
        uint16_t value_len = 0;
        uint16_t remaining = SP_MAX_DATA_LEN - data_len;
        if(remaining < 8) break;

        if(SP_ReadVariable(ctx, idx, &resp[1 + data_len], &value_len) == 0)
            data_len += value_len;
    }

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_RETURN_VAR, ctx->frame_seqid, resp, (uint8_t)(1 + data_len));
}

/// @brief 处理 0x07 系统复位
static void SP_CmdReset(SP_Context_t* ctx)
{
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
static void SP_CmdStreamCfg(SP_Context_t* ctx)
{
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
        uint8_t sz = SP_VarTypeSize(ctx->var_map[ctx->stream.var_indices[i]].type);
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
static void SP_CmdBatchRead(SP_Context_t* ctx)
{
    uint8_t data[1 + SP_MAX_DATA_LEN];
    uint16_t data_len = 0;
    data[0] = SP_GetStatusFlags(ctx);

    for(uint8_t i = 0; i < ctx->stream.var_count; i++)
    {
        uint16_t value_len = 0;
        uint16_t remaining = SP_MAX_DATA_LEN - data_len;
        if(remaining < 8) break;

        if(SP_ReadVariable(ctx, ctx->stream.var_indices[i], &data[1 + data_len], &value_len) == 0)
            data_len += value_len;
    }

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_BATCH_READ_RESP, ctx->frame_seqid,
                 data, (uint8_t)(1 + data_len));
}

/// @brief 处理 0x21 Ping
static void SP_CmdPing(SP_Context_t* ctx)
{
    uint8_t resp = SP_GetStatusFlags(ctx);
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_PING_RESP, ctx->frame_seqid, &resp, 1);
}

/*------------------长数据读写------------------*/

#define SP_LONG_READ_CHUNK  248    /* 每片最大数据字节数 (255-1状态-1总片数-1片序号-2预留) */
#define SP_LONG_WRITE_CHUNK 243    /* 每片最大数据字节数 (255-1索引-2总长-1总片数-1片序号) */

/// @brief 处理 0x0B 长数据读取
static void SP_CmdLongRead(SP_Context_t* ctx)
{
    if(ctx->frame_len < 3)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint8_t  var_idx  = ctx->frame_data[0];
    uint16_t read_len = ctx->frame_data[1] | ((uint16_t)ctx->frame_data[2] << 8);

    static uint8_t buffer[SP_LONG_BUF_SIZE];
    uint16_t total_len = sizeof(buffer);
    if(SP_ReadVariable(ctx, var_idx, buffer, &total_len) != 0)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_INDEX);
        return;
    }

    if(read_len == 0 || read_len > total_len) read_len = total_len;

    uint8_t total_frags = (uint8_t)((read_len + SP_LONG_READ_CHUNK - 1) / SP_LONG_READ_CHUNK);

    for(uint8_t frag = 0; frag < total_frags; frag++)
    {
        uint16_t offset = (uint16_t)frag * SP_LONG_READ_CHUNK;
        uint8_t  chunk_len = (uint8_t)((read_len - offset > SP_LONG_READ_CHUNK)
                                       ? SP_LONG_READ_CHUNK : (read_len - offset));

        uint8_t resp[3 + SP_LONG_READ_CHUNK];
        resp[0] = SP_GetStatusFlags(ctx);
        resp[1] = total_frags;
        resp[2] = frag;
        memcpy(&resp[3], &buffer[offset], chunk_len);

        SP_SendFrame(ctx, ctx->frame_from, SP_CMD_LONG_READ_RESP, ctx->frame_seqid,
                     resp, (uint8_t)(3 + chunk_len));
    }
}

/// @brief 处理 0x12 长数据写入
static void SP_CmdLongWrite(SP_Context_t* ctx)
{
    if(ctx->frame_len < 5)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint8_t  var_idx     = ctx->frame_data[0];
    uint16_t total_len   = ctx->frame_data[1] | ((uint16_t)ctx->frame_data[2] << 8);
    uint8_t  total_frags = ctx->frame_data[3];
    uint8_t  frag_seq    = ctx->frame_data[4];
    uint16_t frag_len    = ctx->frame_len - 5;

    if(var_idx >= SP_VAR_COUNT)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_INDEX);
        return;
    }

    /* 首片初始化 */
    if(frag_seq == 0)
    {
        ctx->long_write_var_idx = var_idx;
        ctx->long_write_total_len = total_len;
        ctx->long_write_total_frags = total_frags;
        ctx->long_write_received = 0;
        ctx->long_write_last_frag = 0;
    }

    /* 序号校验 */
    if(frag_seq != ctx->long_write_last_frag)
    {
        uint8_t resp[2] = { SP_GetStatusFlags(ctx), 2 };
        SP_SendFrame(ctx, ctx->frame_from, SP_CMD_LONG_WRITE_RESP, ctx->frame_seqid, resp, 2);
        return;
    }
    ctx->long_write_last_frag = frag_seq + 1;

    /* 累积长度检查 */
    if(ctx->long_write_received + frag_len > SP_LONG_BUF_SIZE)
    {
        uint8_t resp[2] = { SP_GetStatusFlags(ctx), 3 };
        SP_SendFrame(ctx, ctx->frame_from, SP_CMD_LONG_WRITE_RESP, ctx->frame_seqid, resp, 2);
        return;
    }

    static uint8_t sp_long_write_buf[SP_LONG_BUF_SIZE];   /* 长写累积缓冲 */

    memcpy(&sp_long_write_buf[ctx->long_write_received], &ctx->frame_data[5], frag_len);
    ctx->long_write_received += frag_len;

    /* 末片: 最终写入 */
    uint8_t result = 0;
    if(frag_seq == total_frags - 1)
    {
        result = SP_WriteVariable(ctx, var_idx, sp_long_write_buf, ctx->long_write_received);
    }

    uint8_t resp[2] = { SP_GetStatusFlags(ctx), result };
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_LONG_WRITE_RESP, ctx->frame_seqid, resp, 2);
}

/*------------------设备发现与UID------------------*/

/// @brief 处理 0x09 设备发现 (广播)
static void SP_CmdDiscovery(SP_Context_t* ctx)
{
    /* 检查本设备 ID 是否在已发现列表中 */
    for(uint8_t i = 0; i < ctx->frame_len; i++)
    {
        if(ctx->frame_data[i] == motor.MotorID) return;  // 已在列表中，不回复
    }

    /* 随机延迟 0~200ms 防止碰撞 */
    uint32_t delay_us = (GetNowTime_us( ) ^ motor.MotorID) % 200001;
    Delay_us(delay_us);

    /* 读取 MCU UID (GD32F30x: 96bit @ 0x1FFFF7E8) */
    uint8_t resp[1 + 1 + 1 + 12];  // 状态 + MotorID + FW版本 + UID
    resp[0] = SP_GetStatusFlags(ctx);
    resp[1] = motor.MotorID;
    resp[2] = 0x10;  // FW版本 v1.0
    memcpy(&resp[3], (const void*)0x1FFFF7E8, 12);

    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_DISCOVERY_RESP, 0, resp, sizeof(resp));
}

/// @brief 处理 0x01 UID 定位写入
static void SP_CmdUIDWrite(SP_Context_t* ctx)
{
    /* 格式: [var_idx(1B)] [value] [MCU_UID(12B)] */
    if(ctx->frame_len < 14)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    uint8_t var_idx = ctx->frame_data[0];

    /* 获取变量类型确定 value 长度 */
    if(var_idx >= SP_VAR_COUNT)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_INDEX);
        return;
    }

    uint8_t type_size = SP_VarTypeSize(ctx->var_map[var_idx].type);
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
    if(memcmp(&ctx->frame_data[uid_offset], (const void*)0x1FFFF7E8, 12) != 0)
        return;  // UID 不匹配，不回复

    /* UID 匹配，执行单变量写入 */
    uint8_t result = SP_WriteVariable(ctx, var_idx, &ctx->frame_data[1], type_size);

    uint8_t resp[2] = { SP_GetStatusFlags(ctx), result };
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_UID_WRITE_RESP, ctx->frame_seqid, resp, 2);
}

/*------------------事件通知------------------*/

/// @brief 处理 0x1F 事件通知配置
static void SP_CmdEventCfg(SP_Context_t* ctx)
{
    if(ctx->frame_len < 2)
    {
        SP_SendNak(ctx, SP_NAK_INVALID_LEN);
        return;
    }

    ctx->event_enabled = ctx->frame_data[0];
    ctx->event_source_mask = ctx->frame_data[1];
    ctx->event_sn = 0;
    ctx->event_target_addr = ctx->frame_from;

    uint8_t resp[4] = {
        SP_GetStatusFlags(ctx),
        ctx->event_enabled,
        ctx->event_source_mask,
        0  // result=success
    };
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_EVENT_CFG_RESP, ctx->frame_seqid, resp, 4);
}

/*------------------应用层回调 (供协议框架) ------------------*/

static uint8_t sp_get_status_flags(const SP_Context_t* ctx)
{
    (void)ctx;
    uint8_t f = 0;
    if(motor.WarningInfo) f |= SP_FLAG_WARNING;
    if(motor.ErrorInfo)   f |= SP_FLAG_ERROR;
    return f;
}

static void sp_watchdog_trigger(const SP_Context_t* ctx)
{
    (void)ctx;
    switch(motor.CurMode)
    {
    case MM_CurrentControl: motor.TargetCurrent = 0.0f; break;
    case MM_SpeedControl:   motor.AxisTargetSpeed = 0.0f; break;
    case MM_PositionControl: break;
    case MM_DetectingResistance: case MM_DetectingInductance:
    case MM_EncoderCalibration:  case MM_AnticoggingCalibration:
    case MM_OpenLoopVF: case MM_OpenLoopIF:
        motor.NextMode = MM_NULL; break;
    default: break;
    }
}

/*------------------命令表------------------*/

/* 命令表须按 cmd 升序排列 (供二分查找) */
static const SP_CmdInfo_t sp_cmd_table[ ] = {
    { SP_CMD_EMERGENCY_STOP, SP_CMD_FLAG_NONE,  SP_CmdEmergencyStop },  /* 0x00 */
    { SP_CMD_UID_WRITE,      SP_CMD_FLAG_WRITE, SP_CmdUIDWrite },       /* 0x01 */
    { SP_CMD_SAVE,           SP_CMD_FLAG_WRITE, SP_CmdSave },           /* 0x03 */
    { SP_CMD_WRITE_VAR,      SP_CMD_FLAG_WRITE, SP_CmdWriteVar },       /* 0x05 */
    { SP_CMD_RESET,          SP_CMD_FLAG_NONE,  SP_CmdReset },          /* 0x07 */
    { SP_CMD_DISCOVERY,      SP_CMD_FLAG_NONE,  SP_CmdDiscovery },      /* 0x09 */
    { SP_CMD_LONG_READ,      SP_CMD_FLAG_NONE,  SP_CmdLongRead },       /* 0x0B */
    { SP_CMD_READ_VAR,       SP_CMD_FLAG_NONE,  SP_CmdReadVar },        /* 0x0D */
    { SP_CMD_STREAM_CFG,     SP_CMD_FLAG_NONE,  SP_CmdStreamCfg },      /* 0x0F */
    { SP_CMD_LONG_WRITE,     SP_CMD_FLAG_WRITE, SP_CmdLongWrite },      /* 0x12 */
    { SP_CMD_BATCH_READ,     SP_CMD_FLAG_NONE,  SP_CmdBatchRead },      /* 0x14 */
    { SP_CMD_EVENT_CFG,      SP_CMD_FLAG_NONE,  SP_CmdEventCfg },       /* 0x1F */
    { SP_CMD_PING,           SP_CMD_FLAG_NONE,  SP_CmdPing },           /* 0x21 */
};
#define SP_CMD_COUNT (sizeof(sp_cmd_table) / sizeof(sp_cmd_table[0]))

/*------------------注册函数------------------*/

/// @brief 注册串口协议的应用层命令、变量映射表和回调
void SP_RegisterAppCommands(SP_Context_t* ctx)
{
    SP_RegisterVarMap(ctx, sp_var_map, SP_VAR_COUNT);
    SP_RegisterCmdTable(ctx, sp_cmd_table, SP_CMD_COUNT);
    ctx->var_base = (void*)&motor;
    ctx->get_status_flags_fn = sp_get_status_flags;
    ctx->watchdog_trigger_fn = sp_watchdog_trigger;
}
