#include "SerialProtocol.h"
#include "CRC8.h"
#include "Motor.h"
#include "Time.h"
#include "string.h"
#include "gd32f30x.h"

extern MotorInfo motor;	// 电机信息

/*------------------变量读写默认实现------------------*/

/// @brief 获取变量类型对应的字节数
static uint8_t sp_var_type_size(uint8_t type)
{
    switch(type)
    {
    case SP_TYPE_UINT8:  case SP_TYPE_INT8:  return 1;
    case SP_TYPE_UINT16: case SP_TYPE_INT16: return 2;
    case SP_TYPE_UINT32: case SP_TYPE_INT32: case SP_TYPE_FLOAT: return 4;
    case SP_TYPE_UINT64: case SP_TYPE_INT64: case SP_TYPE_DOUBLE: return 8;
    default: return 0;
    }
}

/// @brief 直接读取变量值 (默认实现)
static uint8_t sp_var_read_default(const SP_Context_t* ctx, const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    (void)ctx;
    switch(type)
    {
    case SP_TYPE_UINT8:   *(uint8_t*)out = *(const uint8_t*)addr;  *out_len = 1; return 1;
    case SP_TYPE_INT8:    *(int8_t*)out = *(const int8_t*)addr;   *out_len = 1; return 1;
    case SP_TYPE_UINT16:  *(uint16_t*)out = *(const uint16_t*)addr; *out_len = 2; return 1;
    case SP_TYPE_INT16:   *(int16_t*)out = *(const int16_t*)addr;  *out_len = 2; return 1;
    case SP_TYPE_UINT32:  *(uint32_t*)out = *(const uint32_t*)addr; *out_len = 4; return 1;
    case SP_TYPE_INT32:   *(int32_t*)out = *(const int32_t*)addr;  *out_len = 4; return 1;
    case SP_TYPE_FLOAT:   *(float*)out = *(const float*)addr;    *out_len = 4; return 1;
    default: return 0;
    }
}

/// @brief 直接写入变量值 (默认实现)
static uint8_t sp_var_write_default(struct SP_Context* ctx, void* addr, uint8_t type, const uint8_t* data, uint16_t len)
{
    (void)ctx;
    switch(type)
    {
    case SP_TYPE_UINT8:
        if(len < 1) return SP_NAK_INVALID_LEN;
        *(uint8_t*)addr = data[0];
        return 0;
    case SP_TYPE_INT8:
        if(len < 1) return SP_NAK_INVALID_LEN;
        *(int8_t*)addr = (int8_t)data[0];
        return 0;
    case SP_TYPE_UINT16:
        if(len < 2) return SP_NAK_INVALID_LEN;
        *(uint16_t*)addr = data[0] | ((uint16_t)data[1] << 8);
        return 0;
    case SP_TYPE_INT16:
        if(len < 2) return SP_NAK_INVALID_LEN;
        *(int16_t*)addr = (int16_t)(data[0] | ((uint16_t)data[1] << 8));
        return 0;
    case SP_TYPE_UINT32:
        if(len < 4) return SP_NAK_INVALID_LEN;
        *(uint32_t*)addr = data[0] | ((uint32_t)data[1] << 8) |
            ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
        return 0;
    case SP_TYPE_INT32:
        if(len < 4) return SP_NAK_INVALID_LEN;
        *(int32_t*)addr = (int32_t)(data[0] | ((uint32_t)data[1] << 8) |
            ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24));
        return 0;
    case SP_TYPE_FLOAT:
        if(len < 4) return SP_NAK_INVALID_LEN;
        *(uint32_t*)addr = data[0] | ((uint32_t)data[1] << 8) |
            ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
        return 0;
    default:
        return SP_NAK_UNSUPPORTED_CMD;
    }
}

/*------------------变量访问------------------*/

/// @brief 通过注册的映射表读取变量
/// @return 1=成功, 0=失败
uint8_t SP_ReadVariable(const SP_Context_t* ctx, uint8_t idx, uint8_t* out, uint16_t* out_len)
{
    if(!ctx->var_map || idx >= ctx->var_count) return 0;
    const SP_VarMapEntry_t* v = &ctx->var_map[idx];

    const SP_VarReadFn_t fn = v->read_fn ? v->read_fn : sp_var_read_default;
    return fn(ctx, v->addr, v->type, out, out_len);
}

/// @brief 通过注册的映射表写入变量
/// @return 0=成功, 非0=NAK原因码
uint8_t SP_WriteVariable(SP_Context_t* ctx, uint8_t idx, const uint8_t* data, uint16_t len)
{
    if(!ctx->var_map || idx >= ctx->var_count) return SP_NAK_INVALID_INDEX;
    const SP_VarMapEntry_t* v = &ctx->var_map[idx];

    if(v->permission == 0) return SP_NAK_READONLY;

    const SP_VarWriteFn_t fn = v->write_fn ? v->write_fn : sp_var_write_default;
    return fn(ctx, v->addr, v->type, data, len);
}

/*------------------状态标志------------------*/

/// @brief 获取响应帧状态标志，并清除已上报的标志
uint8_t SP_GetStatusFlags(SP_Context_t* ctx)
{
    uint8_t flags = 0;
    if(motor.WarningInfo != 0)    flags |= SP_STATUS_WARNING;
    if(motor.ErrorInfo != 0)      flags |= SP_STATUS_ERROR;
    if(ctx->mode_changed)         flags |= SP_STATUS_MODE_CHANGED;
    if(ctx->detection_done)       flags |= SP_STATUS_DET_DONE;
    if(ctx->device_busy)          flags |= SP_STATUS_BUSY;
    ctx->mode_changed = 0;
    ctx->detection_done = 0;
    return flags;
}

/*------------------帧发送------------------*/

/// @brief 构造并发送协议帧，同时缓存用于重复帧重放
/// @return 实际写入 Tx 缓冲区的字节数
uint8_t SP_SendFrame(SP_Context_t* ctx, uint8_t to, uint8_t cmd, uint8_t seqid,
    const uint8_t* data, uint8_t len)
{
    uint8_t buf[SP_FRAME_OVERHEAD + SP_MAX_DATA_LEN];
    uint8_t crc = 0x00;
    uint16_t idx = 0;

    buf[idx++] = SP_START_BYTE;

    buf[idx++] = ctx->device_addr;
    crc = CRC8_CalculateByte(crc, ctx->device_addr);

    buf[idx++] = to;
    crc = CRC8_CalculateByte(crc, to);

    buf[idx++] = seqid;
    crc = CRC8_CalculateByte(crc, seqid);

    buf[idx++] = cmd;
    crc = CRC8_CalculateByte(crc, cmd);

    buf[idx++] = len;
    crc = CRC8_CalculateByte(crc, len);

    if(len > 0)
    {
        memcpy(&buf[idx], data, len);
        for(uint8_t i = 0; i < len; i++)
            crc = CRC8_CalculateByte(crc, data[i]);
        idx += len;
    }

    buf[idx++] = crc;
    buf[idx++] = SP_STOP_BYTE;

    /* 缓存写入类命令的响应帧，供重复帧重放使用 */
    if(cmd != SP_CMD_READ_VAR && cmd != SP_CMD_PING && cmd != SP_CMD_NAK)
    {
        memcpy(ctx->last_resp_buf, buf, idx);
        ctx->last_resp_len = idx;
        ctx->last_resp_valid = 1;
    }

    return (uint8_t)lwrb_write(ctx->tx_buffer, buf, idx);
}

/// @brief 发送 NAK 错误响应帧
void SP_SendNak(SP_Context_t* ctx, uint8_t reason)
{
    uint8_t data[2];
    data[0] = ctx->frame_cmd;
    data[1] = reason;
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_NAK, ctx->frame_seqid, data, 2);
}

/*------------------帧有效性检查------------------*/

/// @brief 检查帧是否发送给本设备
static uint8_t SP_IsForUs(const SP_Context_t* ctx)
{
    return (ctx->frame_to == ctx->device_addr || ctx->frame_to == SP_BROADCAST_ADDR);
}

/// @brief 检查是否为重复帧
static uint8_t SP_IsDuplicateFrame(SP_Context_t* ctx)
{
    for(uint8_t i = 0; i < SP_DUP_DETECT_SLOTS; i++)
    {
        if(ctx->dup_detect[i].from == ctx->frame_from &&
            ctx->dup_detect[i].seqid == ctx->frame_seqid &&
            ctx->dup_detect[i].cmd == ctx->frame_cmd)
            return 1;
    }
    uint8_t slot = ctx->dup_index % SP_DUP_DETECT_SLOTS;
    ctx->dup_detect[slot].from = ctx->frame_from;
    ctx->dup_detect[slot].seqid = ctx->frame_seqid;
    ctx->dup_detect[slot].cmd = ctx->frame_cmd;
    ctx->dup_index++;
    return 0;
}

/*------------------帧解析状态机------------------*/

/// @brief 处理接收到的单字节数据，驱动帧解析状态机
SP_Result_t SP_ProcessByte(SP_Context_t* ctx, uint8_t data)
{
    switch(ctx->state)
    {
    case SP_STATE_START:
        if(data == SP_START_BYTE)
        {/// 检测到帧头，进入解析
            ctx->state = SP_STATE_FROM;
            ctx->crc_running = 0x00;
            ctx->data_index = 0;
            ctx->frame_len = 0;
            return SP_INPROG;
        }
        return SP_IDLE;

    case SP_STATE_FROM:
        ctx->frame_from = data;
        ctx->crc_running = CRC8_CalculateByte(ctx->crc_running, data);
        ctx->state = SP_STATE_TO;
        return SP_INPROG;

    case SP_STATE_TO:
        ctx->frame_to = data;
        ctx->crc_running = CRC8_CalculateByte(ctx->crc_running, data);
        ctx->state = SP_STATE_SEQID;
        return SP_INPROG;

    case SP_STATE_SEQID:
        ctx->frame_seqid = data;
        ctx->crc_running = CRC8_CalculateByte(ctx->crc_running, data);
        ctx->state = SP_STATE_CMD;
        return SP_INPROG;

    case SP_STATE_CMD:
        ctx->frame_cmd = data;
        ctx->crc_running = CRC8_CalculateByte(ctx->crc_running, data);
        ctx->state = SP_STATE_LEN;
        return SP_INPROG;

    case SP_STATE_LEN:
        ctx->frame_len = data;
        ctx->crc_running = CRC8_CalculateByte(ctx->crc_running, data);
        if(data == 0)
            ctx->state = SP_STATE_CRC;
        else
            ctx->state = SP_STATE_DATA;
        return SP_INPROG;

    case SP_STATE_DATA:
        ctx->crc_running = CRC8_CalculateByte(ctx->crc_running, data);
        if(ctx->data_index < SP_MAX_DATA_LEN)
        {
            ctx->frame_data[ctx->data_index++] = data;
            if(ctx->data_index >= ctx->frame_len)
                ctx->state = SP_STATE_CRC;
        }
        else
        {
            ctx->state = SP_STATE_START;
            return SP_ERR_OVF;
        }
        return SP_INPROG;

    case SP_STATE_CRC:
        if(data == ctx->crc_running)
        {
            ctx->state = SP_STATE_STOP;
        }
        else
        {
            ctx->crc_error_count++;
            ctx->state = SP_STATE_START;
            return SP_ERR_CRC;
        }
        return SP_INPROG;

    case SP_STATE_STOP:
        ctx->state = SP_STATE_START;
        if(data == SP_STOP_BYTE)
            return SP_VALID;
        return SP_ERR_STOP;
    }
    return SP_INPROG;
}

/*------------------帧分发------------------*/

/// @brief 处理完整接收的协议帧，调度到注册的命令处理函数
static void SP_HandleValidFrame(SP_Context_t* ctx)
{
    uint32_t now = GetNowTime_ms( );
    ctx->last_valid_frame_time_ms = now;

    if(!SP_IsForUs(ctx)) return;

    ctx->valid_frame_count++;

    /* 广播帧不回复 (0x09 设备发现除外) */
    if(ctx->frame_to == SP_BROADCAST_ADDR && ctx->frame_cmd != SP_CMD_DISCOVERY) return;

    /* 写入类命令重复检测: 检测到重复帧则重放缓存的响应 */
    uint8_t is_write = (ctx->frame_cmd == SP_CMD_WRITE_VAR ||
        ctx->frame_cmd == SP_CMD_SAVE ||
        ctx->frame_cmd == SP_CMD_UID_WRITE ||
        ctx->frame_cmd == SP_CMD_LONG_WRITE);
    if(is_write && SP_IsDuplicateFrame(ctx))
    {
        if(ctx->last_resp_valid)
            lwrb_write(ctx->tx_buffer, ctx->last_resp_buf, ctx->last_resp_len);
        return;
    }
    ctx->last_resp_valid = 0;

    /* 调度注册的命令处理函数 */
    if(ctx->cmd_handlers[ctx->frame_cmd])
    {
        ctx->cmd_handlers[ctx->frame_cmd](ctx);
    }
    else
    {
        SP_SendNak(ctx, SP_NAK_UNSUPPORTED_CMD);
    }
}

/*------------------批量处理与超时保护------------------*/

/// @brief 处理串口接收的所有数据（主循环中调用）
void SP_Process(SP_Context_t* ctx)
{
    uint8_t data;
    uint32_t now = GetNowTime_ms( );

    /* 超时重置 (100ms) */
    if(ctx->state != SP_STATE_START &&
        (now - ctx->last_rx_byte_time_ms) >= 100)
    {
        ctx->state = SP_STATE_START;
    }

    while(lwrb_read(ctx->rx_buffer, &data, 1) == 1)
    {
        ctx->last_rx_byte_time_ms = now;
        SP_Result_t res = SP_ProcessByte(ctx, data);
        if(res == SP_VALID)
        {
            SP_HandleValidFrame(ctx);
        }
    }
}

/*------------------数据流处理------------------*/

/// @brief 数据流定时发送处理（主循环中调用）
void SP_StreamProcess(SP_Context_t* ctx)
{
    if(!ctx->stream.active || ctx->stream.var_count == 0) return;

    uint32_t now = GetNowTime_ms( );

    if(ctx->stream.period_ms == 0)
    {/// 全速模式: 每个主循环周期均发送
    }
    else if(now < ctx->stream.next_send_time_ms)
    {
        return;
    }

    /* 检查 Tx 缓冲区空间 */
    uint16_t est_size = SP_FRAME_OVERHEAD + 1 + ctx->stream.var_count * 4;
    if(lwrb_get_free(ctx->tx_buffer) < est_size)
    {
        if(ctx->stream.period_ms == 0) return;
    }

    /* 读取变量并构造数据流帧 */
    uint8_t data[1 + SP_MAX_DATA_LEN];
    uint16_t data_len = 0;
    data[0] = SP_GetStatusFlags(ctx);
    data_len = 1;

    for(uint8_t i = 0; i < ctx->stream.var_count; i++)
    {
        uint16_t remaining = SP_MAX_DATA_LEN - data_len;
        if(remaining < 8) break;
        uint16_t value_len = 0;
        if(SP_ReadVariable(ctx, ctx->stream.var_indices[i], &data[data_len], &value_len))
            data_len += value_len;
    }

    SP_SendFrame(ctx, ctx->stream.target_addr, SP_CMD_STREAM_DATA, ctx->stream.seqid++,
        data, (uint8_t)data_len);

    if(ctx->stream.period_ms > 0)
        ctx->stream.next_send_time_ms = now + ctx->stream.period_ms;
}

/*------------------通信看门狗------------------*/

/// @brief 通信看门狗检查（主循环中调用）
void SP_WatchdogCheck(SP_Context_t* ctx)
{
    if(ctx->watchdog_timeout_ms == 0) return;

    uint32_t now = GetNowTime_ms( );

    /* 上电 5 秒抑制期 */
    if(now - ctx->boot_time_ms < 5000) return;

    uint32_t elapsed = now - ctx->last_valid_frame_time_ms;
    uint32_t effective = ctx->watchdog_timeout_ms;

    /* 数据流激活时延长超时 */
    if(ctx->stream.active)
    {
        uint32_t ext = (ctx->stream.period_ms == 0)
            ? 10000
            : (uint32_t)ctx->stream.period_ms * 10;
        if(ext > effective) effective = ext;
    }

    if(elapsed < effective) return;
    if(ctx->watchdog_triggered) return;

    ctx->watchdog_triggered = 1;

    switch(motor.CurMode)
    {
    case MM_CurrentControl:
        motor.TargetCurrent = 0.0f;		/* 电流清零 */
        break;
    case MM_SpeedControl:
        motor.AxisTargetSpeed = 0.0f;	/* 速度清零，自然减速 */
        break;
    case MM_PositionControl:
        break;							/* 保持当前位置 */
    case MM_DetectingResistance:
    case MM_DetectingInductance:
    case MM_EncoderCalibration:
    case MM_AnticoggingCalibration:
    case MM_OpenLoopVF:
    case MM_OpenLoopIF:
        motor.NextMode = MM_NULL;		/* 中止检测/开环 */
        break;
    default:
        break;
    }
}

/*------------------初始化与注册------------------*/

/// @brief 初始化协议上下文
void SP_Init(SP_Context_t* ctx, uint8_t device_addr, lwrb_t* rx_buf, lwrb_t* tx_buf)
{
    memset(ctx, 0, sizeof(SP_Context_t));
    ctx->state = SP_STATE_START;
    ctx->device_addr = device_addr;
    ctx->rx_buffer = rx_buf;
    ctx->tx_buffer = tx_buf;
    ctx->boot_time_ms = GetNowTime_ms( );
    ctx->last_valid_frame_time_ms = ctx->boot_time_ms;
    ctx->last_rx_byte_time_ms = ctx->boot_time_ms;
    ctx->stream.period_ms = 0xFFFF;
}

/// @brief 注册变量映射表
void SP_RegisterVarMap(SP_Context_t* ctx, const SP_VarMapEntry_t* map, uint8_t count)
{
    ctx->var_map = map;
    ctx->var_count = count;
}

/// @brief 批量注册命令处理表
void SP_RegisterCmdTable(SP_Context_t* ctx, const SP_CmdEntry_t* table, uint8_t count)
{
    for(uint8_t i = 0; i < count; i++)
    {
        if(table[i].cmd < 255)
            ctx->cmd_handlers[table[i].cmd] = table[i].handler;
    }
}

/*------------------事件通知------------------*/

/// @brief 发送事件通知帧 (0x1E)，含去抖和来源过滤
void SP_EventNotify(SP_Context_t* ctx, uint8_t event_code, const uint8_t* event_data, uint8_t event_len)
{
    if(!ctx->event_enabled) return;

    /* 来源掩码检查 */
    uint8_t src_bit = 0;
    if(event_code <= 2) src_bit = (uint8_t)(1 << (event_code - 1));      // 0x01模式=bit0, 0x02检测=bit1
    else if(event_code >= 3 && event_code <= 4) src_bit = 0x04;           // 0x03/0x04 警告=bit2
    else if(event_code >= 5 && event_code <= 6) src_bit = 0x08;           // 0x05/0x06 错误=bit3

    if(src_bit && !(ctx->event_source_mask & src_bit)) return;

    /* 去抖: 警告/错误触发(0x03,0x05)不做去抖，其余最小间隔50ms */
    if(event_code != 3 && event_code != 5)
    {
        uint32_t now = GetNowTime_ms( );
        static uint32_t last_send[16];
        if(now - last_send[event_code & 0x0F] < 50) return;
        last_send[event_code & 0x0F] = now;
    }

    /* 构造 0x1E 帧: [event_code][event_sn][event_data...] */
    uint8_t data[2 + 255];	// event_data 最大 255B
    data[0] = event_code;
    data[1] = ctx->event_sn++;
    if(event_len > 0) memcpy(&data[2], event_data, event_len);

    SP_SendFrame(ctx, ctx->device_addr, SP_CMD_EVENT_NOTIFY, 0, data, (uint8_t)(2 + event_len));
}

/*------------------公共访问器------------------*/

void SP_SetDeviceAddr(SP_Context_t* ctx, uint8_t addr)
{
    ctx->device_addr = addr;
}
