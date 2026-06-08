#include "SerialProtocol.h"
#include "CRC8.h"
#include "Time.h"
#include "string.h"

/*------------------变量读写默认实现------------------*/

/// @brief 获取变量类型对应的字节数
/// @param type 变量类型
/// @return 固定字节数；变长类型 (Array/String) 返回 0
uint8_t SP_VarTypeSize(uint8_t type)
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

/// @brief 默认读取实现: memcpy 直接拷贝
/// @param addr 变量地址 (var_base + offset)
/// @param type 变量类型
/// @param[out] out 输出缓冲区
/// @param[out] out_len 实际写入字节数
/// @return 0=成功 非0=错误码
static uint8_t sp_var_read_default(const void* addr, SP_VarType_t type, uint8_t* out, uint16_t* out_len)
{
    uint8_t size = SP_VarTypeSize(type);
    if(size == 0) return SP_NAK_INVALID_LEN;
    memcpy(out, addr, size);
    *out_len = size;
    return 0;
}

/// @brief 默认写入实现: memcpy 直接拷贝
/// @param addr 变量地址 (var_base + offset)
/// @param type 变量类型
/// @param data 待写入数据
/// @param len 数据长度
/// @return 0=成功 非0=NAK 原因码
static uint8_t sp_var_write_default(void* addr, SP_VarType_t type, const uint8_t* data, uint16_t len)
{
    uint8_t size = SP_VarTypeSize(type);
    if(size == 0 || len < size) return SP_NAK_INVALID_LEN;
    memcpy(addr, data, size);
    return 0;
}

/*------------------变量访问------------------*/

/// @brief 通过映射表读取变量
/// @param ctx 协议上下文
/// @param idx 变量索引
/// @param[out] out 输出缓冲区
/// @param[out] out_len 实际写入字节数
/// @return 0=成功 非0=错误码
uint8_t SP_ReadVariable(const SP_Context_t* ctx, uint8_t idx, uint8_t* out, uint16_t* out_len)
{
    if(!ctx->var_map || idx >= ctx->var_count) return SP_NAK_INVALID_LEN;
    const SP_VarInfo_t* info = &ctx->var_map[idx];

    if(info->type == SP_TYPE_INVALID
        && info->permission == SP_PERM_NONE
        && info->offset == 0
        && !info->read_fn)
        return SP_NAK_INVALID_LEN;

    const void* addr = !info->read_fn ? (const uint8_t*)ctx->var_base + info->offset : NULL;
    const SP_VarReadFn_t fn = info->read_fn ? info->read_fn : sp_var_read_default;
    return fn(addr, info->type, out, out_len);
}

/// @brief 通过映射表写入变量
/// @param ctx 协议上下文
/// @param idx 变量索引
/// @param data 待写入数据
/// @param len 数据长度
/// @return 0=成功 非0=NAK 原因码
uint8_t SP_WriteVariable(SP_Context_t* ctx, uint8_t idx, const uint8_t* data, uint16_t len)
{
    if(!ctx->var_map || idx >= ctx->var_count) return SP_NAK_INVALID_INDEX;
    const SP_VarInfo_t* info = &ctx->var_map[idx];
    if(info->permission == SP_PERM_READ_ONLY) return SP_NAK_READONLY;

    if(info->type == SP_TYPE_INVALID
        && info->permission == SP_PERM_NONE
        && info->offset == 0
        && !info->write_fn)
        return SP_NAK_INVALID_INDEX;

    void* addr = !info->write_fn ? (uint8_t*)ctx->var_base + info->offset : NULL;
    const SP_VarWriteFn_t fn = info->write_fn ? info->write_fn : sp_var_write_default;
    return fn(addr, info->type, data, len);
}

/*------------------状态标志------------------*/

/// @brief 获取响应帧状态标志并清除已上报的边沿标志
/// @param ctx 协议上下文
/// @return 状态标志位掩码
SP_StatusFlags_t SP_GetStatusFlags(SP_Context_t* ctx)
{
    uint8_t flags = 0;
    if(ctx->get_status_flags_fn) flags |= ctx->get_status_flags_fn(ctx);
    if(ctx->mode_changed)       flags |= SP_FLAG_MODE_CHANGED;
    if(ctx->detection_done)     flags |= SP_FLAG_DET_DONE;
    if(ctx->device_busy)        flags |= SP_FLAG_BUSY;
    ctx->mode_changed = 0;
    ctx->detection_done = 0;
    return flags;
}

/*------------------帧发送------------------*/

/// @brief 构造并发送一帧协议数据
/// @param ctx 协议上下文
/// @param to 目标地址
/// @param cmd 命令码
/// @param seqid 序列号
/// @param data 数据负载
/// @param len 数据长度
/// @return 实际写入 Tx 缓冲的字节数
uint8_t SP_SendFrame(SP_Context_t* ctx, uint8_t to, uint8_t cmd, uint8_t seqid, const uint8_t* data, uint8_t len)
{
    if(lwrb_get_free(ctx->tx_buffer) < SP_FRAME_OVERHEAD + len)
        return 0;

    static uint8_t buf[SP_FRAME_OVERHEAD + SP_MAX_DATA_LEN];
    uint8_t crc = 0x00;
    uint16_t index = 0;

    buf[index++] = SP_START_BYTE;
    buf[index++] = ctx->device_addr;
    crc = CRC8_CalculateByte(crc, ctx->device_addr);

    buf[index++] = to;
    crc = CRC8_CalculateByte(crc, to);

    buf[index++] = seqid;
    crc = CRC8_CalculateByte(crc, seqid);

    buf[index++] = cmd;
    crc = CRC8_CalculateByte(crc, cmd);

    buf[index++] = len;
    crc = CRC8_CalculateByte(crc, len);

    if(len > 0)
    {
        memcpy(&buf[index], data, len);
        crc = CRC8_CalculateContinue(crc, data, len);
        index += len;
    }

    buf[index++] = crc;
    buf[index++] = SP_STOP_BYTE;

    return (uint8_t)lwrb_write(ctx->tx_buffer, buf, index);
}

/// @brief 发送 NAK 错误响应帧
/// @param ctx 协议上下文
/// @param reason 错误原因码
void SP_SendNak(SP_Context_t* ctx, uint8_t reason)
{
    uint8_t data[2];
    data[0] = ctx->frame_cmd;
    data[1] = reason;
    SP_SendFrame(ctx, ctx->frame_from, SP_CMD_NAK, ctx->frame_seqid, data, 2);
}

/*------------------帧有效性检查------------------*/

/// @brief 检查帧是否发送给本设备
/// @param ctx 协议上下文
/// @return 1=是 0=否
static inline uint8_t SP_IsForUs(const SP_Context_t* ctx)
{
    return (ctx->frame_to == ctx->device_addr || ctx->frame_to == SP_BROADCAST_ADDR);
}

/*------------------帧解析状态机------------------*/

/// @brief 处理接收到的单字节，驱动帧解析状态机
/// @param ctx 协议上下文
/// @param data 接收到的字节
/// @return 状态机结果
SP_Result_t SP_ProcessByte(SP_Context_t* ctx, uint8_t data)
{
    switch(ctx->state)
    {
    case SP_STATE_START:
        if(data == SP_START_BYTE)
        {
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
        ctx->state = (data == 0) ? SP_STATE_CRC : SP_STATE_DATA;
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
            ctx->state = SP_STATE_STOP;
        else
        {
            ctx->crc_error_count++;
            ctx->state = SP_STATE_START;
            return SP_ERR_CRC;
        }
        return SP_INPROG;

    case SP_STATE_STOP:
        ctx->state = SP_STATE_START;
        if(data == SP_STOP_BYTE) return SP_VALID;
        return SP_ERR_STOP;
    }
    return SP_INPROG;
}

/*------------------帧分发------------------*/

/// @brief 二分查找命令表条目
/// @param ctx 协议上下文
/// @param cmd 命令码
/// @return 找到返回表条目指针 未找到返回 NULL
static const SP_CmdInfo_t* sp_find_cmd(const SP_Context_t* ctx, uint8_t cmd)
{
    uint8_t lo = 0, hi = ctx->cmd_count;
    while(lo < hi)
    {
        uint8_t mid = (lo + hi) >> 1;
        if(ctx->cmd_table[mid].cmd < cmd)
            lo = mid + 1;
        else
            hi = mid;
    }
    if(lo < ctx->cmd_count && ctx->cmd_table[lo].cmd == cmd)
        return &ctx->cmd_table[lo];
    return NULL;
}

/// @brief 处理完整接收的协议帧 (主机重试使用新 SeqID，从机无需重复检测)
/// @brief 处理完整接收的协议帧 调度到注册的命令处理函数
/// @param ctx 协议上下文
static void SP_HandleValidFrame(SP_Context_t* ctx)
{
    ctx->last_valid_frame_time_ms = GetNowTime_ms( );

    if(!SP_IsForUs(ctx)) return;

    ctx->valid_frame_count++;

    if(ctx->frame_to == SP_BROADCAST_ADDR && ctx->frame_cmd != SP_CMD_DISCOVERY) return;

    const SP_CmdInfo_t* entry = sp_find_cmd(ctx, ctx->frame_cmd);
    if(entry)
        entry->handler(ctx);
    else
        SP_SendNak(ctx, SP_NAK_UNSUPPORTED_CMD);
}

/*------------------批量处理与超时保护------------------*/

/// @brief 处理接收缓冲中的所有数据 (主循环中调用)
/// @param ctx 协议上下文
void SP_Process(SP_Context_t* ctx)
{
    uint8_t data;
    uint32_t now = GetNowTime_ms( );

    if(ctx->state != SP_STATE_START
        && TIME_EXPIRED(now, ctx->last_rx_byte_time_ms, SP_RECEIVE_TIMEOUT_MS))
    {
        ctx->state = SP_STATE_START;
    }

    while(lwrb_read(ctx->rx_buffer, &data, 1) == 1)
    {
        ctx->last_rx_byte_time_ms = now;
        SP_Result_t res = SP_ProcessByte(ctx, data);
        if(res == SP_VALID)
            SP_HandleValidFrame(ctx);
    }
}

/*------------------数据流处理------------------*/

/// @brief 数据流定时发送 (主循环中调用)
/// @param ctx 协议上下文
void SP_StreamProcess(SP_Context_t* ctx)
{
    if(!ctx->stream.active || ctx->stream.var_count == 0) return;

    uint32_t now = GetNowTime_ms( );

    if(ctx->stream.period_ms != 0 && TIME_BEFORE(now, ctx->stream.next_send_time_ms))
        return;

    if(lwrb_get_free(ctx->tx_buffer) < SP_FRAME_OVERHEAD + ctx->stream.frame_data_size)
    {
        if(ctx->stream.period_ms == 0) return;
    }

    uint8_t data[1 + SP_MAX_DATA_LEN];
    uint16_t data_len = 0;
    data[0] = SP_GetStatusFlags(ctx);
    data_len = 1;

    for(uint8_t i = 0; i < ctx->stream.var_count; i++)
    {
        uint16_t remaining = SP_MAX_DATA_LEN - data_len;
        if(remaining < 8) break;
        uint16_t value_len = 0;
        if(SP_ReadVariable(ctx, ctx->stream.var_indices[i], &data[data_len], &value_len) == 0)
            data_len += value_len;
    }

    SP_SendFrame(ctx, ctx->stream.target_addr, SP_CMD_STREAM_DATA, ctx->stream.seqid++, data, (uint8_t)data_len);

    if(ctx->stream.period_ms > 0)
        ctx->stream.next_send_time_ms = now + ctx->stream.period_ms;
}

/*------------------通信看门狗------------------*/

/// @brief 通信看门狗检查 (主循环中调用)
/// @param ctx 协议上下文
void SP_WatchdogCheck(SP_Context_t* ctx)
{
    if(ctx->watchdog_timeout_ms == 0) return;

    uint32_t now = GetNowTime_ms( );

    /* 上电 5 秒抑制期 (使用有符号差值防溢出) */
    if(!TIME_EXPIRED(now, ctx->boot_time_ms, 5000)) return;

    uint32_t effective = ctx->watchdog_timeout_ms;
    if(ctx->stream.active)
    {
        uint32_t ext = (ctx->stream.period_ms == 0)
            ? 10000
            : (uint32_t)ctx->stream.period_ms * 10;
        if(ext > effective) effective = ext;
    }

    if(!TIME_EXPIRED(now, ctx->last_valid_frame_time_ms, effective)) return;
    if(ctx->watchdog_triggered) return;

    ctx->watchdog_triggered = 1;
    if(ctx->watchdog_trigger_fn)
        ctx->watchdog_trigger_fn(ctx);
}

/*------------------初始化与注册------------------*/

/// @brief 初始化协议上下文
/// @param ctx 协议上下文
/// @param device_addr 本设备地址
/// @param rx_buf 接收环形缓冲区
/// @param tx_buf 发送环形缓冲区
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
/// @param ctx 协议上下文
/// @param map 变量信息表
/// @param count 表条目数
void SP_RegisterVarMap(SP_Context_t* ctx, const SP_VarInfo_t* map, uint8_t count)
{
    ctx->var_map = map;
    ctx->var_count = count;
}

/// @brief 注册命令处理表 (表须按 cmd 升序排列)
/// @param ctx 协议上下文
/// @param table 命令信息表
/// @param count 表条目数
void SP_RegisterCmdTable(SP_Context_t* ctx, const SP_CmdInfo_t* table, uint8_t count)
{
    ctx->cmd_table = table;
    ctx->cmd_count = count;
}

/*------------------事件通知------------------*/

/// @brief 发送事件通知帧 (含来源过滤和去抖)
/// @param ctx 协议上下文
/// @param event_code 事件码
/// @param event_data 事件数据
/// @param event_len 事件数据长度
void SP_EventNotify(SP_Context_t* ctx, uint8_t event_code, const uint8_t* event_data, uint8_t event_len)
{
    if(!ctx->event_enabled) return;

    /* 来源掩码检查 */
    {
        static const uint8_t sp_event_source_map[ ] = {
            [SP_EVENT_MODE_SWITCH] = 0x01,[SP_EVENT_DET_COMPLETE] = 0x02,
            [SP_EVENT_WARN_TRIGGER] = 0x04,[SP_EVENT_WARN_CLEAR] = 0x04,
            [SP_EVENT_ERR_TRIGGER] = 0x08,[SP_EVENT_ERR_CLEAR] = 0x08,
        };
        uint8_t src_bit = (event_code < sizeof(sp_event_source_map)) ? sp_event_source_map[event_code] : 0;
        if(src_bit && !(ctx->event_source_mask & src_bit)) return;
    }

    /* 去抖: 查表替代魔数 (0 = 不去抖) */
    {
        static const uint8_t sp_debounce_ms[ ] = {
            [SP_EVENT_MODE_SWITCH] = 50,
            [SP_EVENT_DET_COMPLETE] = 50,
            [SP_EVENT_WARN_TRIGGER] = 0,
            [SP_EVENT_WARN_CLEAR] = 50,
            [SP_EVENT_ERR_TRIGGER] = 0,
            [SP_EVENT_ERR_CLEAR] = 50,
        };
        static uint32_t last_send[16];
        uint8_t db_ms = (event_code < sizeof(sp_debounce_ms)) ? sp_debounce_ms[event_code] : 50;
        if(db_ms > 0)
        {
            uint32_t now = GetNowTime_ms( );
            if(!TIME_EXPIRED(now, last_send[event_code], db_ms)) return;
            last_send[event_code] = now;
        }
    }

    uint8_t data[2 + 8];
    if(event_len > 8) event_len = 8;
    data[0] = event_code;
    data[1] = ctx->event_sn++;
    if(event_len > 0) memcpy(&data[2], event_data, event_len);

    SP_SendFrame(ctx, ctx->event_target_addr, SP_CMD_EVENT_NOTIFY, 0, data, (uint8_t)(2 + event_len));
}

/*------------------公共访问器------------------*/

/// @brief 修改本设备地址
/// @param ctx 协议上下文
/// @param addr 新地址
void SP_SetDeviceAddr(SP_Context_t* ctx, uint8_t addr)
{
    ctx->device_addr = addr;
}
