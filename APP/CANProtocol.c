#include "CANProtocol.h"
#include "lwrb/lwrb.h"
#include "Time.h"
#include "main.h"
#include "CAN.h"

/// @brief 注册CAN命令分派表
/// @param ctx 协议上下文
/// @param id 命令表条目数
/// @param vctx 变量上下文
/// @param rx_rb 接收环形缓冲区
void CAN_ProtocolInit(CAN_Context_t* ctx, uint8_t id, VarContext_t* vctx, lwrb_t* rx_rb)
{
    ctx->var_ctx = vctx;
    ctx->rx_rb = rx_rb;
    ctx->id = id;
    ctx->state = CAN_STATE_DISCONNECTED;
    ctx->warning_changed_flag = 0;
    ctx->heartbeat_data_index = 25;
    ctx->can_watchdog_triggered = 0;
    ctx->host_broadcast_last_ms = 0;
    ctx->host_broadcast_missed = 0;
    ctx->conn_retry_count = 0;
    ctx->conn_next_retry_ms = 0;
    ctx->conn_backoff_ms = 0;
    ctx->listened_ids_bitmap = 0;

    CAN_ReconfigFilter(ctx, ctx->state);
}

/*------------------过滤器配置------------------*/

void CAN_ReconfigFilter(CAN_Context_t* ctx, CAN_ConnState_t state)
{
    can_filter_parameter_struct f;

    /* 先停用过滤器0和1 */
    f.filter_number = 0;
    f.filter_enable = DISABLE;
    can_filter_init(&f);
    f.filter_number = 1;
    f.filter_enable = DISABLE;
    can_filter_init(&f);

    switch(state)
    {
    case CAN_STATE_DISCONNECTED:
        f.filter_list_high = 0x00 << 10;
        f.filter_list_low = 0x00 << 10;
        f.filter_mask_high = 0x3F << 10;
        f.filter_mask_low = 0x3F << 10;
        f.filter_fifo_number = CAN_FIFO0;
        f.filter_number = 0;
        f.filter_mode = CAN_FILTERMODE_MASK;
        f.filter_bits = CAN_FILTERBITS_16BIT;
        f.filter_enable = ENABLE;
        can_filter_init(&f);

        f.filter_list_high = 0x00;
        f.filter_list_low = 0x00;
        f.filter_mask_high = 0x1F;
        f.filter_mask_low = 0x1F;
        f.filter_fifo_number = CAN_FIFO0;
        f.filter_number = 1;
        f.filter_mode = CAN_FILTERMODE_MASK;
        f.filter_bits = CAN_FILTERBITS_16BIT;
        f.filter_enable = ENABLE;
        can_filter_init(&f);
        break;

    case CAN_STATE_CONNECTED:
        f.filter_list_high = ctx->id << 10;
        f.filter_list_low = 0x3F << 10;
        f.filter_mask_high = 0x3F << 10;
        f.filter_mask_low = 0x3F << 10;
        f.filter_fifo_number = CAN_FIFO0;
        f.filter_number = 0;
        f.filter_mode = CAN_FILTERMODE_MASK;
        f.filter_bits = CAN_FILTERBITS_16BIT;
        f.filter_enable = ENABLE;
        can_filter_init(&f);
        break;

    case CAN_STATE_SILENT:
        f.filter_list_high = 0x00 << 10;
        f.filter_list_low = 0x00 << 10;
        f.filter_mask_high = 0x3F << 10;
        f.filter_mask_low = 0x3F << 10;
        f.filter_fifo_number = CAN_FIFO0;
        f.filter_number = 0;
        f.filter_mode = CAN_FILTERMODE_MASK;
        f.filter_bits = CAN_FILTERBITS_16BIT;
        f.filter_enable = ENABLE;
        can_filter_init(&f);
        break;
    }
}

/*------------------发送函数------------------*/

void CAN_SendHeartbeat(CAN_Context_t* ctx, uint8_t cur_mode, uint16_t error_info)
{
    can_trasnmit_message_struct msg;
    msg.tx_sfid = (ctx->id << 5) | CanCmd_Heartbeat;
    msg.tx_efid = 0;
    msg.tx_ff = CAN_FF_STANDARD;
    msg.tx_ft = CAN_FT_DATA;

    /* 固定字段: CurMode(1B) + ErrorInfo(2B, LE) + WarningChangedFlag(1B) */
    msg.tx_data[0] = cur_mode;
    msg.tx_data[1] = (uint8_t)(error_info & 0xFF);
    msg.tx_data[2] = (uint8_t)((error_info >> 8) & 0xFF);
    msg.tx_data[3] = ctx->warning_changed_flag;

    /* 可变 Data 字段 */
    uint8_t hb_idx = ctx->heartbeat_data_index;
    uint8_t data_buf[4];
    uint16_t data_len = sizeof(data_buf);

    if(VarRead(ctx->var_ctx, hb_idx, data_buf, &data_len) == 0
        && data_len >= 1
        && data_len <= 4)
    {
        for(uint8_t i = 0; i < (uint8_t)data_len; i++)
            msg.tx_data[4 + i] = data_buf[i];
        msg.tx_dlen = (uint8_t)(4 + data_len);
    }
    else
    {
        msg.tx_dlen = 4;
    }

    CanSend(CAN0, &msg);
}

void CAN_SendWriteResponse(CAN_Context_t* ctx, uint8_t req_cmd, uint8_t result)
{
    can_trasnmit_message_struct msg;
    msg.tx_sfid = (ctx->id << 5) | CanCmd_WriteResponse;
    msg.tx_efid = 0;
    msg.tx_ff = CAN_FF_STANDARD;
    msg.tx_ft = CAN_FT_DATA;
    msg.tx_dlen = 2;
    msg.tx_data[0] = req_cmd;
    msg.tx_data[1] = result;
    CanSend(CAN0, &msg);
}

void CAN_SendReadResponse(CAN_Context_t* ctx, const uint8_t* data, uint8_t len)
{
    if(len > 8) len = 8;
    can_trasnmit_message_struct msg;
    msg.tx_sfid = (ctx->id << 5) | CanCmd_ReadResponse;
    msg.tx_efid = 0;
    msg.tx_ff = CAN_FF_STANDARD;
    msg.tx_ft = CAN_FT_DATA;
    msg.tx_dlen = len;
    for(uint8_t i = 0; i < len; i++)
        msg.tx_data[i] = data[i];
    CanSend(CAN0, &msg);
}

static void CAN_SendConnectRequest(CAN_Context_t* ctx)
{
    can_trasnmit_message_struct msg;

    uint8_t req_id = ctx->id;
    if(ctx->listened_ids_bitmap & ((uint64_t)1 << req_id))
        req_id = 0xFF;

    msg.tx_sfid = (ctx->id << 5) | CanCmd_ConnectRequest;
    msg.tx_efid = 0;
    msg.tx_ff = CAN_FF_STANDARD;
    msg.tx_ft = CAN_FT_DATA;
    msg.tx_dlen = 6;
    msg.tx_data[0] = req_id;
    msg.tx_data[1] = 0;

    uint32_t* uid = (uint32_t*)MCU_UID_ADDR;
    uint32_t uid_low = uid[0];
    msg.tx_data[2] = (uint8_t)(uid_low & 0xFF);
    msg.tx_data[3] = (uint8_t)((uid_low >> 8) & 0xFF);
    msg.tx_data[4] = (uint8_t)((uid_low >> 16) & 0xFF);
    msg.tx_data[5] = (uint8_t)((uid_low >> 24) & 0xFF);

    CanSend(CAN0, &msg);
}

/*------------------连接管理------------------*/

static uint32_t CAN_CalcBackoff(uint8_t retry_count)
{
    if(retry_count == 0)
    {
        uint32_t* uid = (uint32_t*)MCU_UID_ADDR;
        uint32_t hash = (uid[0] >> 16) ^ (uid[0] & 0xFFFF) ^ (uid[1] & 0xFF);
        return hash % 200;
    }
    uint32_t base = 200U * (1U << retry_count);
    return (base > 5000U) ? 5000U : base;
}

void CAN_ConnStateMachine(CAN_Context_t* ctx)
{
    uint64_t now = GetNowTime_ms( );

    switch(ctx->state)
    {
    case CAN_STATE_DISCONNECTED:
        if(ctx->host_broadcast_last_ms != 0
            && ctx->conn_next_retry_ms == 0)
        {
            ctx->conn_backoff_ms = CAN_CalcBackoff(ctx->conn_retry_count);
            ctx->conn_next_retry_ms = now + ctx->conn_backoff_ms;
        }

        if(ctx->conn_next_retry_ms != 0
            && now >= ctx->conn_next_retry_ms
            && ctx->conn_retry_count == 0)
        {
            CAN_SendConnectRequest(ctx);
            ctx->conn_retry_count = 1;
            ctx->conn_next_retry_ms = now + 100;
        }

        if(ctx->conn_retry_count > 0
            && ctx->conn_next_retry_ms != 0
            && now >= ctx->conn_next_retry_ms
            && ctx->state == CAN_STATE_DISCONNECTED)
        {
            if(ctx->conn_retry_count >= 5)
            {
                ctx->state = CAN_STATE_SILENT;
                ctx->conn_retry_count = 0;
                ctx->conn_next_retry_ms = 0;
                CAN_ReconfigFilter(ctx, CAN_STATE_SILENT);
            }
            else
            {
                ctx->conn_backoff_ms = CAN_CalcBackoff(ctx->conn_retry_count);
                ctx->conn_next_retry_ms = now + ctx->conn_backoff_ms;
                ctx->conn_retry_count++;
            }
        }
        break;

    case CAN_STATE_SILENT:
        break;

    case CAN_STATE_CONNECTED:
        break;
    }
}

/*------------------心跳与广播检查------------------*/

void CAN_HeartbeatCheck(CAN_Context_t* ctx, uint8_t heartbeat_flag, uint8_t heartbeat_cycle,
    uint8_t cur_mode, uint16_t error_info)
{
    if(ctx->state != CAN_STATE_CONNECTED) return;
    if(!heartbeat_flag) return;

    static uint64_t last_heartbeat_time = 0;
    uint64_t now = GetNowTime_ms( );
    if(now - last_heartbeat_time >= heartbeat_cycle)
    {
        CAN_SendHeartbeat(ctx, cur_mode, error_info);
        last_heartbeat_time = now;
    }
}

void CAN_HostBroadcastCheck(CAN_Context_t* ctx, uint8_t heartbeat_cycle)
{
    if(ctx->state != CAN_STATE_CONNECTED) return;
    if(ctx->host_broadcast_last_ms == 0) return;

    uint64_t now = GetNowTime_ms( );
    uint32_t broadcast_period = (uint32_t)heartbeat_cycle * 10;
    uint32_t timeout = broadcast_period * 3;

    if(now - ctx->host_broadcast_last_ms >= timeout)
    {
        ctx->host_broadcast_missed++;
        ctx->host_broadcast_last_ms = now;
        ctx->can_watchdog_triggered = 1;
    }
}

/*------------------CAN帧处理------------------*/

void CAN_Process(CAN_Context_t* ctx)
{
    can_receive_message_struct msg;
    while(lwrb_read(ctx->rx_rb, &msg, sizeof(msg)) == sizeof(msg))
    {
        uint8_t rx_cmd = msg.rx_sfid & 0x1F;
        if(rx_cmd == CanCmd_Heartbeat)
        {
            uint8_t rx_node = (msg.rx_sfid >> 5) & 0x3F;
            ctx->listened_ids_bitmap |= ((uint64_t)1 << rx_node);
        }

        CanCommandAnalyze(ctx, &msg);
    }
}

void CAN_RegisterCmdTable(CAN_Context_t* ctx, const CAN_CmdEntry_t* table, uint8_t count)
{
    ctx->cmd_table = table;
    ctx->cmd_count = count;
}

void CanCommandAnalyze(CAN_Context_t* ctx, can_receive_message_struct* msg)
{
    uint8_t cmd = msg->rx_sfid & 0x1F;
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
        ctx->cmd_table[lo].handler(ctx, msg);
}
