#include "CAN.h"
#include "Command.h"
#include "lwrb/lwrb.h"
#include "Motor.h"
#include "Time.h"
#include "Log.h"
#include "main.h"

/*------------------CAN RX环形缓冲区------------------*/
#define CAN_RX_BUF_SIZE  (12 * sizeof(can_receive_message_struct))
static uint8_t can_rx_buf[CAN_RX_BUF_SIZE] __attribute__((aligned(4)));
static lwrb_t can_rx_rb;

/// @brief 根据连接状态重新配置CAN过滤器
/// @param ctx CAN上下文指针
/// @param state 目标连接状态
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
        /* 过滤器0: 匹配广播地址 (NodeID = 0x00) */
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

        /* 过滤器1: 匹配所有心跳帧 (cmd = 0x00)，收集已占用 NodeID */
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
        /* 过滤器0: 匹配自身ID + 广播ID */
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
        /* 过滤器0: 仅匹配广播帧 */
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

/*------------------CAN初始化------------------*/

/// @brief 初始化CAN0
/// @param ctx CAN上下文指针
void CanConfig(CAN_Context_t* ctx, uint8_t id, void* var_base)
{
    rcu_periph_clock_enable(RCU_CAN0);
    rcu_periph_clock_enable(RCU_GPIOA);

    // 初始化GPIO
    gpio_init(GPIOA, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_11);  // CAN_RX
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12); // CAN_TX

    // 配置CAN0
    can_deinit(CAN0);
    can_parameter_struct can_parameter;
    can_struct_para_init(CAN_INIT_STRUCT, &can_parameter);
    can_parameter.working_mode = CAN_NORMAL_MODE;
    can_parameter.auto_retrans = DISABLE;
    can_parameter.auto_bus_off_recovery = ENABLE;
    can_parameter.auto_wake_up = ENABLE;
    can_parameter.rec_fifo_overwrite = DISABLE;
    can_parameter.trans_fifo_order = ENABLE;
    can_parameter.time_triggered = DISABLE;
    can_parameter.prescaler = 3U;
    can_parameter.resync_jump_width = CAN_BT_SJW_1TQ;
    can_parameter.time_segment_1 = CAN_BT_BS1_14TQ;
    can_parameter.time_segment_2 = CAN_BT_BS2_5TQ;
    can_init(CAN0, &can_parameter);

    can_interrupt_enable(CAN0, CAN_INT_RFNE0);
    nvic_irq_enable(USBD_LP_CAN0_RX0_IRQn, 1, 1);

    lwrb_init(&can_rx_rb, can_rx_buf, CAN_RX_BUF_SIZE);

    /* 初始化CAN协议上下文 */
    ctx->var_base = var_base;
    ctx->id = id;
    ctx->state = CAN_STATE_DISCONNECTED;
    ctx->warning_changed_flag = 0;
    ctx->heartbeat_data_index = 25;  // 默认上报 Iq
    ctx->can_watchdog_triggered = 0;
    ctx->host_broadcast_last_ms = 0;
    ctx->host_broadcast_missed = 0;
    ctx->conn_retry_count = 0;
    ctx->conn_next_retry_ms = 0;
    ctx->conn_backoff_ms = 0;
    ctx->listened_ids_bitmap = 0;

    /* 配置 CAN 过滤器 */
    CAN_ReconfigFilter(ctx, ctx->state);
}

/// @brief 发送CAN数据帧
int8_t CanSend(uint32_t can_periph, can_trasnmit_message_struct* m)
{
    static uint8_t mailbox_number = CAN_MAILBOX0;
    if(can_transmit_states(can_periph, mailbox_number) != CAN_TRANSMIT_PENDING)
    {
        mailbox_number = can_message_transmit(can_periph, m);
        return 0;
    }
    return -1;
}

/// @brief 发送心跳帧（仅CONNECTED状态调用）
void CAN_SendHeartbeat(CAN_Context_t* ctx)
{
    MotorInfo* m = (MotorInfo*)ctx->var_base;
    can_trasnmit_message_struct msg;
    msg.tx_sfid = (ctx->id << 5) | CanCmd_Heartbeat;
    msg.tx_efid = 0;
    msg.tx_ff = CAN_FF_STANDARD;
    msg.tx_ft = CAN_FT_DATA;

    /* 固定字段: CurMode(1B) + ErrorInfo(2B, LE) + WarningChangedFlag(1B) */
    msg.tx_data[0] = (uint8_t)m->CurMode;
    msg.tx_data[1] = (uint8_t)(m->ErrorInfo.us & 0xFF);
    msg.tx_data[2] = (uint8_t)((m->ErrorInfo.us >> 8) & 0xFF);
    msg.tx_data[3] = ctx->warning_changed_flag;

    /* 可变 Data 字段：根据 heartbeat_data_index 读取对应变量 */
    uint8_t hb_idx = ctx->heartbeat_data_index;
    uint8_t data_buf[4];
    uint16_t data_len = sizeof(data_buf);

    if(SP_ReadVariable(&m->sp, hb_idx, data_buf, &data_len) == 0
        && data_len >= 1
        && data_len <= 4)
    {
        for(uint8_t i = 0; i < (uint8_t)data_len; i++)
            msg.tx_data[4 + i] = data_buf[i];
        msg.tx_dlen = (uint8_t)(4 + data_len);  // DLC = 固定4B + 可变NB
    }
    else
    {
        msg.tx_dlen = 4;  // 仅固定字段
    }

    CanSend(CAN0, &msg);
}

/// @brief 发送写入响应帧 (0x0B)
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

/// @brief 发送读取响应帧 (0x09)
void CAN_SendReadResponse(CAN_Context_t* ctx, const uint8_t* data, uint8_t len)
{
    if(len > 8) len = 8;  // CAN 单帧最大 8 字节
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

/// @brief 发送连接请求帧 (0x04)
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
    msg.tx_data[1] = 0;  // DeviceType: 0=标准电机

    uint32_t* uid = (uint32_t*)MCU_UID_ADDR;
    uint32_t uid_low = uid[0];
    msg.tx_data[2] = (uint8_t)(uid_low & 0xFF);
    msg.tx_data[3] = (uint8_t)((uid_low >> 8) & 0xFF);
    msg.tx_data[4] = (uint8_t)((uid_low >> 16) & 0xFF);
    msg.tx_data[5] = (uint8_t)((uid_low >> 24) & 0xFF);

    CanSend(CAN0, &msg);
}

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

void CAN_HeartbeatCheck(CAN_Context_t* ctx)
{
    MotorInfo* m = (MotorInfo*)ctx->var_base;
    if(ctx->state != CAN_STATE_CONNECTED) return;
    if(!m->HeartbeatFlag) return;

    static uint64_t last_heartbeat_time = 0;
    uint64_t now = GetNowTime_ms( );
    if(now - last_heartbeat_time >= m->HeartbeatCycle)
    {
        CAN_SendHeartbeat(ctx);
        last_heartbeat_time = now;
    }
}

void CAN_HostBroadcastCheck(CAN_Context_t* ctx)
{
    MotorInfo* m = (MotorInfo*)ctx->var_base;
    if(ctx->state != CAN_STATE_CONNECTED) return;
    if(ctx->host_broadcast_last_ms == 0) return;

    uint64_t now = GetNowTime_ms( );
    uint32_t broadcast_period = (uint32_t)m->HeartbeatCycle * 10;
    uint32_t timeout = broadcast_period * 3;

    if(now - ctx->host_broadcast_last_ms >= timeout)
    {
        ctx->host_broadcast_missed++;
        ctx->host_broadcast_last_ms = now;
        ctx->can_watchdog_triggered = 1;
    }
}

void CAN_Process(CAN_Context_t* ctx)
{
    MotorInfo* m = (MotorInfo*)ctx->var_base;
    can_receive_message_struct msg;
    while(lwrb_read(&can_rx_rb, &msg, sizeof(msg)) == sizeof(msg))
    {
        /* 更新通信看门狗：任何有效CAN帧均重置看门狗 */
        m->sp.last_valid_frame_time_ms = GetNowTime_ms( );

        /* 记录心跳帧的NodeID */
        uint8_t rx_cmd = msg.rx_sfid & 0x1F;
        if(rx_cmd == CanCmd_Heartbeat)
        {
            uint8_t rx_node = (msg.rx_sfid >> 5) & 0x3F;
            ctx->listened_ids_bitmap |= ((uint64_t)1 << rx_node);
        }

        CanCommandAnalyze(ctx, &msg);
    }
}

/*------------------CAN0中断服务函数------------------*/

void USBD_LP_CAN0_RX0_IRQHandler(void)
{
    can_receive_message_struct msg;
    while(can_interrupt_flag_get(CAN0, CAN_INT_FLAG_RFL0) == SET)
    {
        can_message_receive(CAN0, CAN_FIFO0, &msg);
        /* 检查缓冲区剩余空间，防止溢出丢帧 */
        if(lwrb_get_free(&can_rx_rb) < sizeof(msg))
            break;
        lwrb_write(&can_rx_rb, &msg, sizeof(msg));
    }
}

/*------------------应用层注册------------------*/

void CAN_RegisterAppCommands(CAN_Context_t* ctx, void* var_base, uint8_t id)
{
    ctx->var_base = var_base;
    ctx->id = id;
}
