#ifndef __SERIAL_PROTOCOL_H
#define __SERIAL_PROTOCOL_H

#include <stdint.h>
#include "lwrb/lwrb.h"

/*------------------协议常量------------------*/
#define SP_START_BYTE         0xAA
#define SP_STOP_BYTE          0x55
#define SP_BROADCAST_ADDR     0xFF  // 广播地址 (所有设备都响应)
#define SP_MAX_DATA_LEN       255   // 单帧最大数据长度 (受限于1字节长度字段)
#define SP_FRAME_OVERHEAD     8     // Start+From+To+SeqID+Cmd+Len+CRC+Stop
#define SP_DUP_DETECT_SLOTS   4     // 重复帧检测槽位数 (发送者地址 + 序列号 + 命令字)
#define SP_MAX_STREAM_VARS    64    // 最大数据流变量数 (受限于帧数据长度和状态标志占用)
#define SP_RECEIVE_TIMEOUT_MS 100   // 接收超时 (ms)，超过则丢弃未完成帧
#define SP_EVENT_DATA_MAX_LEN 2     // 事件数据最大长度 (字节)

/*------------------响应帧状态标志 (Data 首字节)------------------*/
typedef uint8_t SP_StatusFlags_t;

#define SP_FLAG_WARNING      0x01
#define SP_FLAG_ERROR        0x02
#define SP_FLAG_MODE_CHANGED 0x04
#define SP_FLAG_DET_DONE     0x08
#define SP_FLAG_BUSY         0x10

/*------------------命令码------------------*/
typedef enum _SP_Command
{
    SP_CMD_EMERGENCY_STOP = 0x00,
    SP_CMD_UID_WRITE = 0x01,
    SP_CMD_UID_WRITE_RESP = 0x02,
    SP_CMD_SAVE = 0x03,
    SP_CMD_SAVE_RESP = 0x04,
    SP_CMD_WRITE_VAR = 0x05,
    SP_CMD_WRITE_VAR_RESP = 0x06,
    SP_CMD_RESET = 0x07,
    SP_CMD_RESET_RESP = 0x08,
    SP_CMD_DISCOVERY = 0x09,
    SP_CMD_DISCOVERY_RESP = 0x0A,
    SP_CMD_LONG_READ = 0x0B,
    SP_CMD_LONG_READ_RESP = 0x0C,
    SP_CMD_READ_VAR = 0x0D,
    SP_CMD_RETURN_VAR = 0x0E,
    SP_CMD_STREAM_CFG = 0x0F,
    SP_CMD_STREAM_CFG_RESP = 0x10,
    SP_CMD_STREAM_DATA = 0x11,
    SP_CMD_LONG_WRITE = 0x12,
    SP_CMD_LONG_WRITE_RESP = 0x13,
    SP_CMD_BATCH_READ = 0x14,
    SP_CMD_BATCH_READ_RESP = 0x15,
    SP_CMD_ENTER_BL = 0x16,
    SP_CMD_ENTER_BL_RESP = 0x17,
    SP_CMD_BL_INFO = 0x18,
    SP_CMD_BL_INFO_RESP = 0x19,
    SP_CMD_BL_ERASE = 0x1A,
    SP_CMD_BL_ERASE_RESP = 0x1B,
    SP_CMD_BL_WRITE = 0x1C,
    SP_CMD_BL_WRITE_RESP = 0x1D,
    SP_CMD_EVENT_NOTIFY = 0x1E,
    SP_CMD_EVENT_CFG = 0x1F,
    SP_CMD_EVENT_CFG_RESP = 0x20,
    SP_CMD_PING = 0x21,
    SP_CMD_PING_RESP = 0x22,
    SP_CMD_EXEC_FW = 0x23,
    SP_CMD_EXEC_FW_RESP = 0x24,
    SP_CMD_EXIT_BL = 0x25,
    SP_CMD_EXIT_BL_RESP = 0x26,
    SP_CMD_CRC32_CHECK = 0x27,
    SP_CMD_CRC32_RESP = 0x28,
    SP_CMD_FW_UPDATE_REQ = 0x29,
    SP_CMD_FW_UPDATE_RESP = 0x2A,
    SP_CMD_FW_BUSY = 0xFA,
    SP_CMD_NAK = 0xFF,
} SP_Command_t;

/*------------------变量类型 ID------------------*/
typedef enum _SP_VarType
{
    SP_TYPE_INVALID = 0x00, // 无效类型 (默认)
    SP_TYPE_UINT8 = 0x01,
    SP_TYPE_UINT16,
    SP_TYPE_UINT32,
    SP_TYPE_UINT64,
    SP_TYPE_INT8,
    SP_TYPE_INT16,
    SP_TYPE_INT32,
    SP_TYPE_INT64,
    SP_TYPE_FLOAT,
    SP_TYPE_DOUBLE,
    SP_TYPE_ARRAY,
    SP_TYPE_STRING,
} SP_VarType_t;

typedef enum _SP_Permission
{
    SP_PERM_NONE = 0,       // 无效权限 (默认)
    SP_PERM_READ_ONLY = 1,  // 只读变量
    SP_PERM_READ_WRITE = 2,  // 读写变量
} SP_Permission_t;

/*------------------NAK 原因码------------------*/
typedef enum _SP_NAKReason
{
    SP_NAK_UNSUPPORTED_CMD = 0x00,  // 不支持的命令
    SP_NAK_INVALID_LEN = 0x01,      // 无效的数据长度
    SP_NAK_INVALID_INDEX = 0x02,    // 无效的变量索引
    SP_NAK_READONLY = 0x03,         // 变量只读
    SP_NAK_OUT_OF_RANGE = 0x04,     // 数值超出允许范围
    SP_NAK_MODE_DENIED = 0x05,      // 当前模式不允许执行该命令
    SP_NAK_FLASH_FAIL = 0x06,       // 闪存操作失败
    SP_NAK_BUSY = 0x07,             // 设备忙，无法处理请求
    SP_NAK_BUSY_BACKOFF = 0x08,     // 设备忙，请稍后重试
} SP_NAKReason_t;

/*------------------状态机------------------*/
typedef enum _SP_State
{
    SP_STATE_START,
    SP_STATE_FROM,
    SP_STATE_TO,
    SP_STATE_SEQID,
    SP_STATE_CMD,
    SP_STATE_LEN,
    SP_STATE_DATA,
    SP_STATE_CRC,
    SP_STATE_STOP,
} SP_State_t;

typedef enum _SP_Result
{
    SP_OK = 0,      // 成功处理字节，继续接收下一字节
    SP_VALID = 1,   // 成功接收完整帧，已准备好处理
    SP_INPROG = 2,  // 成功处理字节，当前帧仍在接收中
    SP_IDLE = 3,    // 当前空闲，未接收任何帧
    SP_ERR_CRC = -1,    // CRC 校验失败，丢弃当前帧
    SP_ERR_STOP = -2,   // 期望的停止字节未到达，丢弃当前帧
    SP_ERR_OVF = -3,    // 数据长度超过最大值，丢弃当前帧
} SP_Result_t;

/* 变量读写内部结果码 */

/* 事件码 (uint16_t 位掩码，每个 bit 代表一个独立事件，可直接用于掩码过滤) */
typedef enum _SP_EventCode
{
    SP_EVENT_MODE_SWITCH = 0x0001,  // bit 0: 模式切换
    SP_EVENT_DET = 0x0002,          // bit 1: 参数检测事件（完成/失败/中断）
    SP_EVENT_WARN = 0x0004,         // bit 2: 警告变化
    SP_EVENT_ERR = 0x0008,          // bit 3: 错误变化
    SP_EVENT_BL_STATUS = 0x0010,    // bit 4: Bootloader 状态
    SP_EVENT_WDG_TIMEOUT = 0x0020,  // bit 5: 看门狗超时
    SP_EVENT_SYS_READY = 0x0040,    // bit 6: 系统就绪
} SP_EventCode_t;

/// @brief 事件槽位
typedef struct _SP_EventSlot
{
    uint16_t event_code;    // 事件码 (SP_EventCode_t 位掩码)
    uint8_t  event_data[SP_EVENT_DATA_MAX_LEN]; // 事件数据
    uint8_t  event_len;     // 实际数据长度
    uint8_t  dirty;         // 脏标志: 1=待发送
} SP_EventSlot_t;

/*------------------前向声明------------------*/
typedef struct SP_Context SP_Context_t;

/* 时间类型 */
typedef uint64_t SP_Time_t;
typedef SP_Time_t(*SP_GetTimeFn_t)(void);

/*------------------回调函数类型------------------*/
typedef uint8_t(*SP_VarReadFn_t) (const void* addr, SP_VarType_t type, uint8_t* out, uint16_t* out_len);
typedef uint8_t(*SP_VarWriteFn_t) (void* addr, SP_VarType_t type, const uint8_t* data, uint16_t len);
typedef void (*SP_CmdHandler_t) (SP_Context_t* ctx);

/*--- 应用层回调类型 ---*/
typedef uint8_t(*SP_GetStatusFlagsFn_t)(const SP_Context_t* ctx);
typedef void (*SP_WatchdogTriggerFn_t)(const SP_Context_t* ctx);

/*------------------变量映射条目------------------*/
typedef struct _SP_VarInfo
{
    SP_VarType_t type;          /* SP_VarType_t */
    SP_Permission_t permission; /* 0=只读, 1=读写 */
    uint16_t offset;            // 相对于 var_base 的偏移地址 (当 read_fn/write_fn 不为 NULL 时忽略)
    SP_VarReadFn_t read_fn;     /* 自定义读函数 */
    SP_VarWriteFn_t write_fn;   /* 自定义写函数 */
} SP_VarInfo_t;

/*------------------命令映射条目------------------*/
#define SP_CMD_FLAG_NONE      0x00
#define SP_CMD_FLAG_WRITE     0x01	/* 写入类命令 (需重复帧检测 + 响应缓存) */

typedef struct _SP_CmdInfo
{
    uint8_t          cmd;      /* 命令码 */
    uint8_t          flags;    /* SP_CMD_FLAG_xxx 组合 */
    SP_CmdHandler_t  handler;  /* 命令处理函数 */
} SP_CmdInfo_t;

/*------------------协议上下文------------------*/
typedef struct SP_Context
{
    SP_State_t state;           /* 帧解析状态 */
    uint8_t    crc_running;     /* CRC 增量值 */
    uint8_t    data_index;      /* 当前数据位偏移 */

    /* 当前帧信息 */
    uint8_t frame_from;         /* 发送者地址 */
    uint8_t frame_to;           /* 接收者地址 */
    uint8_t frame_seqid;        /* 帧序列号 */
    uint8_t frame_cmd;          /* 命令字 */
    uint8_t frame_len;          /* 数据长度 */
    uint8_t frame_data[SP_MAX_DATA_LEN]; /* 帧数据 */

    uint8_t  device_addr;       /* 本设备地址 */
    SP_Time_t last_rx_byte_time_ms; /* 最后一次收到字节的时间 */

    /* 状态标志 */
    uint8_t mode_changed;       /* 模式发生变化 */
    uint8_t detection_done;     /* 参数检测完成 */
    uint8_t device_busy;        /* 设备忙 */

    /* I/O 缓冲 */
    lwrb_t* rx_buffer;          /* 接收环形缓冲区 */
    lwrb_t* tx_buffer;          /* 发送环形缓冲区 */

    /* 计数器 */
    uint32_t valid_frame_count; /* 有效帧计数 */
    uint32_t crc_error_count;   /* CRC 错误计数 */

    /* 数据流配置 */
    struct _stream
    {
        uint16_t period_ms;     /* 发送周期(0=全速, 0xFFFE=查询, 0xFFFF=停止) */
        uint8_t  var_indices[SP_MAX_STREAM_VARS]; /* 上报变量索引 */
        uint8_t  var_count;     /* 变量个数 */
        uint16_t frame_data_size; /* 预计算: 状态标志(1B) + 所有变量固定大小之和 */
        SP_Time_t next_send_time_ms; /* 下次发送时间 */
        uint8_t  seqid;         /* 数据流 SeqID */
        uint8_t  active;        /* 是否激活 */
        uint8_t  target_addr;   /* 目标地址 */
    } stream;

    /* 通信看门狗 */
    uint16_t watchdog_timeout_ms;   /* 超时值(ms), 0=关闭 */
    SP_Time_t last_valid_frame_time_ms; /* 最后一次收到有效帧时间 */
    SP_Time_t boot_time_ms;              /* 启动时间 */
    uint8_t  watchdog_triggered;        /* 已触发标志 */

    /* 事件通知配置 */
    uint8_t  event_enabled;     /* 事件通知开关 */
    uint16_t event_mask;        /* 事件使能掩码 (bit=1 → 该事件允许发送，直接对应 SP_EventCode_t) */
    uint8_t  event_sn;          /* 事件序列号(0-255,自增) */
    uint8_t  event_target_addr; /* 事件通知目标地址 */
    SP_EventSlot_t event_slots[16]; /* 事件槽位 (按 bit 位索引，ISR 写入，主循环发送) */

    /* 注册表 */
    const SP_VarInfo_t* var_map;   /* 变量映射表 */
    uint8_t var_count; /* 变量个数 */
    void*   var_base;  /* 变量基址 (→ &motor)，多实例切换此指针 */
    const SP_CmdInfo_t* cmd_table; /* 命令调度表 (按cmd升序排列) */
    uint8_t cmd_count; /* 命令表条目数 */

    /* 应用层回调 (解耦 motor 依赖) */
    SP_GetStatusFlagsFn_t  get_status_flags_fn;  /* NULL → 仅内部标志位 */
    SP_WatchdogTriggerFn_t watchdog_trigger_fn;  /* NULL → 仅置位不动作 */
    SP_GetTimeFn_t get_time_fn;        /* 获取当前时间 (ms) */
} SP_Context_t;

/*------------------API------------------*/
void SP_Init(SP_Context_t* ctx, uint8_t device_addr, lwrb_t* rx_buf, lwrb_t* tx_buf);
void SP_RegisterVarMap(SP_Context_t* ctx, const SP_VarInfo_t* map, uint8_t count);
void SP_RegisterCmdTable(SP_Context_t* ctx, const SP_CmdInfo_t* table, uint8_t count);

/*------------------帧处理------------------*/
SP_Result_t SP_ProcessByte(SP_Context_t* ctx, uint8_t data);
void SP_Process(SP_Context_t* ctx);
uint8_t SP_SendFrame(SP_Context_t* ctx, uint8_t to, uint8_t cmd, uint8_t seqid, const uint8_t* data, uint8_t len);
void SP_SendNak(SP_Context_t* ctx, uint8_t reason);

/*------------------变量访问------------------*/
uint8_t SP_ReadVariable(const SP_Context_t* ctx, uint8_t idx, uint8_t* out, uint16_t* out_len);
uint8_t SP_WriteVariable(SP_Context_t* ctx, uint8_t idx, const uint8_t* data, uint16_t len);

/*------------------状态标志------------------*/
SP_StatusFlags_t SP_GetStatusFlags(SP_Context_t* ctx);

/*------------------运行时------------------*/
void SP_StreamProcess(SP_Context_t* ctx);
void SP_WatchdogCheck(SP_Context_t* ctx);

/*------------------事件通知------------------*/
void SP_EventNotify(SP_Context_t* ctx, SP_EventCode_t event_code, const uint8_t* event_data, uint8_t event_len);
void SP_FlushEvents(SP_Context_t* ctx);   // 主循环调用，发送所有脏槽位

/*------------------工具函数------------------*/
uint8_t SP_VarTypeSize(uint8_t type);

#endif /* __SERIAL_PROTOCOL_H */
