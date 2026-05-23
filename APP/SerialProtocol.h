#ifndef __SERIAL_PROTOCOL_H
#define __SERIAL_PROTOCOL_H

#include <stdint.h>
#include "lwrb/lwrb.h"

/*------------------协议常量------------------*/
#define SP_START_BYTE         0xAA
#define SP_STOP_BYTE          0x55
#define SP_BROADCAST_ADDR     0xFF
#define SP_MAX_DATA_LEN       255
#define SP_FRAME_OVERHEAD     8		/* Start+From+To+SeqID+Cmd+Len+CRC+Stop */
#define SP_DUP_DETECT_SLOTS   4
#define SP_MAX_STREAM_VARS    64

/*------------------响应帧状态标志 (Data 首字节)------------------*/
#define SP_STATUS_WARNING      0x01
#define SP_STATUS_ERROR        0x02
#define SP_STATUS_MODE_CHANGED 0x04
#define SP_STATUS_DET_DONE     0x08
#define SP_STATUS_BUSY         0x10

/*------------------命令码------------------*/
typedef enum _SP_Command
{
    SP_CMD_EMERGENCY_STOP  = 0x00,
    SP_CMD_UID_WRITE       = 0x01,
    SP_CMD_UID_WRITE_RESP  = 0x02,
    SP_CMD_SAVE            = 0x03,
    SP_CMD_SAVE_RESP       = 0x04,
    SP_CMD_WRITE_VAR       = 0x05,
    SP_CMD_WRITE_VAR_RESP  = 0x06,
    SP_CMD_RESET           = 0x07,
    SP_CMD_RESET_RESP      = 0x08,
    SP_CMD_DISCOVERY       = 0x09,
    SP_CMD_DISCOVERY_RESP  = 0x0A,
    SP_CMD_LONG_READ       = 0x0B,
    SP_CMD_LONG_READ_RESP  = 0x0C,
    SP_CMD_READ_VAR        = 0x0D,
    SP_CMD_RETURN_VAR      = 0x0E,
    SP_CMD_STREAM_CFG      = 0x0F,
    SP_CMD_STREAM_CFG_RESP = 0x10,
    SP_CMD_STREAM_DATA     = 0x11,
    SP_CMD_LONG_WRITE      = 0x12,
    SP_CMD_LONG_WRITE_RESP = 0x13,
    SP_CMD_BATCH_READ      = 0x14,
    SP_CMD_BATCH_READ_RESP = 0x15,
    SP_CMD_ENTER_BL        = 0x16,
    SP_CMD_ENTER_BL_RESP   = 0x17,
    SP_CMD_BL_INFO         = 0x18,
    SP_CMD_BL_INFO_RESP    = 0x19,
    SP_CMD_BL_ERASE        = 0x1A,
    SP_CMD_BL_ERASE_RESP   = 0x1B,
    SP_CMD_BL_WRITE        = 0x1C,
    SP_CMD_BL_WRITE_RESP   = 0x1D,
    SP_CMD_EVENT_NOTIFY    = 0x1E,
    SP_CMD_EVENT_CFG       = 0x1F,
    SP_CMD_EVENT_CFG_RESP  = 0x20,
    SP_CMD_PING            = 0x21,
    SP_CMD_PING_RESP       = 0x22,
    SP_CMD_EXEC_FW         = 0x23,
    SP_CMD_EXEC_FW_RESP    = 0x24,
    SP_CMD_EXIT_BL         = 0x25,
    SP_CMD_EXIT_BL_RESP    = 0x26,
    SP_CMD_CRC32_CHECK     = 0x27,
    SP_CMD_CRC32_RESP      = 0x28,
    SP_CMD_FW_UPDATE_REQ   = 0x29,
    SP_CMD_FW_UPDATE_RESP  = 0x2A,
    SP_CMD_FW_BUSY         = 0xFA,
    SP_CMD_NAK             = 0xFF,
} SP_Command_t;

/*------------------变量类型 ID------------------*/
typedef enum _SP_VarType
{
    SP_TYPE_UINT8  = 0x00,
    SP_TYPE_UINT16 = 0x01,
    SP_TYPE_UINT32 = 0x02,
    SP_TYPE_UINT64 = 0x03,
    SP_TYPE_INT8   = 0x04,
    SP_TYPE_INT16  = 0x05,
    SP_TYPE_INT32  = 0x06,
    SP_TYPE_INT64  = 0x07,
    SP_TYPE_FLOAT  = 0x08,
    SP_TYPE_DOUBLE = 0x09,
    SP_TYPE_STRING = 0x0B,
    SP_TYPE_LOGT   = 0x0C,
} SP_VarType_t;

/*------------------NAK 原因码------------------*/
typedef enum _SP_NAKReason
{
    SP_NAK_UNSUPPORTED_CMD = 0x00,
    SP_NAK_INVALID_LEN     = 0x01,
    SP_NAK_INVALID_INDEX   = 0x02,
    SP_NAK_READONLY        = 0x03,
    SP_NAK_OUT_OF_RANGE    = 0x04,
    SP_NAK_MODE_DENIED     = 0x05,
    SP_NAK_FLASH_FAIL      = 0x06,
    SP_NAK_BUSY            = 0x07,
    SP_NAK_BUSY_BACKOFF    = 0x08,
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
    SP_OK       =  0,
    SP_VALID    =  1,
    SP_INPROG   =  2,
    SP_IDLE     =  3,
    SP_ERR_CRC  = -1,
    SP_ERR_STOP = -2,
    SP_ERR_OVF  = -3,
} SP_Result_t;

/*------------------前向声明------------------*/
struct SP_Context;

/*------------------回调函数类型------------------*/
typedef uint8_t(*SP_VarReadFn_t)(const struct SP_Context* ctx, const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len);
typedef uint8_t(*SP_VarWriteFn_t)(struct SP_Context* ctx, void* addr, uint8_t type, const uint8_t* data, uint16_t len);
typedef void (*SP_CmdHandler_t)(struct SP_Context* ctx);

/*------------------变量映射条目------------------*/
typedef struct
{
    uint8_t        type;       /* SP_VarType_t */
    uint8_t        permission; /* 0=只读, 1=读写 */
    void*          addr;       /* 变量地址(NULL表示需自定义读写函数) */
    SP_VarReadFn_t read_fn;    /* 自定义读函数(NULL则直接读取addr) */
    SP_VarWriteFn_t write_fn;  /* 自定义写函数(NULL则直接写入addr) */
} SP_VarMapEntry_t;

/*------------------命令映射条目------------------*/
typedef struct
{
    uint8_t          cmd;      /* 命令码 */
    SP_CmdHandler_t  handler;  /* 命令处理函数 */
} SP_CmdEntry_t;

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
    uint32_t last_rx_byte_time_ms; /* 最后一次收到字节的时间 */

    /* 重复帧检测 (4槽环形缓冲) */
    struct
    {
        uint8_t from;           /* 发送者地址 */
        uint8_t seqid;          /* 序列号 */
        uint8_t cmd;            /* 命令字 */
    } dup_detect[SP_DUP_DETECT_SLOTS];
    uint8_t dup_index;          /* 当前写入槽位 */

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
    struct
    {
        uint16_t period_ms;     /* 发送周期(0=全速, 0xFFFE=查询, 0xFFFF=停止) */
        uint8_t  var_indices[SP_MAX_STREAM_VARS]; /* 上报变量索引 */
        uint8_t  var_count;     /* 变量个数 */
        uint32_t next_send_time_ms; /* 下次发送时间 */
        uint8_t  seqid;         /* 数据流 SeqID */
        uint8_t  active;        /* 是否激活 */
        uint8_t  target_addr;   /* 目标地址 */
    } stream;

    /* 通信看门狗 */
    uint16_t watchdog_timeout_ms;   /* 超时值(ms), 0=关闭 */
    uint32_t last_valid_frame_time_ms; /* 最后一次收到有效帧时间 */
    uint32_t boot_time_ms;              /* 启动时间 */
    uint8_t  watchdog_triggered;        /* 已触发标志 */

    /* 事件通知配置 */
    uint8_t  event_enabled;     /* 事件通知开关 */
    uint8_t  event_source_mask; /* 来源掩码(bit0=模式,bit1=检测,bit2=警告,bit3=错误) */
    uint8_t  event_sn;          /* 事件序列号(0-255,自增) */

    /* 检测进度 */
    uint8_t  detection_progress;    /* 检测进度 0-100% */
    uint16_t detection_elapsed_ms;  /* 检测已用时间(ms) */

    /* 长数据写入状态 */
    uint16_t long_write_total_len;    /* 总长度 */
    uint16_t long_write_received;     /* 已接收长度 */
    uint8_t  long_write_total_frags;  /* 总分片数 */
    uint8_t  long_write_last_frag;    /* 上一片序号 */
    uint8_t  long_write_var_idx;      /* 目标变量索引 */

    /* 响应缓存 (重复帧重放用, §7.2) */
    uint8_t  last_resp_buf[SP_FRAME_OVERHEAD + SP_MAX_DATA_LEN]; /* 缓存的上次响应帧 */
    uint16_t last_resp_len;     /* 缓存帧长度 */
    uint8_t  last_resp_valid;   /* 缓存是否有效 */

    /* 注册表 */
    const SP_VarMapEntry_t* var_map;   /* 变量映射表 */
    uint8_t                 var_count; /* 变量个数 */
    SP_CmdHandler_t         cmd_handlers[256]; /* 命令调度表 */
} SP_Context_t;

/*------------------API------------------*/

/// @brief 初始化协议上下文
void SP_Init(SP_Context_t* ctx, uint8_t device_addr, lwrb_t* rx_buf, lwrb_t* tx_buf);

/// @brief 注册变量映射表
void SP_RegisterVarMap(SP_Context_t* ctx, const SP_VarMapEntry_t* map, uint8_t count);

/// @brief 批量注册命令处理表
void SP_RegisterCmdTable(SP_Context_t* ctx, const SP_CmdEntry_t* table, uint8_t count);

/* 帧处理 */
SP_Result_t SP_ProcessByte(SP_Context_t* ctx, uint8_t data);
void        SP_Process(SP_Context_t* ctx);
uint8_t     SP_SendFrame(SP_Context_t* ctx, uint8_t to, uint8_t cmd, uint8_t seqid, const uint8_t* data, uint8_t len);
void        SP_SendNak(SP_Context_t* ctx, uint8_t reason);

/* 变量访问 (通过注册的映射表) */
uint8_t SP_ReadVariable(const SP_Context_t* ctx, uint8_t idx, uint8_t* out, uint16_t* out_len);
uint8_t SP_WriteVariable(SP_Context_t* ctx, uint8_t idx, const uint8_t* data, uint16_t len);

/* 状态标志 */
uint8_t SP_GetStatusFlags(SP_Context_t* ctx);

/* 运行时 (主循环中调用) */
void SP_StreamProcess(SP_Context_t* ctx);
void SP_WatchdogCheck(SP_Context_t* ctx);

/* 事件通知 */
void SP_EventNotify(SP_Context_t* ctx, uint8_t event_code, const uint8_t* event_data, uint8_t event_len);

/* 公共访问器 */
void SP_SetDeviceAddr(SP_Context_t* ctx, uint8_t addr);

#endif /* __SERIAL_PROTOCOL_H */
