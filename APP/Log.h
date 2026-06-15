#ifndef __LOG_H
#define __LOG_H

#include <stdint.h>

/// @brief 编译期日志等级阈值（值越大输出越多）
/// @note 0:禁用全部; 1:仅错误; 2:含警告; 3:含信息; 4:含调试(全部)
#define __LOG_LEVEL 4
#define __LOG_PRINTF_ENABLE 1   // 启用日志打印函数
#define __LOG_ATOMIC_ENABLE 1   // 启用原子操作

/// @brief 日志等级枚举
typedef enum _LogLevel
{
    LogLevel_Error = 0, // 错误
    LogLevel_Warn,      // 警告
    LogLevel_Info,      // 信息
    LogLevel_Debug,     // 调试
} __attribute__((packed)) LogLevel_t;
_Static_assert(sizeof(LogLevel_t) == sizeof(uint8_t), "LogLevel size error");

/// @brief 日志参数类型枚举
typedef enum _LogParamType
{
    LogParamType_None = 0,  // 无参数
    LogParamType_Uint8,     // uint8_t
    LogParamType_Int8,      // int8_t
    LogParamType_Uint16,    // uint16_t
    LogParamType_Int16,     // int16_t
    LogParamType_Uint32,    // uint32_t
    LogParamType_Int32,     // int32_t
    LogParamType_Float,     // float
} __attribute__((packed)) LogParamType_t;
_Static_assert(sizeof(LogParamType_t) == sizeof(uint8_t), "LogParamType size error");

#define GET_PARAM_TYPE(param) _Generic((param), \
    uint8_t: LogParamType_Uint8,                \
    int8_t: LogParamType_Int8,                  \
    uint16_t: LogParamType_Uint16,              \
    int16_t: LogParamType_Int16,                \
    uint32_t: LogParamType_Uint32,              \
    int32_t: LogParamType_Int32,                \
    float: LogParamType_Float)

#if __LOG_LEVEL >= 4
/// @brief 调试日志
#define Log_Debug(logIndex) do { _Log_Write(logIndex, LogLevel_Debug, NULL, LogParamType_None); } while(0)
#define Log_DebugWithParam(logIndex, paramAddr) do { _Log_Write(logIndex, LogLevel_Debug, paramAddr, GET_PARAM_TYPE(*paramAddr)); } while(0)
#else
#define Log_Debug(logIndex) do { (void)logIndex; } while(0)
#define Log_DebugWithParam(logIndex, paramAddr) do { (void)logIndex; (void)paramAddr; } while(0)
#endif

#if __LOG_LEVEL >= 3
/// @brief 信息日志
#define Log_Info(logIndex) do { _Log_Write(logIndex, LogLevel_Info, NULL, LogParamType_None); } while(0)
#define Log_InfoWithParam(logIndex, paramAddr) do { _Log_Write(logIndex, LogLevel_Info, paramAddr, GET_PARAM_TYPE(*paramAddr)); } while(0)
#else 
#define Log_Info(logIndex) do { (void)logIndex; } while(0)
#define Log_InfoWithParam(logIndex, paramAddr) do { (void)logIndex; (void)paramAddr; } while(0)
#endif

#if __LOG_LEVEL >= 2
/// @brief 警告日志
#define Log_Warn(logIndex) do { _Log_Write(logIndex, LogLevel_Warn, NULL, LogParamType_None); } while(0)
#define Log_WarnWithParam(logIndex, paramAddr) do { _Log_Write(logIndex, LogLevel_Warn, paramAddr, GET_PARAM_TYPE(*paramAddr)); } while(0)
#else
#define Log_Warn(logIndex) do { (void)logIndex; } while(0)
#define Log_WarnWithParam(logIndex, paramAddr) do { (void)logIndex; (void)paramAddr; } while(0)
#endif

#if __LOG_LEVEL >= 1
/// @brief 错误日志
#define Log_Error(logIndex) do { _Log_Write(logIndex, LogLevel_Error, NULL, LogParamType_None); } while(0)
#define Log_ErrorWithParam(logIndex, paramAddr) do { _Log_Write(logIndex, LogLevel_Error, paramAddr, GET_PARAM_TYPE(*paramAddr)); } while(0)
#else
#define Log_Error(logIndex) do { (void)logIndex; } while(0)
#define Log_ErrorWithParam(logIndex, paramAddr) do { (void)logIndex; (void)paramAddr; } while(0)
#endif

#if __LOG_PRINTF_ENABLE == 1
/// @brief 格式化输出日志字符串
#define Log_Printf(fmt, ...)   do { void TinyPrintf(const char* , ...); TinyPrintf(fmt, ##__VA_ARGS__); } while(0)
#else
#define Log_Printf(fmt, ...) do { (void)fmt; } while(0)
#endif

/// @brief 日志索引枚举
typedef enum _LogIndex
{
    LogIndex_Start = 1, // 系统启动
    LogIndex_Error_EncoderRead, // 编码器读取错误
    LogIndex_Error_Unknown, // 未知错误
    // 电阻检测
    LogIndex_DetRes_Start,
    LogIndex_DetRes_Success,
    LogIndex_DetRes_Interrupted,
    LogIndex_DetRes_OverVoltage,
    LogIndex_DetRes_LargeCurrent,
    LogIndex_DetRes_Unknown,
    // 电感检测
    LogIndex_DetInd_Start,
    LogIndex_DetInd_Success,
    LogIndex_DetInd_Interrupted,
    LogIndex_DetInd_Unknown,
    // 编码器校准
    LogIndex_EncCal_Start,
    LogIndex_EncCal_Success,
    LogIndex_EncCal_Interrupted,
    LogIndex_EncCal_EncoderError,
    LogIndex_EncCal_PolePairsError,
    LogIndex_EncCal_Unknown,
    // 抗齿槽校准
    LogIndex_AntiCogCal_Start,
    LogIndex_AntiCogCal_Success,
    LogIndex_AntiCogCal_Interrupted,
    LogIndex_AntiCogCal_Overtime,
    LogIndex_AntiCogCal_Unknown,
    // 错误 (每类独立索引)
    LogIndex_Err_EncoderRead,
    LogIndex_Err_PowerLowVoltage,
    LogIndex_Err_PowerHighVoltage,
    LogIndex_Err_PolePairs,
    LogIndex_Err_Resistance,
    LogIndex_Err_Inductance,
    LogIndex_Err_EncoderOffset,
    LogIndex_Err_Direction,
    LogIndex_Err_OverCurrent,
    LogIndex_Err_TemperatureHigh,
    // 警告 (每类独立索引)
    LogIndex_Warn_PowerLowVoltage,
    LogIndex_Warn_TemperatureHigh,
    LogIndex_Warn_OverCurrent,
    LogIndex_Warn_PowerHighVoltage, // 高压警告
    LogIndex_Warn_PhaseImbalance,   // 相电流不平衡警告
    LogIndex_Wdg_Timeout,   // 通信看门狗超时

    LogIndex_Info_EncoderRecovered,  // 编码器自动恢复

    /**********************************内置索引**********************************/
    _LogIndex_None = 0xFF,  // 无效日志标志
}__attribute__((packed))  LogIndex;
_Static_assert(sizeof(LogIndex) == sizeof(uint8_t), "LogIndex size error");
typedef LogIndex LogIndex_t;

#if __LOG_LEVEL > 0
void Log_Init(void);
uint8_t Log_Flush(uint8_t IsForcedFlush);
void _Log_Write(LogIndex_t logIndex, LogLevel_t level, const void* paramAddr, LogParamType_t paramType);
uint8_t Log_Read(uint16_t* buffer, uint8_t maxLen);
#else
static inline void Log_Init(void) { }
static inline uint8_t Log_Flush(uint8_t IsForcedFlush) { (void)IsForcedFlush; return 0; }
static inline void _Log_Write(LogIndex_t logIndex, LogLevel_t level, const void* paramAddr, LogParamType_t paramType) { (void)logIndex; (void)level; (void)paramAddr; (void)paramType; }
static inline uint8_t Log_Read(uint16_t* buffer, uint8_t maxLen) { (void)buffer; (void)maxLen; return 0; }
#endif  // __LOG_LEVEL > 0

/******************************************************************************
 * 日志模块使用建议与注意事项
 ******************************************************************************
 *
 * 一、基本用法
 * ────────────
 * 1. 系统启动时调用 Log_Init() 初始化模块，该函数会扫描 Flash 定位写入位置。
 * 2. 在需要记录事件的位置使用宏写入日志：
 *    - Log_Debug(logIndex) / Log_DebugWithParam(logIndex, paramAddr)
 *    - Log_Info(logIndex)  / Log_InfoWithParam(logIndex, paramAddr)
 *    - Log_Warn(logIndex)  / Log_WarnWithParam(logIndex, paramAddr)
 *    - Log_Error(logIndex) / Log_ErrorWithParam(logIndex, paramAddr)
 * 3. 在主循环中周期性调用 Log_Flush(0) 将 RAM 缓冲区的日志持久化到 Flash。
 * 4. 需要导出日志时调用 Log_Read(buffer, maxLen) 从 Flash 读取。
 *
 * 二、调用上下文约束
 * ────────────────
 * - Log_Init()    : 仅限系统初始化阶段调用，不可重复调用。
 * - Log_Flush()   : 仅限主循环调用，不可在中断上下文中使用。
 * - Log_Read()    : 仅限主循环调用，不可在中断上下文中使用。
 * - _Log_Write()  : 内部函数，由日志宏间接调用，可在中断上下文中安全使用。
 * - Log_xxx() 宏  : 可在任意上下文（主循环 / ISR）中使用。
 *
 * 三、中断安全说明
 * ──────────────
 * - 日志宏（Log_Debug / Log_Info / Log_Warn / Log_Error 及 WithParam 变体）
 *   内部通过 CAS 原子操作竞争环形缓冲区写入位置，多生产者（主循环 + ISR）
 *   并发安全。缓冲区满时静默丢弃日志，不会阻塞调用者。
 * - Log_Flush 和 Log_Read 访问 pageIndex/pageOffset（非原子），且 Flash 操作
 *   不可重入，因此限制为主循环独占调用。
 *
 * 三-补、带参数日志的存储与解析
 * ──────────────────────────
 * - 带参数日志在 RAM 缓冲区和 Flash 中均以连续的 2 字节槽位存储：
 *   槽位 0: 日志头（Log_t），paramType 字段指示后续参数槽位数量
 *   槽位 1..N: 参数数据，每个槽位 2 字节
 *   · Uint8/Int8/Uint16/Int16: 1 个参数槽位（共 2 槽位，4 字节）
 *   · Uint32/Int32/Float: 2 个参数槽位（共 3 槽位，6 字节）
 * - Log_Flush 按槽位顺序写入 Flash，不区分头部与参数数据。
 * - Log_Read 按槽位顺序读取 Flash，同样不区分头部与参数。
 * - 日志解析由读取者负责：根据每条日志头的 paramType 判断后续是否跟随
 *   参数槽位及其数量。模块自身只负责原始数据的存取。
 *
 * 四、Log_Flush 刷新策略
 * ────────────────────
 * - Log_Flush(0) : 非强制模式，仅当缓冲区占用超过 2/3 时才写入 Flash。
 * - Log_Flush(1) : 强制模式，只要有日志就立即写入。
 * - 返回值 : 实际成功写入 Flash 的槽位数。返回 0 表示无数据、未达阈值或写入失败。
 * - 建议在主循环中每次迭代调用 Log_Flush(0)，低负载时减少 Flash 磨损，
 *   高负载时自动批量落盘。
 *
 * 五、Log_Read 注意事项
 * ───────────────────
 * - Log_Read 只读取已写入 Flash 的日志，不包含 RAM 缓冲区中尚未 Flush 的数据。
 *   如需获取最新日志，先调用 Log_Flush(1) 强制刷新，再调用 Log_Read。
 * - 读取顺序：buffer[0] 为最新日志，buffer[count-1] 为最旧日志。
 * - 返回值表示实际读取的槽位数，可能小于 maxLen（数据已读完）。
 *
 * 六、LogIndex 枚举扩展指南
 * ───────────────────────
 * - 在 "内置索引" 分隔注释之前添加新的日志索引。
 * - 插入新索引会改变后续枚举值，影响 Flash 中已存储日志的解析。
 *   建议：新索引追加在"内置索引"分隔注释之前（即 _LogIndex_None 之前）。
 * - _LogIndex_None (0xFF) 为无效日志标记，用于初始化 RAM 缓冲区。
 *
 * 七、配置宏说明
 * ────────────
 * - __LOG_LEVEL        : 编译期日志等级阈值。设置为 0 可完全移除日志代码。
 * - __LOG_PRINTF_ENABLE: 启用 Log_Printf 宏（依赖 TinyPrintf）。
 * - __LOG_ATOMIC_ENABLE: 启用原子操作。若确定日志仅在主循环中写入可关闭以
 *                        节省代码空间，但关闭后 ISR 中写入不再安全。
 *
 * 八、存储布局
 * ───────────
 * - Flash 区域 : LOG_FLASH_START_ADDR 起 2 页（LOG_FLASH_PAGE_NUM × 2KB）。
 * - 每个槽位  : 2 字节（Log_t）。
 * - 无参数日志: 1 个槽位（2 字节）。
 * - 带参数日志: 头部 1 槽位 + 参数 1~2 槽位，共 4 或 6 字节。
 * - RAM 缓冲区 : LOG_BUFFER_SIZE 个槽位（默认 32，共 64 字节）。
 * - 日志以环形方式写入 Flash 页，写满当前页后擦除最旧页继续写入。
 * - 索引以 uint8_t 自然增长（0~255 回绕），访问缓冲区时取模，避免空/满歧义。
 *
 * 九、常见问题
 * ───────────
 * Q: 为什么 Log_Read 读不到最新日志？
 * A: Log_Read 只读 Flash。先调用 Log_Flush(1) 将缓冲区日志落盘再读取。
 *
 * Q: 缓冲区满时日志会怎样？
 * A: 静默丢弃。系统会在下次 Flush 时释放缓冲区空间。
 *
 * Q: 如何在 ISR 中记录日志？
 * A: 直接使用 Log_Error / Log_Warn 等宏即可，CAS 保证并发安全。
 *    注意：不要在 ISR 中调用 Log_Flush 或 Log_Read。
 *
 * Q: 断电后日志还在吗？
 * A: 已 Flush 到 Flash 的日志持久保留。RAM 缓冲区中的数据会丢失。
 *
 * Q: Log_Read 读出的数据如何区分日志头和参数？
 * A: 每条 2 字节槽位都可能为日志头或参数数据。从最新槽位向前解析：
 *    读取一个槽位作为 Log_t，根据其 paramType 确定后续参数槽位数
 *    （None=0, Uint8/Int8/Uint16/Int16=1, Uint32/Int32/Float=2），
 *    跳过参数槽位后继续读取下一条日志头。见"三-补"节。
 *
 ******************************************************************************/

#endif  // __LOG_H
