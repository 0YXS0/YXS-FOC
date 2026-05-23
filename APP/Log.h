#ifndef __LOG_H
#define __LOG_H

#include <stdint.h>
#include "Printf.h"

/// @brief 日志等级
/// @note 0:无日志; 1:错误日志; 2:警告日志; 3:信息日志; 4:调试日志
#define __LOG_LEVEL 4
#define __LOG_PRINTF_ENABLE 1 // 默认允许日志打印

/// @brief 错误日志
#define Log_Error(log)
/// @brief 警告日志
#define Log_Warn(log)
/// @brief 信息日志
#define Log_Info(log)
/// @brief 调试日志
#define Log_Debug(log)
/// @brief 格式化输出日志, 但不保存到Flash, 可通过_Log_Printf_EnableFlag_标志启用或禁用打印 
#define Log_Printf(fmt, ...)

#if __LOG_LEVEL >= 4
#undef Log_Debug
/// @brief 调试日志
#define Log_Debug(log) do { _Log_Write(log); } while(0)
#endif

#if __LOG_LEVEL >= 3
#undef Log_Info
/// @brief 信息日志
#define Log_Info(log) do { _Log_Write(log); } while(0)
#endif

#if __LOG_LEVEL >= 2
#undef Log_Warn
/// @brief 警告日志
#define Log_Warn(log) do { _Log_Write(log); } while(0)
#endif

#if __LOG_LEVEL >= 1
#undef Log_Error
/// @brief 错误日志
#define Log_Error(log) do { _Log_Write(log); } while(0)
#endif

#if __LOG_PRINTF_ENABLE == 1
extern volatile uint8_t _Log_Printf_EnableFlag_;    // 允许日志打印标志
#undef Log_Printf
/// @brief 格式化输出日志字符串
#define Log_Printf(fmt, ...)   do { TinyPrintf(fmt, ##__VA_ARGS__); } while(0)
#endif

/// @brief 日志索引枚举
typedef enum _LogIndex
{
    LogIndex_Start, // 系统启动
    LogIndex_Error_EncoderRead, // 编码器读取错误
    LogIndex_Error_Unknown, // 未知错误

    /**********************************内置索引**********************************/
    _LogIndex_LogModuleInit,    // 日志模块初始化
    _LogIndex_Warn_BufferWillFull,  // 日志缓冲区即将满警告
    _LogIndex_None = 0xFF,  // 无效日志标志
}__attribute__((packed))  LogIndex;
_Static_assert(sizeof(LogIndex) == sizeof(uint8_t), "LogIndex size error");

#if __LOG_LEVEL > 0
void Log_Init(void);
void Log_Update(void);
void _Log_Write(const LogIndex log);
void Log_Read(uint8_t* buffer, uint8_t length);
#else
static inline void Log_Init(void) { }
static inline void Log_Update(void) { }
static inline void _Log_Write(const LogIndex log) { (void)log; }
#endif  // __LOG_LEVEL > 0

#endif  // __LOG_H
