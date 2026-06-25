#ifndef __VARIABLE_H
#define __VARIABLE_H

#include <stdint.h>

/// @brief 变量类型枚举
typedef enum
{
    VAR_TYPE_UINT8 = 0x01,
    VAR_TYPE_UINT16 = 0x02,
    VAR_TYPE_UINT32 = 0x03,
    VAR_TYPE_UINT64 = 0x04,
    VAR_TYPE_INT8 = 0x05,
    VAR_TYPE_INT16 = 0x06,
    VAR_TYPE_INT32 = 0x07,
    VAR_TYPE_INT64 = 0x08,
    VAR_TYPE_FLOAT = 0x09,
    VAR_TYPE_DOUBLE = 0x0A,
    VAR_TYPE_ARRAY = 0x0B,
    VAR_TYPE_STRING = 0x0C,
} VarType_t;

/// @brief 变量权限枚举
typedef enum _VarPerm
{
    VAR_PERM_READ_ONLY = 0,
    VAR_PERM_READ_WRITE = 1,
} VarPerm_t;

// @brief 变量错误码枚举
typedef enum _VarErr
{
    VAR_ERR_NONE = 0,
    VAR_ERR_INVALID_LEN = 1,
    VAR_ERR_INVALID_INDEX = 2,
    VAR_ERR_READONLY = 3,
} VarErr_t;

// @brief 变量读取回调函数类型
typedef uint8_t(*VarReadFn_t)(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len);

/// @brief 变量写入回调函数类型
typedef uint8_t(*VarWriteFn_t)(void* addr, uint8_t type, const uint8_t* data, uint16_t len);

// @brief 变量信息结构体
typedef struct
{
    VarType_t   type;
    VarPerm_t   permission;
    uint16_t    offset;     // 相对于 var_base 的字节偏移
    VarReadFn_t read_fn;    // NULL=默认 memcpy 读取
    VarWriteFn_t write_fn;  // NULL=默认 memcpy 写入
} VarInfo_t;

// @brief 变量上下文结构体
typedef struct _VarContext
{
    const VarInfo_t* var_map;
    uint8_t var_count;
    void* var_base;
} VarContext_t;

uint8_t VarTypeSize(uint8_t type);
void VarContextInit(VarContext_t* ctx, const VarInfo_t* map, uint8_t count, void* base);
uint8_t VarRead(const VarContext_t* ctx, uint8_t idx, uint8_t* out, uint16_t* out_len);
uint8_t VarWrite(const VarContext_t* ctx, uint8_t idx, const uint8_t* data, uint16_t len);

#endif /* __VARIABLE_H */
