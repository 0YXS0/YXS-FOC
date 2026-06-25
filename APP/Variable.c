#include "Variable.h"
#include "string.h"

/// @brief 获取变量类型对应的字节数
/// @param type 变量类型
/// @return 固定字节数；变长类型 (Array/String) 返回 0
uint8_t VarTypeSize(uint8_t type)
{
    switch(type)
    {
    case VAR_TYPE_UINT8:  case VAR_TYPE_INT8:  return 1;
    case VAR_TYPE_UINT16: case VAR_TYPE_INT16: return 2;
    case VAR_TYPE_UINT32: case VAR_TYPE_INT32: case VAR_TYPE_FLOAT: return 4;
    case VAR_TYPE_UINT64: case VAR_TYPE_INT64: case VAR_TYPE_DOUBLE: return 8;
    default: return 0;
    }
}

/// @brief 默认读取: memcpy 直接拷贝
static uint8_t var_read_default(const void* addr, uint8_t type, uint8_t* out, uint16_t* out_len)
{
    uint8_t size = VarTypeSize(type);
    if(size == 0) return VAR_ERR_INVALID_LEN;
    memcpy(out, addr, size);
    *out_len = size;
    return 0;
}

/// @brief 默认写入: memcpy 直接拷贝
static uint8_t var_write_default(void* addr, uint8_t type, const uint8_t* data, uint16_t len)
{
    uint8_t size = VarTypeSize(type);
    if(size == 0 || len < size) return VAR_ERR_INVALID_LEN;
    memcpy(addr, data, size);
    return 0;
}

/// @brief 通过映射表读取变量
/// @param ctx 变量上下文
/// @param idx 变量索引
/// @param[out] out 输出缓冲区
/// @param[out] out_len 实际写入字节数
/// @return 0=成功 非0=错误码
uint8_t VarRead(const VarContext_t* ctx, uint8_t idx, uint8_t* out, uint16_t* out_len)
{
    if(!ctx->var_map || idx >= ctx->var_count) return VAR_ERR_INVALID_LEN;
    const VarInfo_t* info = &ctx->var_map[idx];

    /* 检查无效条目 */
    if(info->type == 0 && info->permission == 0 && info->offset == 0 && !info->read_fn)
        return VAR_ERR_INVALID_LEN;

    const void* addr = !info->read_fn ? (const uint8_t*)ctx->var_base + info->offset : NULL;
    VarReadFn_t fn = info->read_fn ? info->read_fn : var_read_default;
    return fn(addr, info->type, out, out_len);
}

/// @brief 通过映射表写入变量
/// @param ctx 变量上下文
/// @param idx 变量索引
/// @param data 待写入数据
/// @param len 数据长度
/// @return 0=成功 非0=错误码
uint8_t VarWrite(const VarContext_t* ctx, uint8_t idx, const uint8_t* data, uint16_t len)
{
    if(!ctx->var_map || idx >= ctx->var_count) return VAR_ERR_INVALID_INDEX;
    const VarInfo_t* info = &ctx->var_map[idx];
    if(info->permission == VAR_PERM_READ_ONLY) return VAR_ERR_READONLY;

    /* 检查无效条目 */
    if(info->type == 0 && info->permission == 0 && info->offset == 0 && !info->write_fn)
        return VAR_ERR_INVALID_INDEX;

    void* addr = !info->write_fn ? (uint8_t*)ctx->var_base + info->offset : NULL;
    VarWriteFn_t fn = info->write_fn ? info->write_fn : var_write_default;
    return fn(addr, info->type, data, len);
}

/// @brief 初始化变量上下文
/// @param ctx 变量上下文指针
/// @param map 变量映射表
/// @param count 映射表条目数
/// @param base 变量基址
void VarContextInit(VarContext_t* ctx, const VarInfo_t* map, uint8_t count, void* base)
{
    ctx->var_map  = map;
    ctx->var_count = count;
    ctx->var_base = base;
}
