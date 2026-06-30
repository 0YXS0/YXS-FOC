#include "CmdDispatch.h"

#define NULL ((void*)0)

/// @brief 初始化命令上下文
void CmdContextInit(CmdContext_t* ctx, const CmdEntry_t* table, uint8_t count)
{
    ctx->table = table;
    ctx->count = count;
    ctx->data  = NULL;
}

/// @brief 二分查找命令条目
/// @param ctx 命令上下文
/// @param cmd 目标命令码
/// @return 匹配条目指针，未找到返回 NULL
CmdEntry_t* CmdDispatch_Find(CmdContext_t* ctx, uint8_t cmd)
{
    uint8_t lo = 0, hi = ctx->count;
    while(lo < hi)
    {
        uint8_t mid = (lo + hi) >> 1;
        if(ctx->table[mid].cmd < cmd)
            lo = mid + 1;
        else
            hi = mid;
    }
    if(lo < ctx->count && ctx->table[lo].cmd == cmd)
        return (CmdEntry_t*)&ctx->table[lo];
    return NULL;
}
