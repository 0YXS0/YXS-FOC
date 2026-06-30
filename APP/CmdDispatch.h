#ifndef __CMD_DISPATCH_H
#define __CMD_DISPATCH_H

#include <stdint.h>

/*------------------前向声明------------------*/
typedef struct CmdContext CmdContext_t;

/*------------------统一命令处理器类型------------------*/
typedef void (*CmdHandler_t)(CmdContext_t* ctx);

/*------------------命令条目------------------*/
typedef struct
{
    uint8_t       cmd;
    CmdHandler_t  handler;
} CmdEntry_t;

/*------------------命令上下文------------------*/
typedef struct CmdContext
{
    const CmdEntry_t* table;
    uint8_t            count;
    void*              data;   // 协议上下文指针（SP_Context_t* / CAN_Context_t*）
} CmdContext_t;

/*------------------初始化与分派------------------*/
void         CmdContextInit(CmdContext_t* ctx, const CmdEntry_t* table, uint8_t count);
CmdEntry_t*  CmdDispatch_Find(CmdContext_t* ctx, uint8_t cmd);

#endif
