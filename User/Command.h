#ifndef __COMMAND_H
#define __COMMAND_H

#include "SerialProtocol.h"
#include "CANProtocol.h"
#include "Variable.h"

/* 变量映射表与命令表（由 Command.c 定义） */
extern const VarInfo_t   var_map[];
extern const uint8_t     VAR_COUNT;
extern const CmdEntry_t sp_cmd_table[ ];
extern const uint8_t   SP_CMD_COUNT;
extern const CmdEntry_t can_cmd_table[ ];
extern const uint8_t   CAN_CMD_COUNT;

/* 应用层回调 */
uint8_t sp_get_status_flags(const SP_Context_t* ctx);
void Wdg_SafetyAction(void* param);
void CAN_WatchdogCheck(CAN_Context_t* ctx);

#endif /* __COMMAND_H */
