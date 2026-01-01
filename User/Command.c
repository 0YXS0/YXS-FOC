#include "Command.h"
#include "stdlib.h"
#include "stdarg.h"
#include "string.h"
#include "main.h"
#include "Printf.h"
#include "Time.h"
#include "motor.h"
#include "Encoder.h"
#include "CAN.h"
#include "Log.h"
#include "lwshell/lwshell.h"
#include "Flash.h"

#define CMD_SUCCESS     0
#define CMD_FAIL        -1

extern MotorInfo motor;     // 电机信息
extern EncoderInfo Encoder; // 编码器信息
extern uint8_t PrintfDebugInfoFlag;     // 打印调试信息标志位

typedef enum _VarType_t
{
    VarType_Uint8 = 0,
    VarType_Int8,
    VarType_Uint16,
    VarType_Int16,
    VarType_Uint32,
    VarType_Int32,
    VarType_Float,
    VarType_String,
    VarType_MotorMode,
}VarType_t;

typedef enum _VarPermission_t
{
    ReadOnly = 0,
    ReadWrite,
}VarPermission_t;

typedef const char* (*GetStrFunc_t)(int32_t);
typedef struct __VarInfo_t
{
    const char* name;   // 变量名称
    uint8_t nameLen;    // 变量名称长度
    uint8_t isMember;   // 是否为结构体成员变量
    void* addr;         // 变量地址
    VarType_t type;     // 变量类型
    VarPermission_t permission;   // 变量权限
    const char* desc;   // 变量描述
    GetStrFunc_t GetStrFunc;    // 获取变量值描述字符串的函数指针
}VarInfo_t;

#define GET_VAR_TYPE(var)  _Generic((var),  \
    uint8_t: VarType_Uint8,     \
    int8_t: VarType_Int8,       \
    uint16_t: VarType_Uint16,   \
    int16_t: VarType_Int16,     \
    uint32_t: VarType_Uint32,   \
    int32_t: VarType_Int32,     \
    float: VarType_Float,       \
    char*: VarType_String       \
)
#define GET_VARADDR_OFFSET(type, member)  ((void*)&(((type*)0)->member)) // 获取结构体成员地址偏移
#define VARINFO_REGISTER(type, member, permission, desc)    \
    { #member, (sizeof(#member) - 1), 1, GET_VARADDR_OFFSET(type, member), GET_VAR_TYPE(((type*)0)->member), permission, desc, NULL }
#define VARINFO_REGISTER_G(var, permission, desc)  \
    { #var, (sizeof(#var) - 1), 0, (&var), GET_VAR_TYPE(var), permission, desc, NULL }
#define VARINFO_REGISTER_EX(type, member, permission, desc, getStrFunc) \
    { #member, (sizeof(#member) - 1), 1, GET_VARADDR_OFFSET(type, member), GET_VAR_TYPE(((type*)0)->member), permission, desc, (GetStrFunc_t)getStrFunc }

static const char* GetMotorModeStr(MotorMode mode);
static const char* GetWarningStr(WarningType type);
static const char* GetErrorStr(ErrorType type);
/// @brief 变量信息表
static const VarInfo_t VarInfoTable[ ] = {
    [0] = VARINFO_REGISTER(MotorInfo, MotorID, ReadWrite, "电机ID"),
    [1] = VARINFO_REGISTER(MotorInfo, PolePairs, ReadOnly, "电机极对数"),
    [2] = VARINFO_REGISTER(MotorInfo, Direction, ReadOnly, "电机转向"),
    [3] = VARINFO_REGISTER(MotorInfo, ReductionRatio, ReadWrite, "减速器减速比(负数表示会反向)"),
    [4] = VARINFO_REGISTER_EX(MotorInfo, CurMode, ReadOnly, "当前模式", GetMotorModeStr),
    [5] = VARINFO_REGISTER_EX(MotorInfo, NextMode, ReadWrite, "下一个模式(0:空模式 1:检测电机电阻 2:检测电机电感 3:检测编码器 4:抗齿槽力矩校准 5:电流控制 6:速度控制 7:角度控制 8:开环VF控制 9:开环IF控制)", GetMotorModeStr),
    [6] = VARINFO_REGISTER(MotorInfo, MAXPulse, ReadOnly, "PWM定时器最大计数值"),
    [7] = VARINFO_REGISTER(MotorInfo, Resistance, ReadOnly, "电机电阻"),
    [8] = VARINFO_REGISTER(MotorInfo, Inductance, ReadOnly, "电机电感"),
    [9] = VARINFO_REGISTER(MotorInfo, MaxCurrent, ReadOnly, "最大电流"),
    [10] = VARINFO_REGISTER(MotorInfo, MaxSpeed, ReadOnly, "最大速度"),
    [11] = VARINFO_REGISTER(MotorInfo, Udc, ReadOnly, "母线电压"),
    [12] = VARINFO_REGISTER(MotorInfo, Temp, ReadOnly, "温度"),
    [13] = VARINFO_REGISTER(MotorInfo, Angle, ReadOnly, "电机电角度"),
    [14] = VARINFO_REGISTER(MotorInfo, OpenLoopTargetAngle_VF, ReadWrite, "VF控制目标角度"),
    [15] = VARINFO_REGISTER(MotorInfo, OpenLoopTargetAngle_IF, ReadWrite, "IF控制目标角度"),
    [16] = VARINFO_REGISTER(MotorInfo, TargetCurrent, ReadWrite, "目标电流"),
    [17] = VARINFO_REGISTER(MotorInfo, LimitCurrent, ReadWrite, "限制电流(用户设定的最大电流)"),
    [18] = VARINFO_REGISTER(MotorInfo, TargetSpeed, ReadWrite, "目标速度"),
    [19] = VARINFO_REGISTER(MotorInfo, AxisSpeed, ReadOnly, "减速器输出轴速度"),
    [20] = VARINFO_REGISTER(MotorInfo, AxisTargetSpeed, ReadWrite, "减速器输出轴目标速度"),
    [21] = VARINFO_REGISTER(MotorInfo, LimitSpeed, ReadWrite, "限制速度(用户设定的最大速度)"),
    [22] = VARINFO_REGISTER(MotorInfo, AxisLimitSpeed, ReadWrite, "减速器输出轴限制速度"),
    [23] = VARINFO_REGISTER(MotorInfo, TargetAngle, ReadWrite, "目标角度"),
    [24] = VARINFO_REGISTER(MotorInfo, AxisAngle, ReadOnly, "减速器输出轴单圈绝对角度"),
    [25] = VARINFO_REGISTER(MotorInfo, AxisAccAngle, ReadOnly, "减速器输出轴累积角度"),
    [26] = VARINFO_REGISTER(MotorInfo, AxisTargetAngle, ReadWrite, "减速器输出轴目标角度"),
    [27] = VARINFO_REGISTER(MotorInfo, IsOpenAntiCoggingFlag, ReadWrite, "是否开启抗齿槽力矩"),
    [28] = VARINFO_REGISTER(MotorInfo, AnticoggingCalibratedFlag, ReadOnly, "抗齿槽力矩已校准标志"),
    [29] = VARINFO_REGISTER(MotorInfo, HeartbeatFlag, ReadWrite, "心跳是否开启标志"),
    [30] = VARINFO_REGISTER(MotorInfo, HeartbeatCycle, ReadWrite, "心跳周期(单位:ms)"),
    [31] = VARINFO_REGISTER_EX(MotorInfo, WarningInfo, ReadOnly, "警告信息", GetWarningStr),
    [32] = VARINFO_REGISTER_EX(MotorInfo, ErrorInfo, ReadOnly, "错误信息", GetErrorStr),
    [33] = VARINFO_REGISTER(MotorInfo, Ia, ReadOnly, "U相电流"),
    [34] = VARINFO_REGISTER(MotorInfo, Ib, ReadOnly, "V相电流"),
    [35] = VARINFO_REGISTER(MotorInfo, Ic, ReadOnly, "W相电流"),
    [36] = VARINFO_REGISTER(MotorInfo, Ialpha, ReadOnly, "alpha轴电流"),
    [37] = VARINFO_REGISTER(MotorInfo, Ibeta, ReadOnly, "beta轴电流"),
    [38] = VARINFO_REGISTER(MotorInfo, Id, ReadOnly, "d轴电流"),
    [39] = VARINFO_REGISTER(MotorInfo, Iq, ReadOnly, "q轴电流"),
    [40] = VARINFO_REGISTER(MotorInfo, Ualpha, ReadOnly, "alpha轴电压"),
    [41] = VARINFO_REGISTER(MotorInfo, Ubeta, ReadOnly, "beta轴电压"),
    [42] = VARINFO_REGISTER(MotorInfo, Uq, ReadOnly, "q轴电压"),
    [43] = VARINFO_REGISTER(MotorInfo, Ud, ReadOnly, "d轴电压"),
    [44] = VARINFO_REGISTER(MotorInfo, Ua, ReadOnly, "U相电压"),
    [45] = VARINFO_REGISTER(MotorInfo, Ub, ReadOnly, "V相电压"),
    [46] = VARINFO_REGISTER(MotorInfo, Uc, ReadOnly, "W相电压"),
    [47] = VARINFO_REGISTER(MotorInfo, PulseA, ReadOnly, "U相PWM占空比"),
    [48] = VARINFO_REGISTER(MotorInfo, PulseB, ReadOnly, "V相PWM占空比"),
    [49] = VARINFO_REGISTER(MotorInfo, PulseC, ReadOnly, "W相PWM占空比"),
    [50] = VARINFO_REGISTER(MotorInfo, PIDInfoIQ.Kp, ReadWrite, "q轴电流环Kp"),
    [51] = VARINFO_REGISTER(MotorInfo, PIDInfoIQ.Ki, ReadWrite, "q轴电流环Ki"),
    [52] = VARINFO_REGISTER(MotorInfo, PIDInfoIQ.Kd, ReadWrite, "q轴电流环Kd"),
    [53] = VARINFO_REGISTER(MotorInfo, PIDInfoID.Kp, ReadWrite, "d轴电流环Kp"),
    [54] = VARINFO_REGISTER(MotorInfo, PIDInfoID.Ki, ReadWrite, "d轴电流环Ki"),
    [55] = VARINFO_REGISTER(MotorInfo, PIDInfoID.Kd, ReadWrite, "d轴电流环Kd"),
    [56] = VARINFO_REGISTER(MotorInfo, PIDInfoSpeed.Kp, ReadWrite, "速度环Kp"),
    [57] = VARINFO_REGISTER(MotorInfo, PIDInfoSpeed.Ki, ReadWrite, "速度环Ki"),
    [58] = VARINFO_REGISTER(MotorInfo, PIDInfoSpeed.Kd, ReadWrite, "速度环Kd"),
    [59] = VARINFO_REGISTER(MotorInfo, PIDInfoPosition.Kp, ReadWrite, "角度环Kp"),
    [60] = VARINFO_REGISTER(MotorInfo, PIDInfoPosition.Ki, ReadWrite, "角度环Ki"),
    [61] = VARINFO_REGISTER(MotorInfo, PIDInfoPosition.Kd, ReadWrite, "角度环Kd"),
    [62] = VARINFO_REGISTER_G(PrintfDebugInfoFlag, ReadWrite, "打印调试信息标志位(0:关闭 1:开启)"),
};

/// @brief 通过名称获取变量信息
/// @param motor 电机信息指针
/// @param name 变量名称
/// @return 变量信息
static inline VarInfo_t GetVarInfoByName(const MotorInfo* motor, const char* name)
{
    for(uint32_t i = 0; i < sizeof(VarInfoTable) / sizeof(VarInfo_t); i++)
    {
        if(strlen(name) == VarInfoTable[i].nameLen
            && strcmp(VarInfoTable[i].name, name) == 0)
        {
            VarInfo_t varInfo = VarInfoTable[i];
            // 设置变量地址
            if(varInfo.isMember)
                varInfo.addr = (void*)((uintptr_t)motor + (uintptr_t)(varInfo.addr));
            return varInfo;
        }
    }
    VarInfo_t nullVarInfo = { 0 };
    return nullVarInfo;
}

/// @brief 通过索引获取变量信息
/// @param motor 电机信息指针
/// @param index 变量索引
/// @return 变量信息
static inline VarInfo_t GetVarInfoByIndex(const MotorInfo* motor, uint32_t index)
{
    if(index < sizeof(VarInfoTable) / sizeof(VarInfo_t))
    {
        VarInfo_t varInfo = VarInfoTable[index];
        // 设置变量地址
        if(varInfo.isMember)
            varInfo.addr = (void*)((uintptr_t)motor + (uintptr_t)(varInfo.addr));
        return varInfo;
    }
    VarInfo_t nullVarInfo = { 0 };
    return nullVarInfo;
}

/// @brief can发送心跳帧
void canSendHeartbeatFrame(void)
{
    static can_trasnmit_message_struct m;
    m.tx_sfid = motor.MotorID << 5 | CanCommand_Hearbeat; // 标准帧ID
    m.tx_ff = CAN_FF_STANDARD;  // 标准帧
    m.tx_ft = CAN_FT_DATA;  // 数据帧
    m.tx_dlen = 7;  // 数据长度
    m.tx_data[0] = motor.CurMode;   // 当前模式
    switch(motor.CurMode)
    {
    case MM_CurrentControl:
        memcpy(m.tx_data + 1, &motor.Iq, 4);
        break;
    case MM_SpeedControl:
        memcpy(m.tx_data + 1, &motor.AxisSpeed, 4);
        break;
    case MM_PositionControl:
        memcpy(m.tx_data + 1, &motor.AxisAccAngle, 4);
        break;
    default:
        memset(m.tx_data + 1, 0x00, 4);
        break;
    }
    m.tx_data[5] = motor.WarningInfo;   // 警告信息
    m.tx_data[6] = motor.ErrorInfo; // 错误信息
    CanSend(CAN0, &m);
}

/// @brief 依据接收到的数据索引帧拼接数据并发送
/// @param msg 接收到的索引数据帧
static void canReturnDataConcatenation(can_receive_message_struct* msg)
{
    int count = 0;
    static can_trasnmit_message_struct m;
    for(uint8_t i = 0; i < msg->rx_dlen; i++)
    {
        switch(msg->rx_data[i])
        {
        case DataIndex_MotorID:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.MotorID;
            break;
        case DataIndex_CurMode:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.CurMode;
            break;
        case DataIndex_PolePairs:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.PolePairs;
            break;
        case DataIndex_Resistance:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Resistance, 4);
            count += 4;
            break;
        case DataIndex_Inductance:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Inductance, 4);
            count += 4;
            break;
        case DataIndex_Udc:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Udc, 4);
            count += 4;
            break;
        case DataIndex_Temp:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Temp, 4);
            count += 4;
            break;
        case DataIndex_Current:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.Iq, 4);
            count += 4;
            break;
        case DataIndex_TargetCurrent:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.TargetCurrent, 4);
            count += 4;
            break;
        case DataIndex_LimitCurrent:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.LimitCurrent, 4);
            count += 4;
            break;
        case DataIndex_Speed:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisSpeed, 4);
            count += 4;
            break;
        case DataIndex_TargetSpeed:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisTargetSpeed, 4);
            count += 4;
            break;
        case DataIndex_LimitSpeed:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisLimitSpeed, 4);
            count += 4;
            break;
        case DataIndex_Position:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisAccAngle, 4);
            count += 4;
            break;
        case DataIndex_TargetPosition:
            if(count > 4) goto end;
            memcpy(m.tx_data + count, &motor.AxisTargetAngle, 4);
            count += 4;
            break;
        case DataIndex_IsOpenAntiCoggingFlag:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.IsOpenAntiCoggingFlag;
            break;
        case DataIndex_AnticoggingCalibratedFlag:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.AnticoggingCalibratedFlag;
            break;
        case DataIndex_WarningInfo:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.WarningInfo;
            break;
        case DataIndex_ErrorInfo:
            if(count > 7) goto end;
            m.tx_data[count++] = motor.ErrorInfo;
            break;
        case DataIndex_HeartbeatCycle:
            if(count > 7) goto end;
            // m.tx_data[count++] = HeartbeatCycle;
            break;
        default:
            goto end;
        }
    }
end:
    m.tx_sfid = motor.MotorID << 5 | CanCommand_returnData; // 标准帧ID
    m.tx_ff = CAN_FF_STANDARD;  // 标准帧
    m.tx_ft = CAN_FT_DATA;  // 数据帧
    m.tx_dlen = count;  // 数据长度
    CanSend(CAN0, &m);
}

/// @brief can命令解析
/// @param msg 接收到的数据帧
void CanCommandAnalyze(can_receive_message_struct* msg)
{
    switch(msg->rx_sfid & 0x0000001F)
    {
    case CanCommand_setMotorMode:    // 设置电机模式
        motor.NextMode = (MotorMode)msg->rx_data[0];
        break;
    case CanCommand_setTargetPosition:   // 设置目标位置
        motor.AxisTargetAngle = *(float*)(msg->rx_data);
        break;
    case CanCommand_setTargetSpeed:  // 设置目标速度
        motor.AxisTargetSpeed = *(float*)(msg->rx_data);
        break;
    case CanCommand_setTargetCurrent:    // 设置目标电流(力矩)
        motor.TargetCurrent = *(float*)(msg->rx_data);
        break;
    case CanCommand_setLimitSpeedANDCurrent: // 设置速度和电流限制
        motor.AxisLimitSpeed = *(float*)(msg->rx_data);
        motor.LimitCurrent = *(float*)(msg->rx_data + 4);
        break;
    case CanCommand_SaveConfig:  // 保存配置
        // CmdUpdateSystemConfig(0, NULL);
        break;
    case CanCommand_setHeartbeat:   // 设置心跳周期
        // HeartbeatFlag = msg->rx_data[0];
        // HeartbeatCycle = msg->rx_data[1];
        break;
    case CanCommand_setAntiCogging: // 开启抗齿槽力矩补偿
        motor.IsOpenAntiCoggingFlag = msg->rx_data[0];
        break;
    case CanCommand_readData:   // 读取数据
        canReturnDataConcatenation(msg);
        break;
    case CanCommand_InterfaceModeSelect: // 选择板载4P接口的模式
        break;
    default:
        break;
    }
}

/// @brief 获取变量类型字符串
static const char* GetVarTypeStr(VarType_t type)
{
    switch(type)
    {
    case VarType_Uint8:
        return "uint8_t";
    case VarType_Int8:
        return "int8_t";
    case VarType_Uint16:
        return "uint16_t";
    case VarType_Int16:
        return "int16_t";
    case VarType_Uint32:
        return "uint32_t";
    case VarType_Int32:
        return "int32_t";
    case VarType_Float:
        return "float";
    case VarType_String:
        return "string";
    default:
        return "unknown";
    }
}

/// @brief 获取警告信息字符串
static const char* GetWarningStr(WarningType type)
{
    switch(type)
    {
    case Warning_Null:
        return "Null";
    case Warning_PowerLowVoltage:
        return "PowerLowVoltage";
    case Warning_TemperatureHigh:
        return "TemperatureHigh";
    }
    return "";
}

/// @brief 获取错误信息字符串
static const char* GetErrorStr(ErrorType type)
{
    switch(type)
    {
    case Error_Null:
        return "Null";
    case Error_EncoderReadError:
        return "EncoderReadError";
    case Error_PowerLowVoltage:
        return "PowerLowVoltage";
    case Error_PowerHighVoltage:
        return "PowerHighVoltage";
    case Error_PolePairsError:
        return "PolePairsError";
    case Error_ResistanceError:
        return "ResistanceError";
    case Error_InductanceError:
        return "InductanceError";
    case Error_DirectionError:
        return "DirectionError";
    case Error_MaxCurrentError:
        return "MaxCurrentError";
    case Error_TemperatureHigh:
        return "TemperatureHigh";
    case Error_Unknown:
    default:
        return "Unknown";
    }
}

/// @brief 获取电机模式字符串
static const char* GetMotorModeStr(MotorMode mode)
{
    switch(mode)
    {
    case MM_NULL:
        return "NULL";
    case MM_DetectingResistance:
        return "DetectingResistance";
    case MM_DetectingInductance:
        return "DetectingInductance";
    case MM_EncoderCalibration:
        return "EncoderCalibration";
    case MM_AnticoggingCalibration:
        return "AnticoggingCalibration";
    case MM_CurrentControl:
        return "CurrentControl";
    case MM_SpeedControl:
        return "SpeedControl";
    case MM_PositionControl:
        return "PositionControl";
    case MM_Error:
        return "Error";
    default:
        return "Unknown";
    }
}

/// @brief 获取固件版本命令
static int32_t CmdGetVer(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    Log_Printf("YXS-FOC Firmware Version: %s\n", "F1.0.0");
    return CMD_SUCCESS;
}

/// @brief 重启系统命令
static int32_t CmdReBoot(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    ClosePWM( );    // 关闭PWM
    __disable_irq( );   // 关闭中断
    NVIC_SystemReset( );    // 系统重启
    return CMD_SUCCESS;
}

/// @brief 更新Flash中的系统配置信息
static int32_t CmdUpdateSystemConfig(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    SystemConfigInfo info = {
        .MotorID = motor.MotorID,
        .PolePairs = motor.PolePairs,
        .Direction = motor.Direction,
        .Resistance = motor.Resistance,
        .Inductance = motor.Inductance,
        .MotorMode = motor.CurMode,
        .ReductionRatio = motor.ReductionRatio,
        .EncoderOffset = Encoder.OffsetCount,
        .MaxCurrent = motor.MaxCurrent,
        .MaxSpeed = motor.MaxSpeed,
        .SpeedKp = motor.PIDInfoSpeed.Kp,
        .SpeedKi = motor.PIDInfoSpeed.Ki,
        .PositionKp = motor.PIDInfoPosition.Kp,
        .PositionKi = motor.PIDInfoPosition.Ki,
        .AnticoggingCalibratedFlag = motor.AnticoggingCalibratedFlag,
        .IsOpenAntiCoggingFlag = motor.IsOpenAntiCoggingFlag,
        .HeartbeatFlag = motor.HeartbeatFlag,
        .HeartbeatCycle = motor.HeartbeatCycle,
    };

    /// 写基本信息到Flash
    uint8_t data[sizeof(SystemConfigInfo) + sizeof(uint8_t)] = { 0 };
    data[0] = 0;    // 表示配置已经改变
    memcpy((uint8_t*)data + sizeof(data[0]), &info, sizeof(SystemConfigInfo));
    FMCErasePages(CONFIG_CHANGED_FLAG_ADDR, 1);  // 擦除Flash页
    FMCWriteBytes(CONFIG_CHANGED_FLAG_ADDR, data, sizeof(data)); // 写入Flash
    /// 将抗齿槽力矩表写入Flash
    FMCWriteWords(ANTICOGING_TABLE_ADDR, (uint32_t*)motor.AnticogongTorqueTable, ANTICOGING_TABLE_NUM);

    Log_Printf("Update System Config Success\n");
    return CMD_SUCCESS;
}

/// @brief 获取变量值命令
static int32_t CmdGetVar(int32_t argc, char** argv)
{
    if(argc < 2)
    {
        Log_Printf("ERROR-命令格式错误,正确格式: getVar 变量名1 [变量名2 ...]\n");
        return CMD_FAIL;
    }

    for(int32_t i = 1; i < argc; i++)
    {
        char* varName = argv[i];

        VarInfo_t varInfo = GetVarInfoByName(&motor, varName);
        if(varInfo.name == NULL || varInfo.nameLen == 0 || varInfo.addr == NULL)
        {
            Log_Printf("ERROR-不存在变量<%s>\n", varName);
            continue;
        }

        switch(varInfo.type)
        {
        case VarType_Uint8:
            if(varInfo.GetStrFunc != NULL)
            {
                const char* descStr = varInfo.GetStrFunc(*(uint8_t*)(varInfo.addr));
                Log_Printf("变量<%s>的值为: %s(%u)\n", varName, descStr, *(uint8_t*)(varInfo.addr));
            }
            else
            {
                Log_Printf("变量<%s>的值为: %u\n", varName, *(uint8_t*)(varInfo.addr));
            }
            break;
        case VarType_Int8:
            Log_Printf("变量<%s>的值为: %d\n", varName, *(int8_t*)(varInfo.addr));
            break;
        case VarType_Uint16:
            Log_Printf("变量<%s>的值为: %u\n", varName, *(uint16_t*)(varInfo.addr));
            break;
        case VarType_Int16:
            Log_Printf("变量<%s>的值为: %d\n", varName, *(int16_t*)(varInfo.addr));
            break;
        case VarType_Uint32:
            Log_Printf("变量<%s>的值为: %u\n", varName, *(uint32_t*)(varInfo.addr));
            break;
        case VarType_Int32:
            Log_Printf("变量<%s>的值为: %d\n", varName, *(int32_t*)(varInfo.addr));
            break;
        case VarType_Float:
            Log_Printf("变量<%s>的值为: %.6f\n", varName, *(float*)(varInfo.addr));
            break;
        case VarType_String:
            Log_Printf("变量<%s>的值为: %s\n", varName, (char*)(varInfo.addr));
            break;
        default:
            Log_Printf("ERROR-变量<%s>为不支持的类型\n", varName);
            break;
        }
    }
    return CMD_SUCCESS;
}

/// @brief 设置变量值命令
static int32_t CmdSetVar(int32_t argc, char** argv)
{
    if(argc < 3 || (argc - 1) % 2 != 0)
    {
        Log_Printf("ERROR-命令格式错误,正确格式: setVar 变量名1 变量值1 [变量名2 变量值2 ...]\n");
        return CMD_FAIL;
    }

    for(int32_t i = 1; i < argc; i += 2)
    {
        char* varName = argv[i];
        char* varValueStr = argv[i + 1];

        VarInfo_t varInfo = GetVarInfoByName(&motor, varName);
        if(varInfo.name == NULL || varInfo.nameLen == 0 || varInfo.addr == NULL)
        {
            Log_Printf("ERROR-不存在变量<%s>\n", varName);
            continue;
        }
        if(varInfo.permission == ReadOnly)
        {
            Log_Printf("ERROR-变量<%s>是只读的\n", varName);
            continue;
        }

        char* endPtr;
        int32_t varValueInt = 0;
        float varValueFloat = 0.0F;
        uint8_t isValid = 1;    // 变量值是否合法标志位
        switch(varInfo.type)
        {
        case VarType_Uint8:
            varValueInt = strtol(varValueStr, &endPtr, 10);
            if(*endPtr != '\0' || varValueInt < 0 || varValueInt > 255)
                isValid = 0;
            else
                *(uint8_t*)(varInfo.addr) = (uint8_t)varValueInt;
            break;
        case VarType_Int8:
            varValueInt = strtol(varValueStr, &endPtr, 10);
            if(*endPtr != '\0' || varValueInt < -128 || varValueInt > 127)
                isValid = 0;
            else
                *(int8_t*)(varInfo.addr) = (int8_t)varValueInt;
            break;
        case VarType_Uint16:
            varValueInt = strtol(varValueStr, &endPtr, 10);
            if(*endPtr != '\0' || varValueInt < 0 || varValueInt > 65535)
                isValid = 0;
            else
                *(uint16_t*)(varInfo.addr) = (uint16_t)varValueInt;
            break;
        case VarType_Int16:
            varValueInt = strtol(varValueStr, &endPtr, 10);
            if(*endPtr != '\0' || varValueInt < -32768 || varValueInt > 32767)
                isValid = 0;
            else
                *(int16_t*)(varInfo.addr) = (int16_t)varValueInt;
            break;
        case VarType_Uint32:
            varValueInt = strtol(varValueStr, &endPtr, 10);
            if(*endPtr != '\0' || varValueInt < 0)
                isValid = 0;
            else
                *(uint32_t*)(varInfo.addr) = (uint32_t)varValueInt;
            break;
        case VarType_Int32:
            varValueInt = strtol(varValueStr, &endPtr, 10);
            if(*endPtr != '\0')
                isValid = 0;
            else
                *(int32_t*)(varInfo.addr) = (int32_t)varValueInt;
            break;
        case VarType_Float:
            varValueFloat = strtof(varValueStr, &endPtr);
            if(*endPtr != '\0')
                isValid = 0;
            else
                *(float*)(varInfo.addr) = varValueFloat;
            break;
        case VarType_String:
            strncpy((char*)(varInfo.addr), varValueStr, strlen(varValueStr) + 1);
            break;
        default:
            Log_Printf("ERROR-变量<%s>为不支持的类型\n", varName);
            isValid = 0;
            break;
        }

        if(isValid)
            Log_Printf("SUCCESS-变量<%s>已设置为%s\n", varName, varValueStr);
        else
            Log_Printf("ERROR-变量<%s>的值<%s>无效\n", varName, varValueStr);
    }
    return CMD_SUCCESS;
}

/// @brief 检测电机电阻命令
static int32_t CmdCalRes(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    motor.NextMode = MM_DetectingResistance;
    return CMD_SUCCESS;
}

/// @brief 检测电机电感命令
static int32_t CmdCalInd(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    motor.NextMode = MM_DetectingInductance;
    return CMD_SUCCESS;
}

/// @brief 编码器校准命令
static int32_t CmdCalEnc(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    motor.NextMode = MM_EncoderCalibration;
    return CMD_SUCCESS;
}

/// @brief 抗齿槽力矩校准命令
static int32_t CmdCalCog(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    motor.NextMode = MM_AnticoggingCalibration;
    return CMD_SUCCESS;
}

/// @brief 打印电机配置信息命令
static int32_t CmdGetInfo(int32_t argc, char** argv)
{
    if(argc > 1)
    {
        Log_Printf("ERROR-存在未知参数<%s>\n", argv[1]);
        return CMD_FAIL;
    }

    Log_Printf("电机配置信息:\n");
    Log_Printf("  MotorID: %d\n", motor.MotorID);
    Log_Printf("  PolePairs: %d\n", motor.PolePairs);
    Log_Printf("  Direction: %s\n", motor.Direction == CW ? "CW" : (motor.Direction == CCW ? "CCW" : "ERROR"));
    Log_Printf("  Udc: %.6f\n", motor.Udc);
    Log_Printf("  Temp: %.6f\n", motor.Temp);
    Log_Printf("  MotorMode: %s\n", GetMotorModeStr(motor.CurMode));
    Log_Printf("  Resistance: %.6f\n", motor.Resistance);
    Log_Printf("  Inductance: %.6f\n", motor.Inductance);
    Log_Printf("  ReductionRatio: %d\n", motor.ReductionRatio);
    Log_Printf("  MaxCurrent: %.6f\n", motor.MaxCurrent);
    Log_Printf("  MaxSpeed: %.6f\n", motor.MaxSpeed);
    Log_Printf("  IsOpenAntiCoggingFlag: %s\n", motor.IsOpenAntiCoggingFlag == 1 ? "YES" : (motor.IsOpenAntiCoggingFlag == 0 ? "NO" : "ERROR"));
    Log_Printf("  AnticoggingCalibrated: %s\n", motor.AnticoggingCalibratedFlag == 1 ? "YES" : (motor.AnticoggingCalibratedFlag == 0 ? "NO" : "ERROR"));
    Log_Printf("  EncoderOffset: %d\n", Encoder.OffsetCount);
    Log_Printf("  CurrentKp: %.6f\n", motor.PIDInfoID.Kp);
    Log_Printf("  CurrentKi: %.6f\n", motor.PIDInfoID.Ki);
    Log_Printf("  SpeedKp: %.6f\n", motor.PIDInfoSpeed.Kp);
    Log_Printf("  SpeedKi: %.6f\n", motor.PIDInfoSpeed.Ki);
    Log_Printf("  PositionKp: %.6f\n", motor.PIDInfoPosition.Kp);
    Log_Printf("  PositionKi: %.6f\n", motor.PIDInfoPosition.Ki);
    Log_Printf("  HeartbeatFlag: %s\n", motor.HeartbeatFlag == 1 ? "YES" : (motor.HeartbeatFlag == 0 ? "NO" : "ERROR"));
    Log_Printf("  HeartbeatCycle: %d\n", motor.HeartbeatCycle);
    Log_Printf("  WarningInfo: %s\n", GetWarningStr(motor.WarningInfo));
    Log_Printf("  ErrorInfo: %s\n", GetErrorStr(motor.ErrorInfo));
    return CMD_SUCCESS;
}

/// @brief 列出所有变量信息
static int32_t CmdListVar(int32_t argc, char** argv)
{
    if(argc <= 1)
    {
        Log_Printf("ERROR-命令格式错误,正确格式: listVars [all] [变量1 变量2 ...]\n");
        return CMD_FAIL;
    }

    Log_Printf("变量信息列表:\n");
    if(strcmp(argv[1], "all") == 0 && strlen(argv[1]) == 3)
    {/// 列出所有变量信息
        for(uint32_t i = 0; i < sizeof(VarInfoTable) / sizeof(VarInfo_t); i++)
        {
            VarInfo_t varInfo = VarInfoTable[i];
            Log_Printf("  %s (%s) [%s]: %s\n",
                varInfo.name,
                GetVarTypeStr(varInfo.type),
                (varInfo.permission == ReadOnly) ? "只读" : "读写",
                varInfo.desc);
        }
        return CMD_SUCCESS;
    }

    /// 列出指定变量信息
    for(int32_t i = 1; i < argc; i++)
    {
        const char* varName = argv[i];
        VarInfo_t varInfo = GetVarInfoByName(&motor, varName);
        if(varInfo.name == NULL || varInfo.nameLen == 0 || varInfo.addr == NULL)
        {
            Log_Printf("ERROR-不存在变量<%s>\n", varName);
            continue;
        }

        Log_Printf("  %s (%s) [%s]: %s\n",
            varInfo.name,
            GetVarTypeStr(varInfo.type),
            (varInfo.permission == ReadOnly) ? "只读" : "读写",
            varInfo.desc);
    }
    return CMD_SUCCESS;
}

/// @brief 列出所有命令
static int32_t CmdListCmd(int32_t argc, char** argv)
{
    if(argc <= 1)
    {
        Log_Printf("ERROR-命令格式错误,正确格式: listCmds [all] [命令1 命令2 ...]\n");
        return CMD_FAIL;
    }

    Log_Printf("命令列表:\n");
    if(strcmp(argv[1], "all") == 0 || strlen(argv[1]) == 3)
    {
        for(uint32_t i = 0; i < CmdTableSize; i++)
        {
            Log_Printf("  %s: %s\n", CmdTable[i].name, CmdTable[i].desc);
        }
        return CMD_SUCCESS;
    }

    for(int32_t i = 1; i < argc; i++)
    {
        const char* cmdName = argv[i];
        uint8_t found = 0;
        for(uint32_t j = 0; j < CmdTableSize; j++)
        {
            if(strcmp(CmdTable[j].name, cmdName) == 0
                && strlen(cmdName) == strlen(CmdTable[j].name))
            {
                Log_Printf("  %s: %s\n", CmdTable[j].name, CmdTable[j].desc);
                found = 1;
                break;
            }
        }
        if(!found)
        {
            Log_Printf("  ERROR-不存在命令<%s>\n", cmdName);
        }
    }
    return CMD_SUCCESS;
}

const lwshell_cmd_t CmdTable[ ] = {
    { CmdGetVer, "getVer", "获取固件版本信息" },
    { CmdReBoot, "reBoot", "重启系统" },
    { CmdUpdateSystemConfig, "updateConfig", "更新系统配置信息" },
    { CmdGetVar, "getVar", "获取变量值,格式: getVar 变量名1 [变量名2 ...]" },
    { CmdSetVar, "setVar", "设置变量值,格式: setVar 变量名1 变量值1 [变量名2 变量值2 ...]" },
    { CmdGetInfo, "getInfo", "打印电机配置信息" },
    { CmdListVar, "listVar", "列出所有变量信息,格式: listVars [all] [变量1 变量2 ...]" },
    { CmdListCmd, "listCmd", "列出所有命令" },
    { CmdCalRes, "calRes", "检测电机电阻" },
    { CmdCalInd, "calInd", "检测电机电感" },
    { CmdCalEnc, "calEnc", "编码器校准" },
    { CmdCalCog, "calCog", "抗齿槽力矩校准" },
};
const uint8_t CmdTableSize = sizeof(CmdTable) / sizeof(lwshell_cmd_t);

