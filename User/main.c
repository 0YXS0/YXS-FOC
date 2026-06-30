#include "main.h"
#include "math.h"
#include "string.h"
#include "gd32f30x.h"
#include "Time.h"
#include "SPI.h"
#include "Encoder.h"
#include "ADC.h"
#include "Timer.h"
#include "Motor.h"
#include "usart.h"
#include "fast_sin.h"
#include "Flash.h"
#include "Command.h"
#include "CAN.h"
#include "CANProtocol.h"
#include "Log.h"
#include "TaskQueue.h"
#include "SerialProtocol.h"

#define _1_DIV_3 0.33333333F    // 1/3
#define _2_DIV_3 0.66666666F    // 2/3
#define _1_DIV_2PI 0.15915494F  // 1/(2PI)
#define _PI 3.1415927F	// PI
#define _2PI 6.2831853F	// 2PI

volatile SystemConfigInfo const* const SystemInfo = (const SystemConfigInfo*)(SYSTEM_CONFIG_INFO_ADDR);	// 系统配置信息存储地址

MotorInfo motor = {
    .CurMode = MM_NULL,
    .MotorID = 0x01,
    .Direction = -1,
    .PolePairs = 7,
    .MAXPulse = TIMER_PERIOD,
    .MaxCurrent = 10.0F,
    .MaxSpeed = 140.0F,
    .Resistance = 0.265705F,
    .Inductance = 0.000837F,
    .ReductionRatio = 1,
    .Udc = 0.0F,
    .TargetCurrent = 0.0F,
    .TargetSpeed = 0.0F,
    .TargetAngle = 0.0F,
    .HeartbeatFlag = 1,
    .HeartbeatCycle = 10,
    .PIDInfoSpeed.Kp = 0.2F,
    .PIDInfoSpeed.Ki = 0.00025F,
    .PIDInfoPosition.Kp = 5.0F,
    .PIDInfoPosition.Ki = 0.0F,
    .IsOpenAntiCoggingFlag = 1,
    .AnticoggingCalibratedFlag = 0,
    .Interface4PMode = 1,
    .WarningInfo = {.us = 0 },
    .ErrorInfo = {.us = 0 },
};

/// @brief 从Flash中读取系统配置信息,并更新给电机
void MotorInfoUpdate(void)
{
    const uint8_t ConfigChangedFlag = *(__I uint8_t*)(CONFIG_CHANGED_FLAG_ADDR);    // 配置改变标志位(为0代表配置已经被更新过)
    if(ConfigChangedFlag != 0) return;	// 未进行过配置更新
    //更新系统配置信息
    motor.MotorID = SystemInfo->MotorID;	// 电机ID
    motor.PolePairs = SystemInfo->PolePairs;	// 电机极对数
    motor.Direction = SystemInfo->Direction;	// 电机转向
    motor.Resistance = SystemInfo->Resistance;	// 电机电阻
    motor.Inductance = SystemInfo->Inductance;	// 电机电感
    motor.NextMode = SystemInfo->MotorMode;	// 电机模式
    motor.ReductionRatio = SystemInfo->ReductionRatio;	// 减速比
    Encoder.OffsetCount = SystemInfo->EncoderOffset;	// 编码器偏置
    motor.MaxCurrent = SystemInfo->MaxCurrent;	// 最大电流
    motor.MaxSpeed = SystemInfo->MaxSpeed;	// 最大速度
    motor.PIDInfoSpeed.Kp = SystemInfo->SpeedKp;	// 速度环P参数
    motor.PIDInfoSpeed.Ki = SystemInfo->SpeedKi;	// 速度环I参数
    motor.PIDInfoPosition.Kp = SystemInfo->PositionKp;	// 位置环P参数
    motor.PIDInfoPosition.Ki = SystemInfo->PositionKi;	// 位置环I参数
    motor.IsOpenAntiCoggingFlag = SystemInfo->IsOpenAntiCoggingFlag;	// 是否开启抗齿槽力矩
    motor.AnticoggingCalibratedFlag = SystemInfo->AnticoggingCalibratedFlag;	// 抗齿槽力矩校准标志
    motor.HeartbeatFlag = SystemInfo->HeartbeatFlag;	// 心跳是否开启标志
    motor.HeartbeatCycle = SystemInfo->HeartbeatCycle;	// 心跳周期(单位:ms)
    memcpy(motor.AnticogongTorqueTable, (float*)(ANTICOGING_TABLE_ADDR), ANTICOGING_TABLE_NUM * sizeof(float));	// 读取抗齿槽力矩表
}

static void QuitMotorMode(void);
static void EnterMotorMode(void);

int main(void)
{
    nvic_priority_group_set(NVIC_PRIGROUP_PRE2_SUB2);   // 设置中断分组
    TimeInit(1);    // 系统时间初始化
    SPI_Config( );  // SPI0配置
    AS5047PInit( ); // AS5047P初始化
    AdcConfig( );   // ADC0配置，对U、V、W相电流和电源电压进行采样
    TimerConfig(TIMER_PRESCALER, TIMER_PERIOD);	// PWM频率(中央对齐模式,频率减半)--(120MHz / 3 / 2 / 1000 = 20kHz)
    Delay_ms(10);	// 延时10ms
    AdcOffsetConfig( );	// 初始化电机U、W相电流和电源电压偏置
    MotorInfoUpdate( );	// 从Flash中读取系统配置信息,并更新给电机
    UpdatePIDInfo(&motor);	// 更新PID参数
    VarContextInit(&motor.var_ctx, var_map, VAR_COUNT, &motor); // 初始化变量上下文
    CanConfig( );	// CAN硬件初始化
    UsartConfig( ); // 串口初始化
    Log_Init( );    // 日志模块初始化
    CmdContextInit(&motor.can.cmd_ctx, can_cmd_table, CAN_CMD_COUNT);
    CAN_ProtocolInit(&motor.can, motor.MotorID, &motor.var_ctx, &CANRxRingBuffer,
        &motor.can.cmd_ctx, Wdg_SafetyAction);  // CAN协议初始化
    CmdContextInit(&motor.sp.cmd_ctx, sp_cmd_table, SP_CMD_COUNT);
    SP_Init(&motor.sp, motor.MotorID, &Usart1RxRingBuffer, &Usart1TxRingBuffer,
        &motor.sp.cmd_ctx, sp_get_status_flags, Wdg_SafetyAction,
        &motor.var_ctx);  // 串口协议初始化

    motor.LimitCurrent = motor.MaxCurrent;	// 电流限制
    motor.AxisLimitSpeed = motor.MaxSpeed / motor.ReductionRatio;	// 速度限制
    motor.LimitSpeed = motor.MaxSpeed;	// 速度限制
    nvic_irq_enable(ADC0_1_IRQn, 0, 1); // 使能ADC0_1中断

    Log_Info(LogIndex_Start);
    { uint8_t reason = 0; SP_EventNotify(&motor.sp, SP_EVENT_SYS_READY, &reason, 1); }  /* 上电启动事件 */
    while(1)
    {
        {
            static uint64_t lastUpdateTime = 0;
            uint64_t now = GetNowTime_us( );
            if(now - lastUpdateTime >= 10000)	// 每10ms更新一次
                GetPowerVoltageAndTemp(&motor.Udc, &motor.Temp);
            lastUpdateTime = now;
        }

        {
            static uint64_t lastCheckTime = 0;
            uint64_t now = GetNowTime_us( );
            if(now - lastCheckTime >= 1000)
                ErrorMonitor_Update(&motor);    // 检测电机信息有效性
            lastCheckTime = now;
        }

        CAN_HeartbeatCheck(&motor.can, motor.HeartbeatFlag, motor.HeartbeatCycle,
            motor.CurMode, motor.ErrorInfo.us);  // 心跳定时发送检查
        CAN_HostBroadcastCheck(&motor.can, motor.HeartbeatCycle);  // 主机广播超时检查
        CAN_ConnStateMachine(&motor.can);     // 连接状态机推进

        TaskScheduler( );   // 任务调度

        SP_StreamProcess(&motor.sp);  // 串口数据流处理
        /// @brief 处理串口接收的数据（协议帧解析与分发）
        SP_Process(&motor.sp);
        CAN_Process(&motor.can);    // CAN帧处理
        CAN_WatchdogCheck(&motor.can);  // CAN看门狗检查
        SP_FlushEvents(&motor.sp);      // 刷新待发送事件
        SP_WatchdogCheck(&motor.sp);    // 通信看门狗检查
        UsartFlushBuffer( );    // 发送串口环形缓冲区数据

        /* 看门狗延时强制停机：触发后超时仍未恢复通信则强制关PWM */
        if(motor.sp.watchdog_triggered && motor.wdg_trigger_time_ms != 0)
        {
            if(GetNowTime_ms( ) - motor.wdg_trigger_time_ms >= WDG_FORCE_STOP_DELAY_MS)
            {
                motor.NextMode = MM_NULL;
                ClosePWM( );
                motor.wdg_trigger_time_ms = 0;
            }
        }
    }
}

void ADC0_1_IRQHandler(void)
{//ADC0中断服务函数
    static uint32_t InterruptCount = 0;    // 中断计数
    float current = 0, speed = 0;
    int8_t ret = 0;

    if(adc_interrupt_flag_get(ADC1, ADC_INT_FLAG_EOIC) == RESET)
    {/// 出现未知中断
        motor.CurMode = MM_Error;
        ClosePWM( );	// 关闭PWM
        nvic_irq_disable(ADC0_1_IRQn); // 关闭ADC0_1中断
        Log_Error(LogIndex_Error_Unknown);
        return;
    }
    adc_interrupt_flag_clear(ADC1, ADC_INT_FLAG_EOIC);	// 清除ADC中断标志

    if(++InterruptCount >= (FOC_CONTROL_FREQ * 3600)) InterruptCount = 0;   // 中断计数
    GetMotorCurrent(&motor);	// 获取电机U、V、W相电流

    /* 硬件过流保护 (ISR 逐周期，无迟滞，仅触发一次) */
    {
        float maxPh = fabsf(motor.Ia);
        if(fabsf(motor.Ib) > maxPh) maxPh = fabsf(motor.Ib);
        if(fabsf(motor.Ic) > maxPh) maxPh = fabsf(motor.Ic);
        if(maxPh > motor.MaxCurrent * HARDWARE_OVERCURRENT_FACTOR && motor.NextMode != MM_Error)   // 避免重复触发
        {
            ClosePWM( );
            motor.NextMode = MM_Error;
            motor.ErrorInfo.bits.OverCurrent = 1;
            Log_Error(LogIndex_Err_OverCurrent);
        }
    }

    /* 相电流不平衡检测 (运行模式，ISR 逐周期) */
    if(motor.CurMode > MM_NULL)
    {
        float imbalance = fabsf(motor.Ia + motor.Ib + motor.Ic);
        if(imbalance > motor.MaxCurrent * IMBALANCE_FACTOR)
        {
            if(!motor.WarningInfo.bits.PhaseImbalance)
            {
                motor.WarningInfo.bits.PhaseImbalance = 1;
                Log_WarnWithParam(LogIndex_Warn_PhaseImbalance, &motor.WarningInfo.us);
                SP_EventNotify(&motor.sp, SP_EVENT_WARN, (uint8_t*)&motor.WarningInfo.us, 2);
            }
        }
        else
            motor.WarningInfo.bits.PhaseImbalance = 0;
    }

    /* 编码器读取 (含自动恢复机制) */
    if(!motor.ErrorInfo.bits.EncoderRead)
    {
        if(EncoderUpdateValue( ) < 0)
        {
            ClosePWM( );
            motor.NextMode = MM_Error;
            motor.ErrorInfo.bits.EncoderRead = 1;
            Log_Error(LogIndex_Error_EncoderRead);
        }
    }
    else
    {
        if(InterruptCount % ENCODER_RETRY_INTERVAL == 0)
        {
            if(EncoderUpdateValue( ) >= 0)
            {
                motor.encoder_retry_count++;
                if(motor.encoder_retry_count >= ENCODER_RETRY_SUCCESS_COUNT)
                {
                    motor.ErrorInfo.bits.EncoderRead = 0;
                    motor.encoder_retry_count = 0;
                    motor.NextMode = MM_NULL;
                    Log_Info(LogIndex_Info_EncoderRecovered);
                }
            }
            else
                motor.encoder_retry_count = 0;
        }
    }

    /* 速度/角度标量计算 — 仅运行模式执行 */
    if(motor.CurMode > MM_NULL && motor.CurMode != MM_Error)
    {
        speed = motor.AxisLimitSpeed;
        LIMIT(speed, -motor.AxisLimitSpeed, motor.AxisLimitSpeed);	// 限制速度范围
        motor.LimitSpeed = fabsf(speed * motor.ReductionRatio);	// 计算限制速度
        motor.TargetSpeed = motor.AxisTargetSpeed * motor.ReductionRatio;	// 计算目标速度
        if(motor.CurMode != MM_AnticoggingCalibration)
            motor.TargetAngle = motor.AxisTargetAngle * motor.ReductionRatio;	// 计算目标位置
        motor.AxisSpeed = Encoder.Speed / motor.ReductionRatio;	// 计算电机轴速度
        motor.AxisAccAngle = Encoder.AccAngle / motor.ReductionRatio;	// 计算电机轴累积位置
        motor.AxisAngle = fmodf_fast(motor.AxisAccAngle, _2PI);
        if(motor.AxisAngle < 0) motor.AxisAngle += _2PI;
    }

    if(motor.CurMode != motor.NextMode)	// 电机模式需要发生改变
    {
        QuitMotorMode( );	// 退出当前电机模式
        EnterMotorMode( );	// 进入下一电机模式
    }
    switch(motor.CurMode)
    {
    case MM_NULL:
        break;

    case MM_DetectingResistance:	// 检测电机电阻
        ret = DetectingResistance_Step(&motor);
        if(ret == 1)	// 电阻检测完成
            motor.NextMode = MM_NULL;
        else if(ret < 0)	// 电阻检测错误
            motor.NextMode = MM_Error;
        break;

    case MM_DetectingInductance:	// 检测电机电感
        ret = DetectingInductance_Step(&motor);
        if(ret == 1)	// 电感检测完成
            motor.NextMode = MM_NULL;
        else if(ret < 0)	// 电感检测错误
            motor.NextMode = MM_Error;
        break;

    case MM_EncoderCalibration:	// 编码器校准
        ret = EncoderOffsetCalibration_Step(&motor);
        if(ret == 1)	// 编码器校准完成
            motor.NextMode = MM_NULL;
        else if(ret < 0)	// 编码器校准错误
            motor.NextMode = MM_NULL;
        break;

    case MM_OpenLoopVF:	// 开环VF控制
        motor.Ud = 0.0F;
        motor.Uq = motor.TargetCurrent;
        motor.OpenLoopTargetAngle_VF += motor.TargetSpeed * FOC_CONTROL_PERIOD * motor.PolePairs;
        motor.Angle = fmodf_fast(motor.OpenLoopTargetAngle_VF, _2PI);
        fast_sin_cos(motor.Angle, &motor.sinValue, &motor.cosValue); // 计算角度sin,cos值
        ApplyMotorInfo(&motor);	// 将电机信息应用到电机
        break;

    case MM_OpenLoopIF:	// 开环IF控制
        motor.OpenLoopTargetAngle_IF += motor.TargetSpeed * FOC_CONTROL_PERIOD * motor.PolePairs;
        motor.Angle = fmodf_fast(motor.OpenLoopTargetAngle_IF, _2PI);
        goto CurrentControl;

    case MM_AnticoggingCalibration:	// 抗齿槽力矩校准
        ret = AnticoggingCalibration_Step(&motor);
        if(ret == 1) motor.NextMode = MM_NULL;
        else if(ret < 0) motor.NextMode = MM_Error;
    case MM_PositionControl:	// 位置环控制
        if(InterruptCount % 10 == 0)
        {
            PIDSingleCalc(&motor.PIDInfoPosition, motor.TargetAngle, Encoder.AccAngle);
            motor.TargetSpeed = motor.PIDInfoPosition.output;	// 设置目标速度
        }
    case MM_SpeedControl:	// 速度环控制
        if(InterruptCount % 10 == 0)
        {
            speed = motor.TargetSpeed;
            LIMIT(speed, -motor.LimitSpeed, motor.LimitSpeed);	// 限制速度范围
            PIDSingleCalc(&motor.PIDInfoSpeed, speed, Encoder.Speed);
            motor.TargetCurrent = motor.PIDInfoSpeed.output;	// 设置目标电流
        }
    case MM_CurrentControl:	// 电流环控制
        motor.Angle = Encoder.Angle * motor.PolePairs;	// 设置电机电角度
        motor.Angle = fmodf_fast(motor.Angle, _2PI);
    CurrentControl:
        fast_sin_cos(motor.Angle, &motor.sinValue, &motor.cosValue); // 计算角度sin值和cos值
        ClarkeTransf(&motor);	// Clarke变换
        ParkTransf(&motor);	// Park变换
        if(motor.IsOpenAntiCoggingFlag == 1
            && motor.AnticoggingCalibratedFlag == 1
            && motor.CurMode != MM_AnticoggingCalibration)
        {// 抗齿槽力矩补偿
            const uint16_t index = (uint16_t)floorf((float)Encoder.RawCount / ANTICOGING_INCREMENT);
            current = motor.TargetCurrent + motor.AnticogongTorqueTable[index];
        }
        else
            current = motor.TargetCurrent;
        LIMIT(current, -motor.LimitCurrent, motor.LimitCurrent);	// 限制电流范围
        PIDSingleCalc(&motor.PIDInfoIQ, current, motor.Iq);	// Iq控制
        motor.Uq = motor.PIDInfoIQ.output;	// 设置Uq
        PIDSingleCalc(&motor.PIDInfoID, 0, motor.Id);	// Id控制
        motor.Ud = motor.PIDInfoID.output;	// 设置Ud
        ApplyMotorInfo(&motor);	// 将电机信息应用到电机
        break;

    case MM_Error:
    default:
        break;
    }
}

/// @brief 退出当前电机模式
static void QuitMotorMode(void)
{
    int8_t ret = 0;	// 返回值

    switch(motor.CurMode)
    {
    case MM_NULL:	// 退出空模式
        break;

    case MM_DetectingResistance:// 退出电机电阻检测模式
        ret = DetectingResistance_Exit(&motor);	// 获取电阻检测结果并初始化检测参数
        if(ret == 0)
        {/// 电阻检测未完成
            Log_Info(LogIndex_DetRes_Interrupted);
        }
        else if(ret == 1)
        {/// 电阻检测完成
            motor.ErrorInfo.bits.Resistance = 0;
            UpdatePIDInfo(&motor);
            Log_InfoWithParam(LogIndex_DetRes_Success, &motor.Resistance);
        }
        else if(ret == -1)
        {/// 电压超过限制
            motor.Resistance = 0.0F;
            motor.ErrorInfo.bits.Resistance = 1;
            Log_Error(LogIndex_DetRes_OverVoltage);
        }
        else if(ret == -2)
        {/// 大电流错误
            motor.Resistance = 0.0F;
            motor.ErrorInfo.bits.Resistance = 1;
            Log_Error(LogIndex_DetRes_LargeCurrent);
        }
        else
        {/// 电阻检测未知错误
            motor.Resistance = 0.0F;
            motor.ErrorInfo.bits.Resistance = 1;
            Log_Error(LogIndex_DetRes_Unknown);
        }
        { uint8_t data[2] = { MM_DetectingResistance, (uint8_t)ret }; SP_EventNotify(&motor.sp, SP_EVENT_DET, data, 2); }
        motor.CurMode = MM_NULL;
        break;

    case MM_DetectingInductance:// 退出电机电感检测模式
        ret = DetectingInductance_Exit(&motor);	// 获取电感检测结果并初始化检测参数
        if(ret == 0)
        {/// 电感检测未完成
            Log_Info(LogIndex_DetInd_Interrupted);
        }
        else if(ret == 1)
        {/// 电感检测完成
            if(motor.ErrorInfo.bits.Inductance)
                motor.ErrorInfo.us = 0;
            UpdatePIDInfo(&motor);
            Log_InfoWithParam(LogIndex_DetInd_Success, &motor.Inductance);
        }
        else
        {/// 电感检测未知错误
            motor.ErrorInfo.bits.Inductance = 1;
            Log_Error(LogIndex_DetInd_Unknown);
        }
        { uint8_t data[2] = { MM_DetectingInductance, (uint8_t)ret }; SP_EventNotify(&motor.sp, SP_EVENT_DET, data, 2); }
        motor.CurMode = MM_NULL;
        break;

    case MM_EncoderCalibration:	// 退出编码器校准模式
        ret = EncoderOffsetCalibration_Exit(&motor);
        if(ret == 0)
        {
            Log_Info(LogIndex_EncCal_Interrupted);
        }
        else if(ret == 1)
        {
            if(motor.ErrorInfo.bits.PolePairs
                || motor.ErrorInfo.bits.EncoderOffset)
                motor.ErrorInfo.us = 0;
            Log_Info(LogIndex_EncCal_Success);
        }
        else if(ret == -1)
        {/// 编码器偏置错误
            motor.ErrorInfo.bits.EncoderOffset = 1;
            Log_Error(LogIndex_EncCal_EncoderError);
        }
        else if(ret == -2)
        {/// 极对数错误
            motor.ErrorInfo.bits.PolePairs = 1;
            Log_Error(LogIndex_EncCal_PolePairsError);
        }
        else
        {
            motor.ErrorInfo.bits.EncoderOffset = 1;
            Log_Error(LogIndex_EncCal_Unknown);
        }
        { uint8_t data[2] = { MM_EncoderCalibration, (uint8_t)ret }; SP_EventNotify(&motor.sp, SP_EVENT_DET, data, 2); }
        motor.CurMode = MM_NULL;
        break;

    case MM_OpenLoopVF:
        motor.OpenLoopTargetAngle_VF = 0;
        motor.AxisTargetSpeed = 0.0F;
        motor.TargetCurrent = 0.0F;
        motor.CurMode = MM_NULL;
        break;

    case MM_OpenLoopIF:
        motor.OpenLoopTargetAngle_IF = 0;
        motor.AxisTargetSpeed = 0.0F;
        motor.TargetCurrent = 0.0F;
        motor.CurMode = MM_NULL;
        break;

    case MM_AnticoggingCalibration:	// 退出抗齿槽力矩校准模式
        ret = AnticoggingCalibration_Exit(&motor);
        if(ret == 0)
        {
            motor.AnticoggingCalibratedFlag = false;
            Log_Info(LogIndex_AntiCogCal_Interrupted);
        }
        else if(ret == 1)
        {
            motor.AnticoggingCalibratedFlag = true;
            Log_Info(LogIndex_AntiCogCal_Success);
        }
        else if(ret == -1)
        {
            Log_Error(LogIndex_AntiCogCal_Overtime);
        }
        else
        {
            Log_Error(LogIndex_AntiCogCal_Unknown);
        }
        { uint8_t data[2] = { MM_AnticoggingCalibration, (uint8_t)ret }; SP_EventNotify(&motor.sp, SP_EVENT_DET, data, 2); }
        motor.CurMode = MM_NULL;
        break;

    case MM_PositionControl:	// 退出位置环控制模式
        motor.PIDInfoPosition.integral = 0.0F;
        motor.PIDInfoPosition.lastError = 0.0F;
        motor.PIDInfoPosition.lastOutput = 0.0F;
        motor.AxisTargetAngle = motor.AxisAccAngle;
        motor.CurMode = MM_NULL;
        break;

    case MM_SpeedControl:	// 退出速度环控制模式
        motor.PIDInfoSpeed.integral = 0.0F;
        motor.PIDInfoSpeed.lastError = 0.0F;
        motor.PIDInfoSpeed.lastOutput = 0.0F;
        motor.AxisTargetSpeed = 0.0F;
        motor.CurMode = MM_NULL;
        break;

    case MM_CurrentControl:	// 退出电流环控制模式
        motor.PIDInfoIQ.integral = 0.0F;
        motor.PIDInfoIQ.lastError = 0.0F;
        motor.PIDInfoIQ.lastOutput = 0.0F;
        motor.PIDInfoID.integral = 0.0F;
        motor.PIDInfoID.lastError = 0.0F;
        motor.PIDInfoID.lastOutput = 0.0F;
        motor.TargetCurrent = 0.0F;
        motor.CurMode = MM_NULL;
        break;

    case MM_Error:
        if(motor.ErrorInfo.us == 0)
            motor.CurMode = MM_NULL;
        break;
    }
    ClosePWM( );
}

/// @brief 进入下一电机模式
static void EnterMotorMode(void)
{
    MotorMode oldMode = motor.CurMode;  // 记录旧模式用于事件通知

    if(motor.CurMode != MM_Error && motor.ErrorInfo.us != 0)	// 有错误信息但不处于错误模式,则将当前模式改为错误模式
        motor.CurMode = MM_Error;

    switch(motor.NextMode)
    {
    case MM_NULL:
        motor.CurMode = MM_NULL;
        ClosePWM( );
        break;

    case MM_DetectingResistance:	// 进入电机电阻检测模式
        if(motor.CurMode == MM_Error && !motor.ErrorInfo.bits.Resistance) break;
        Log_Info(LogIndex_DetRes_Start);
        DetectingResistance_Init(&motor, motor.MaxCurrent * _1_DIV_3, motor.Udc * _2_DIV_3);
        motor.CurMode = MM_DetectingResistance;
        OpenPWM( );	// 开启PWM
        break;

    case MM_DetectingInductance:	// 进入电机电感检测模式
        if(motor.CurMode == MM_Error && !motor.ErrorInfo.bits.Inductance) break;
        Log_Info(LogIndex_DetInd_Start);
        DetectingInductance_Init(&motor, motor.MaxCurrent * motor.Resistance * _1_DIV_3);
        motor.CurMode = MM_DetectingInductance;
        OpenPWM( );	// 开启PWM
        break;

    case MM_EncoderCalibration:	// 进入编码器校准模式
        if(motor.CurMode == MM_Error &&
            !(motor.ErrorInfo.bits.EncoderOffset
                || motor.ErrorInfo.bits.PolePairs
                || motor.ErrorInfo.bits.Direction))
            break;
        Log_Info(LogIndex_EncCal_Start);
        EncoderOffsetCalibration_Init(&motor);
        motor.CurMode = MM_EncoderCalibration;
        OpenPWM( );	// 开启PWM
        break;

    case MM_OpenLoopVF:	// 开环VF
        if(motor.CurMode == MM_Error) break;
        motor.OpenLoopTargetAngle_VF = 0;
        motor.CurMode = MM_OpenLoopVF;
        OpenPWM( );
        break;

    case MM_OpenLoopIF:	// 开环IF
        if(motor.CurMode == MM_Error) break;
        motor.OpenLoopTargetAngle_IF = 0;
        motor.CurMode = MM_OpenLoopIF;
        OpenPWM( );
        break;

    case MM_AnticoggingCalibration:	// 进入抗齿槽力矩校准模式
        if(motor.CurMode == MM_Error) break;
        Log_Info(LogIndex_AntiCogCal_Start);
        AnticoggingCalibration_Init(&motor);
        motor.CurMode = MM_AnticoggingCalibration;
        OpenPWM( );	// 开启PWM
        break;

    case MM_PositionControl:	// 进入位置环控制模式
        if(motor.CurMode == MM_Error) break;
        motor.CurMode = MM_PositionControl;
        motor.AxisTargetAngle = motor.AxisAccAngle;	// 设置目标位置为当前位置(防止电机突然旋转)
        OpenPWM( );	// 开启PWM
        break;

    case MM_SpeedControl:	// 进入速度环控制模式
        if(motor.CurMode == MM_Error) break;
        motor.CurMode = MM_SpeedControl;
        OpenPWM( );	// 开启PWM
        break;

    case MM_CurrentControl:	// 进入电流环控制模式
        if(motor.CurMode == MM_Error) break;
        motor.CurMode = MM_CurrentControl;
        OpenPWM( );	// 开启PWM
        break;

    case MM_Error:
        motor.CurMode = MM_Error;
        ClosePWM( );
        break;
    }

    /* 模式发生变化时触发事件通知 */
    if(motor.CurMode != oldMode)
    {
        uint8_t mode = (uint8_t)motor.CurMode;
        SP_EventNotify(&motor.sp, SP_EVENT_MODE_SWITCH, &mode, 1);
    }
}


