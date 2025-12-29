#include "main.h"
#include "math.h"
#include "stdlib.h"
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
#include "Printf.h"
#include "Command.h"
#include "CAN.h"
#include "Log.h"
#include "TaskQueue.h"
#include "lwrb/lwrb.h"
#include "lwpkt/lwpkt.h"
#include "lwprintf/lwprintf.h"
#include "lwshell/lwshell.h"

#define _1_DIV_3 0.33333333F    // 1/3
#define _2_DIV_3 0.66666666F    // 2/3
#define _PI 3.1415927F	// PI
#define _2PI 6.2831853F	// 2PI

volatile SystemConfigInfo const* const SystemInfo = (const SystemConfigInfo*)(SYSTEM_CONFIG_INFO_ADDR);	// 系统配置信息存储地址
static volatile uint32_t InterruptCount = 0;    // 中断计数
volatile uint8_t PrintfConfigInfoFlag = 0;  // 打印配置信息标志位
volatile uint8_t PrintfDebugInfoFlag = 0;   // 打印调试信息标志位
volatile uint8_t HeartbeatFlag = 1; // 心跳是否开启标志
volatile uint8_t HeartbeatCycle = 10;   // 心跳周期(单位:ms)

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
    .PIDInfoSpeed.Kp = 0.2F,
    .PIDInfoSpeed.Ki = 0.00025F,
    .PIDInfoPosition.Kp = 5.0F,
    .PIDInfoPosition.Ki = 0.0F,
    .IsOpenAntiCoggingFlag = 1,
    .AnticoggingCalibratedFlag = 0,
    .WarningInfo = Warning_Null,
    .ErrorInfo = Error_Null,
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
    HeartbeatFlag = SystemInfo->HeartbeatFlag;	// 心跳是否开启标志
    HeartbeatCycle = SystemInfo->HeartbeatCycle;	// 心跳周期(单位:ms)
    memcpy(motor.AnticogongTorqueTable, (float*)(ANTICOGING_TABLE_ADDR), ANTICOGING_TABLE_NUM * sizeof(float));	// 读取抗齿槽力矩表
}

int main(void)
{
    static int32_t temp = 0;
    static int32_t loopTimeMax[10] = { 0 };   // 主循环最长耗时(单位:us)
    static lwpkt_t lwpkt;       // lwpkt结构体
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
    CanConfig(motor.MotorID);	// CAN配置
    UsartConfig( );	// 串口初始化
    Log_Init( );  // 日志模块初始化
    lwpkt_init(&lwpkt, &Usart1TxRingBuffer, &Usart1RxRingBuffer);   // lwpkt初始化
    lwpkt_set_addr(&lwpkt, motor.MotorID);  // 设置lwpkt地址
    lwshell_init( );    // lwshell初始化
    lwshell_register_static_cmds(CmdTable, CmdTableSize);   // 注册静态命令表
    motor.LimitCurrent = motor.MaxCurrent;	// 电流限制
    motor.AxisLimitSpeed = motor.MaxSpeed / motor.ReductionRatio;	// 速度限制
    motor.LimitSpeed = motor.MaxSpeed;	// 速度限制
    nvic_irq_enable(ADC0_1_IRQn, 0, 1); // 使能ADC0_1中断

    Log_Info(LogIndex_Start);
    Log_Printf("System Start...\n");
    Log_Printf("MotorID:%d\n", motor.MotorID);
    while(1)
    {
        uint64_t timeStart = GetNowTime_us( );   // 获取当前系统时间(单位:us)

        if(InterruptCount % (FOC_CONTROL_FREQ / 100) == 0)	// 获取电源电压(频率:100Hz)
            GetPowerVoltageAndTemp(&motor.Udc, &motor.Temp);
        CheckMotorInfoVality(&motor);	// 检测电机信息有效性并更新PID参数

        uint64_t timeEnd = GetNowTime_us( );     // 获取当前系统时间(单位:us)
        loopTimeMax[0] = MAX(loopTimeMax[0], (int32_t)(timeEnd - timeStart));

        if(HeartbeatFlag == 1 && HeartbeatCycle > 0)	// 心跳是否开启且周期 > 0
            if(InterruptCount % (uint32_t)(HeartbeatCycle / FOC_CONTROL_PERIOD / 1000) == 0)
                canSendHeartbeatFrame( );	// 发送心跳帧

        loopTimeMax[1] = MAX(loopTimeMax[1], (int32_t)(GetNowTime_us( ) - timeStart));

        if(PrintfConfigInfoFlag == 1)
        {/// 打印配置信息
            // PrintfConfigInfo( );
            PrintfConfigInfoFlag = 0;
        }

        if(PrintfDebugInfoFlag == 1)
        {/// 打印调试信息
            JustFloatShow(12, motor.Ia, motor.Ib, motor.Ic, motor.TargetCurrent, motor.Iq, motor.Id,
                motor.AxisTargetSpeed, motor.AxisSpeed, motor.AxisTargetAngle, motor.AxisAngle,
                motor.AxisAccAngle, motor.Temp);
        }

        loopTimeMax[2] = MAX(loopTimeMax[2], (int32_t)(GetNowTime_us( ) - timeStart));

        TaskScheduler( );   //任务调度

        loopTimeMax[3] = MAX(loopTimeMax[3], (int32_t)(GetNowTime_us( ) - timeStart));

        /// @brief 处理串口接收的数据
        uint8_t data = 0;
        while(lwrb_read(&Usart1RxRingBuffer, &data, 1) == 1)
        {
            uint32_t time = GetNowTime_us( ) / 1000;   // 获取当前系统时间(ms)
            if((time - lwpkt.last_rx_time) >= LWPKT_CFG_PROCESS_INPROG_TIMEOUT)
            {
                lwpkt_reset(&lwpkt);
                lwshell_reset_buffer(NULL); // 重置shell输入缓冲区
            }
            lwpkt.last_rx_time = time;
            lwpktr_t pktres = lwpkt_read_ex(&lwpkt, data); // 读取一个字节数据到lwpkt
            if(pktres == lwpktVALID)
            {/// 处理接收到的数据包
                /// @todo 这里可以根据具体的应用需求来处理接收到的数据包
            }
            else if(lwpkt.m.state == LWPKT_STATE_START)
            {/// 非数据包，传递给lwshell处理
                lwshell_input_ex_2(NULL, data); // 传递一个字节数据到lwshell
            }
        }
        loopTimeMax[4] = MAX(loopTimeMax[4], (int32_t)(GetNowTime_us( ) - timeStart));

        UsartFlushBuffer( );    // 发送串口环形缓冲区数据

        loopTimeMax[5] = MAX(loopTimeMax[5], (int32_t)(GetNowTime_us( ) - timeStart));

        if(InterruptCount % FOC_CONTROL_FREQ == 0)
        {/// 每秒打印一次主循环最长耗时
            Log_Printf("主循环最长耗时(us): %d, 当前时间(us): %d, 各部分耗时(us): %d, %d, %d, %d, %d, %d\n",
                loopTimeMax[5],
                (uint32_t)GetNowTime_us( ),
                loopTimeMax[0],
                loopTimeMax[1] - loopTimeMax[0],
                loopTimeMax[2] - loopTimeMax[1],
                loopTimeMax[3] - loopTimeMax[2],
                loopTimeMax[4] - loopTimeMax[3],
                loopTimeMax[5] - loopTimeMax[4]);
            memset(loopTimeMax, 0, sizeof(loopTimeMax));
        }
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
        ret = DetectingResistance(&motor, 0, 0, true);	// 获取电阻检测结果并初始化检测参数
        if(ret == 0)
        {/// 电阻检测未完成
            CheckMotorInfoVality(&motor);	// 检测电机信息有效性
            Log_Printf("Motor resistance detection interrupted\n");
        }
        else if(ret == 1)
        {/// 电阻检测完成
            if(motor.ErrorInfo == Error_ResistanceError)
            {
                motor.ErrorInfo = Error_Null;
            }
            CheckMotorInfoVality(&motor);	// 检测电机信息有效性
            UpdatePIDInfo(&motor);	// 更新PID参数
            Log_Printf("DetectingResistance-Success\nResistance:%.6f\n", motor.Resistance);
        }
        else if(ret == -1)
        {/// 电压超过限制
            motor.Resistance = 0.0F;
            motor.ErrorInfo = Error_ResistanceError;
            Log_Printf("DetectingResistance-Voltage exceeds the limit\n");
        }
        else if(ret == -2)
        {/// 大电流错误
            motor.Resistance = 0.0F;
            motor.ErrorInfo = Error_ResistanceError;
            Log_Printf("DetectingResistance-Large current error\n");
        }
        else
        {/// 电阻检测未知错误
            motor.Resistance = 0.0F;
            motor.ErrorInfo = Error_ResistanceError;
            Log_Printf("DetectingResistance-Unknown error\n");
        }
        break;

    case MM_DetectingInductance:// 退出电机电感检测模式
        ret = DetectingInductance(&motor, 0, true);	// 获取电感检测结果并初始化检测参数
        if(ret == 0)
        {/// 电感检测未完成
            CheckMotorInfoVality(&motor);	// 检测电机信息有效性
            Log_Printf("Motor inductance detection interrupted\n");
        }
        else if(ret == 1)
        {/// 电感检测完成
            if(motor.ErrorInfo == Error_InductanceError)
            {
                motor.ErrorInfo = Error_Null;
            }
            CheckMotorInfoVality(&motor);	// 检测电机信息有效性
            UpdatePIDInfo(&motor);	// 更新PID参数
            Log_Printf("DetectingInductance-Success\nInductance:%.6f\n", motor.Inductance);
        }
        else
        {/// 电感检测未知错误
            motor.ErrorInfo = Error_InductanceError;
            Log_Printf("DetectingInductance-Unknown error\n");
        }
        break;

    case MM_EncoderCalibration:	// 退出编码器校准模式
        ret = EncoderOffsetCalibration(&motor, true);	// 编码器校准
        if(ret == 0)
        {
            CheckMotorInfoVality(&motor);	// 检测电机信息有效性
            Log_Printf("EncoderOffsetCalibration-Exit midway\n");
        }
        else if(ret == 1)
        {
            if(motor.ErrorInfo == Error_PolePairsError
                || motor.ErrorInfo <= Error_EncoderOffsetError)
            {
                motor.ErrorInfo = Error_Null;
            }
            CheckMotorInfoVality(&motor);	// 检测电机信息有效性
            Log_Printf("EncoderOffsetCalibration-Success\nDirection:%s\nOffsetCount:%d\nPolePairs:%d\n", motor.Direction == 1 ? "CW" : "CCW", Encoder.OffsetCount, motor.PolePairs);
        }
        else if(ret == -1)
        {/// 编码器偏置错误
            motor.ErrorInfo = Error_EncoderOffsetError;
            Log_Printf("EncoderOffsetCalibration-EncoderError\n");
        }
        else if(ret == -2)
        {/// 极对数错误
            motor.ErrorInfo = Error_PolePairsError;
            Log_Printf("EncoderOffsetCalibration-PolePairs error\nPolePairs:%d\n", motor.PolePairs);
        }
        else
        {
            motor.ErrorInfo = Error_EncoderOffsetError;
            Log_Printf("EncoderOffsetCalibration-Unknown error\n");
        }
        break;

    case MM_OpenLoopVF:
        motor.OpenLoopTargetAngle_VF = 0;
        motor.AxisTargetSpeed = 0.0F;	// 目标速度清零
        motor.TargetCurrent = 0.0F;
        break;

    case MM_OpenLoopIF:
        motor.OpenLoopTargetAngle_IF = 0;
        motor.AxisTargetSpeed = 0.0F;	// 目标速度清零
        motor.TargetCurrent = 0.0F;
        break;

    case MM_AnticoggingCalibration:	// 退出抗齿槽力矩校准模式
        ret = AnticoggingCalibration(&motor, true);
        if(ret == 0)
        {
            motor.AnticoggingCalibratedFlag = false;
            Log_Printf("AnticoggingCalibration-Exit midway\n");
        }
        else if(ret == 1)
        {
            motor.AnticoggingCalibratedFlag = true;
            Log_Printf("AnticoggingCalibration-Success\n");
        }
        else if(ret == -1)
        {
            Log_Printf("AnticoggingCalibration-Overtime\n");
        }
        else
        {
            Log_Printf("AnticoggingCalibration-Unknown error\n");
        }
        break;

    case MM_PositionControl:	// 退出位置环控制模式
        motor.PIDInfoPosition.integral = 0.0F;	// 位置环积分清零
        motor.PIDInfoPosition.lastError = 0.0F;	// 位置环上一次误差清零
        motor.PIDInfoPosition.lastOutput = 0.0F;	// 位置环上一次输出清零
        motor.AxisTargetAngle = motor.AxisAccAngle;	// 目标位置为当前位置
        break;

    case MM_SpeedControl:	// 退出速度环控制模式
        motor.PIDInfoSpeed.integral = 0.0F;	// 速度环积分清零
        motor.PIDInfoSpeed.lastError = 0.0F;	// 速度环上一次误差清零
        motor.PIDInfoSpeed.lastOutput = 0.0F;	// 速度环上一次输出清零
        motor.AxisTargetSpeed = 0.0F;	// 目标速度清零
        break;

    case MM_CurrentControl:	// 退出电流环控制模式
        motor.PIDInfoIQ.integral = 0.0F;	// q轴电流环积分清零
        motor.PIDInfoIQ.lastError = 0.0F;	// q轴电流环上一次误差清零
        motor.PIDInfoIQ.lastOutput = 0.0F;	// q轴电流环上一次输出清零
        motor.PIDInfoID.integral = 0.0F;	// d轴电流环积分清零
        motor.PIDInfoID.lastError = 0.0F;	// d轴电流环上一次误差清零
        motor.PIDInfoID.lastOutput = 0.0F;	// d轴电流环上一次输出清零
        motor.TargetCurrent = 0.0F;	// 目标电流清零
        break;

    case MM_Error:
        if(motor.ErrorInfo == Error_Null)
            motor.CurMode = MM_NULL;
        break;
    }
    ClosePWM( );	// 关闭PWM
}

/// @brief 进入下一电机模式
static inline void EnterMotorMode(void)
{
    if(motor.CurMode != MM_Error && motor.ErrorInfo != Error_Null)	// 有错误信息但不处于错误模式,则将当前模式改为错误模式
        motor.CurMode = MM_Error;

    switch(motor.NextMode)
    {
    case MM_NULL:
        motor.CurMode = MM_NULL;
        ClosePWM( );
        break;

    case MM_DetectingResistance:	// 进入电机电阻检测模式
        if(motor.CurMode == MM_Error && motor.ErrorInfo != Error_ResistanceError) break;
        Log_Printf("DetectingResistance-Start\n");
        motor.CurMode = MM_DetectingResistance;
        OpenPWM( );	// 开启PWM
        break;

    case MM_DetectingInductance:	// 进入电机电感检测模式
        if(motor.CurMode == MM_Error && motor.ErrorInfo != Error_InductanceError) break;
        Log_Printf("DetectingInductance-Start\n");
        motor.CurMode = MM_DetectingInductance;
        OpenPWM( );	// 开启PWM
        break;

    case MM_EncoderCalibration:	// 进入编码器校准模式
        if(motor.CurMode == MM_Error &&
            !(motor.ErrorInfo == Error_EncoderOffsetError
                || motor.ErrorInfo == Error_PolePairsError
                || motor.ErrorInfo == Error_DirectionError))
            break;
        Log_Printf("EncoderOffsetCalibration-Start\n");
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
        Log_Printf("AnticoggingCalibration-Start\n");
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
}

void ADC0_1_IRQHandler(void)
{//ADC0中断服务函数
    static float current = 0, speed = 0;    // 临时变量
    static int8_t ret = 0;	// 返回值

    if(adc_interrupt_flag_get(ADC1, ADC_INT_FLAG_EOIC) == RESET)
    {/// 出现未知中断
        motor.CurMode = MM_Error;
        motor.ErrorInfo = Error_Unknown;
        ClosePWM( );	// 关闭PWM
        nvic_irq_disable(ADC0_1_IRQn); // 关闭ADC0_1中断
        Log_Error(LogIndex_Error_Unknown);
        return;
    }
    adc_interrupt_flag_clear(ADC1, ADC_INT_FLAG_EOIC);	// 清除ADC中断标志

    if(++InterruptCount >= (FOC_CONTROL_FREQ * 3600)) InterruptCount = 0;   // 中断计数
    GetMotorCurrent(&motor);	// 获取电机U、V、W相电流
    if(motor.ErrorInfo != Error_EncoderReadError)
    {
        if(EncoderUpdateValue( ) < 0)
        {
            ClosePWM( );	// 关闭PWM
            motor.NextMode = MM_Error;
            motor.ErrorInfo = Error_EncoderReadError;
            Log_Error(LogIndex_Error_EncoderRead);
        }
    }
    speed = motor.AxisLimitSpeed;
    LIMIT(speed, -motor.AxisLimitSpeed, motor.AxisLimitSpeed);	// 限制速度范围
    motor.LimitSpeed = fabsf(speed * motor.ReductionRatio);	// 计算限制速度
    motor.TargetSpeed = motor.AxisTargetSpeed * motor.ReductionRatio;	// 计算目标速度
    if(motor.CurMode != MM_AnticoggingCalibration)
        motor.TargetAngle = motor.AxisTargetAngle * motor.ReductionRatio;	// 计算目标位置
    motor.AxisSpeed = Encoder.Speed / motor.ReductionRatio;	// 计算电机轴速度
    motor.AxisAccAngle = Encoder.AccAngle / motor.ReductionRatio;	// 计算电机轴累积位置
    motor.AxisAngle = fmodf(motor.AxisAccAngle, _2PI);	// 计算减速器轴绝对位置
    if(motor.AxisAngle < 0) motor.AxisAngle += _2PI;

    if(motor.CurMode != motor.NextMode)	// 电机模式需要发生改变
    {
        QuitMotorMode( );	// 退出当前电机模式
        EnterMotorMode( );	// 进入下一电机模式
        ret = 0;	// 重置返回值
    }
    switch(motor.CurMode)
    {
    case MM_NULL:
        break;

    case MM_DetectingResistance:	// 检测电机电阻
        ret = DetectingResistance(&motor, motor.MaxCurrent * _1_DIV_3, motor.Udc * _2_DIV_3, false);
        if(ret == 1)	// 电阻检测完成
        {
            motor.NextMode = MM_NULL;
            UpdatePIDInfo(&motor);
        }
        else if(ret < 0)	// 电阻检测错误
            motor.NextMode = MM_Error;
        break;

    case MM_DetectingInductance:	// 检测电机电感
        ret = DetectingInductance(&motor, motor.MaxCurrent * motor.Resistance * _1_DIV_3, false);
        if(ret == 1)	// 电感检测完成
        {
            motor.NextMode = MM_NULL;
            UpdatePIDInfo(&motor);
        }
        else if(ret < 0)	// 电感检测错误
            motor.NextMode = MM_Error;
        break;

    case MM_EncoderCalibration:	// 编码器校准
        ret = EncoderOffsetCalibration(&motor, false);
        if(ret == 1)	// 编码器校准完成
            motor.NextMode = MM_NULL;
        else if(ret < 0)	// 编码器校准错误
            motor.NextMode = MM_NULL;
        break;

    case MM_OpenLoopVF:	// 开环VF控制
        motor.Ud = 0.0F;
        motor.Uq = motor.TargetCurrent;
        motor.OpenLoopTargetAngle_VF += motor.TargetSpeed * FOC_CONTROL_PERIOD * motor.PolePairs;
        motor.Angle = fmodf(motor.OpenLoopTargetAngle_VF, _2PI);	// 设置电机电角度
        fast_sin_cos(motor.Angle, &motor.sinValue, &motor.cosValue); // 计算角度sin,cos值
        ApplyMotorInfo(&motor);	// 将电机信息应用到电机
        break;

    case MM_OpenLoopIF:	// 开环IF控制
        motor.OpenLoopTargetAngle_IF += motor.TargetSpeed * FOC_CONTROL_PERIOD * motor.PolePairs;
        motor.Angle = fmodf(motor.OpenLoopTargetAngle_IF, _2PI);	// 限制在-2PI~2PI之间
        goto CurrentControl;

    case MM_AnticoggingCalibration:	// 抗齿槽力矩校准
        ret = AnticoggingCalibration(&motor, false);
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
        motor.Angle = fmodf(motor.Angle, _2PI);	// 限制在-2PI~2PI之间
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



