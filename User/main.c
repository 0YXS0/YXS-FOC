#include "main.h"
#include "math.h"
#include "stdlib.h"
#include "string.h"
#include "gd32f30x.h"
#include "systick.h"
#include "Delay.h"
#include "SPI.h"
#include "Encoder.h"
#include "ADC.h"
#include "Timer.h"
#include "Motor.h"
#include "usart.h"
#include "fast_sin.h"
#include "Flash.h"
#include "MMPrintf.h"
#include "Command.h"
#include "CAN.h"

#define _1_DIV_3 0.33333333F	// 1/3
#define _2_DIV_3 0.66666666F	// 2/3
#define _PI 3.1415927F	// PI
#define _2PI 6.2831853F	// 2PI
#define CONFIG_CHANGED_FLAG_ADDR FLASH_USER_START_ADDR	// 配置改变标志位地址
#define SYSTEM_CONFIG_INFO_ADDR (CONFIG_CHANGED_FLAG_ADDR + 1)	// 系统配置信息地址
#define ANTICOGING_TABLE_ADDR (FLASH_USER_START_ADDR + FLASH_BANK0_PAGE_SIZE)	// 抗齿槽力矩表地址

volatile SystemConfigInfo const* const SystemInfo = (SystemConfigInfo*)(SYSTEM_CONFIG_INFO_ADDR);	// 系统配置信息存储地址
volatile uint8_t const* const ConfigChangedFlag = (const uint8_t*)(CONFIG_CHANGED_FLAG_ADDR);	// 配置改变标志位(为0代表配置已经被更新过)
static volatile uint32_t InterruptCount = 0;	// 中断计数
volatile uint8_t PrintfConfigInfoFlag = 0;	// 打印配置信息标志位
volatile uint8_t PrintfDebugInfoFlag = 0;	// 打印调试信息标志位
volatile uint8_t HeartbeatFlag = 1;	//心跳是否开启标志
volatile uint8_t HeartbeatCycle = 10;	//心跳周期(单位:ms)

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

/// 从Flash中读取系统配置信息,并更新给电机 
void MotorInfoUpdate(void)
{
	if(*ConfigChangedFlag != 0) return;	// 未进行过配置更新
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

/// 更新Flash中的系统配置信息
void SystemConfigInfoSave(void)
{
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
		.HeartbeatFlag = HeartbeatFlag,
		.HeartbeatCycle = HeartbeatCycle,
	};
	/// 写基本信息到Flash
	size_t size = sizeof(SystemConfigInfo) + 1;	// 字节数
	if(size % 4 != 0) size += 4 - size % 4;	// 4字节对齐
	uint32_t* data = (uint32_t*)malloc(size);	// 分配内存
	data[0] = 0;	// 表示配置已经改变
	memcpy((uint8_t*)data + 1, &info, sizeof(SystemConfigInfo));
	FMCErasePage(FLASH_USER_START_ADDR, FLASH_USER_USE_PAGE_NUM);	// 擦除Flash页
	FMCWriteData(FLASH_USER_START_ADDR, data, size / 4);	// 写入Flash
	/// 将抗齿槽力矩表写入Flash
	FMCWriteData(ANTICOGING_TABLE_ADDR, (uint32_t*)motor.AnticogongTorqueTable, ANTICOGING_TABLE_NUM);

	free(data);	// 释放内存
	MM_printf("SystemConfigInfoSave-Success\n");
}

/// @brief 获取警告信息字符串
char* getWarningStr(WarningType Type)
{
	switch(Type)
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
char* getErrorStr(ErrorType Type)
{
	switch(Type)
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
char* getMotorModeStr(MotorMode mode)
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

/// 打印配置信息
static void PrintfConfigInfo(void)
{
	MM_printf("MotorID:%d\n", motor.MotorID);
	MM_printf("PolePairs:%d\n", motor.PolePairs);
	MM_printf("Direction:%s\n", motor.Direction == CW ? "CW" : (motor.Direction == CCW ? "CCW" : "ERROR"));
	MM_printf("Udc:%.6f\n", motor.Udc);
	MM_printf("Temp:%.6f\n", motor.Temp);
	MM_printf("MotorMode:%s\n", getMotorModeStr(motor.CurMode));
	MM_printf("Resistance:%.6f\n", motor.Resistance);
	MM_printf("Inductance:%.6f\n", motor.Inductance);
	MM_printf("ReductionRatio:%d\n", motor.ReductionRatio);
	MM_printf("MaxCurrent:%.6f\n", motor.MaxCurrent);
	MM_printf("MaxSpeed:%.6f\n", motor.MaxSpeed);
	MM_printf("IsOpenAntiCoggingFlag:%s\n", motor.IsOpenAntiCoggingFlag == 1 ? "YES" : (motor.IsOpenAntiCoggingFlag == 0 ? "NO" : "ERROR"));
	MM_printf("AnticoggingCalibrated:%s\n", motor.AnticoggingCalibratedFlag == 1 ? "YES" : (motor.AnticoggingCalibratedFlag == 0 ? "NO" : "ERROR"));
	MM_printf("EncoderOffset:%d\n", Encoder.OffsetCount);
	MM_printf("CurrentKp:%.6f\n", motor.PIDInfoID.Kp);
	MM_printf("CurrentKi:%.6f\n", motor.PIDInfoID.Ki);
	MM_printf("SpeedKp:%.6f\n", motor.PIDInfoSpeed.Kp);
	MM_printf("SpeedKi:%.6f\n", motor.PIDInfoSpeed.Ki);
	MM_printf("PositionKp:%.6f\n", motor.PIDInfoPosition.Kp);
	MM_printf("PositionKi:%.6f\n", motor.PIDInfoPosition.Ki);
	MM_printf("HeartbeatFlag:%s\n", HeartbeatFlag == 1 ? "YES" : (HeartbeatFlag == 0 ? "NO" : "ERROR"));
	MM_printf("HeartbeatCycle:%d\n", HeartbeatCycle);
	MM_printf("WarningInfo:%s\n", getWarningStr(motor.WarningInfo));
	MM_printf("ErrorInfo:%s\n", getErrorStr(motor.ErrorInfo));
}

int main( )
{
	uint32_t Value = 0;
	nvic_priority_group_set(NVIC_PRIGROUP_PRE2_SUB2);   // 设置中断分组
	SystickConfig( );
	SPI_Config( );	// SPI0配置
	AS5047PInit( );	// AS5047P初始化
	AdcConfig( );	// ADC0配置，对U、V、W相电流和电源电压进行采样
	TimerConfig(TIMER_PRESCALER, TIMER_PERIOD);	// PWM频率(中央对齐模式,频率减半)--(120MHz / 3 / 2 / 1000 = 20kHz)
	Delay_ms(10);	// 延时10ms
	AdcOffsetConfig( );	// 初始化电机U、W相电流和电源电压偏置
	MotorInfoUpdate( );	// 从Flash中读取系统配置信息,并更新给电机
	UpdatePIDInfo(&motor);	// 更新PID参数
	CanConfig(motor.MotorID);	// CAN配置
	UsartConfig( );	// 串口初始化
	motor.LimitCurrent = motor.MaxCurrent;	// 电流限制
	motor.AxisLimitSpeed = motor.MaxSpeed / motor.ReductionRatio;	// 速度限制
	motor.LimitSpeed = motor.MaxSpeed;	// 速度限制
	if(GetEncoderRawCount(&Value) < 0)	// 编码器读取错误
		motor.ErrorInfo = Error_EncoderReadError;
	else
		nvic_irq_enable(ADC0_1_IRQn, 0, 1); // 使能ADC0_1中断
	while(1)
	{
		if(InterruptCount % (FOC_CONTROL_FREQ / 100) == 0)	// 获取电源电压(频率:100Hz)
			GetPowerVoltageAndTemp(&motor.Udc, &motor.Temp);
		CheckMotorInfoVality(&motor);	// 检测电机信息有效性并更新PID参数
		if(HeartbeatFlag == 1 && HeartbeatCycle > 0)	// 心跳是否开启且周期 > 0
			if(InterruptCount % (uint32_t)(HeartbeatCycle / FOC_CONTROL_PERIOD / 1000) == 0)
				canSendHeartbeatFrame( );	// 发送心跳帧

		if(PrintfConfigInfoFlag == 1)
		{/// 打印配置信息
			PrintfConfigInfo( );
			PrintfConfigInfoFlag = 0;
		}

		if(PrintfDebugInfoFlag == 1)
		{/// 打印调试信息
			JustFloatShow(12, motor.Ia, motor.Ib, motor.Ic, motor.TargetCurrent, motor.Iq, motor.Id,
				motor.AxisTargetSpeed, motor.AxisSpeed, motor.AxisTargetAngle, motor.AxisAngle,
				motor.AxisAccAngle, motor.Temp);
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
		ret = DetectingResistance(&motor, 0, 0, True);	// 获取电阻检测结果并初始化检测参数
		if(ret == 0)
		{/// 电阻检测未完成
			CheckMotorInfoVality(&motor);	// 检测电机信息有效性
			MM_printf("Motor resistance detection interrupted\n");
		}
		else if(ret == 1)
		{/// 电阻检测完成
			if(motor.ErrorInfo == Error_ResistanceError)
			{
				motor.ErrorInfo = Error_Null;
			}
			CheckMotorInfoVality(&motor);	// 检测电机信息有效性
			UpdatePIDInfo(&motor);	// 更新PID参数
			MM_printf("DetectingResistance-Success\nResistance:%.6f\n", motor.Resistance);
		}
		else if(ret == -1)
		{/// 电压超过限制
			motor.Resistance = 0.0F;
			motor.ErrorInfo = Error_ResistanceError;
			MM_printf("DetectingResistance-Voltage exceeds the limit\n");
		}
		else if(ret == -2)
		{/// 大电流错误
			motor.Resistance = 0.0F;
			motor.ErrorInfo = Error_ResistanceError;
			MM_printf("DetectingResistance-Large current error\n");
		}
		else
		{/// 电阻检测未知错误
			motor.Resistance = 0.0F;
			motor.ErrorInfo = Error_ResistanceError;
			MM_printf("DetectingResistance-Unknown error\n");
		}
		break;

	case MM_DetectingInductance:// 退出电机电感检测模式
		ret = DetectingInductance(&motor, 0, True);	// 获取电感检测结果并初始化检测参数
		if(ret == 0)
		{/// 电感检测未完成
			CheckMotorInfoVality(&motor);	// 检测电机信息有效性
			MM_printf("Motor inductance detection interrupted\n");
		}
		else if(ret == 1)
		{/// 电感检测完成
			if(motor.ErrorInfo == Error_InductanceError)
			{
				motor.ErrorInfo = Error_Null;
			}
			CheckMotorInfoVality(&motor);	// 检测电机信息有效性
			UpdatePIDInfo(&motor);	// 更新PID参数
			MM_printf("DetectingInductance-Success\nInductance:%.6f\n", motor.Inductance);
		}
		else
		{/// 电感检测未知错误
			motor.ErrorInfo = Error_InductanceError;
			MM_printf("DetectingInductance-Unknown error\n");
		}
		break;

	case MM_EncoderCalibration:	// 退出编码器校准模式
		ret = EncoderOffsetCalibration(&motor, True);	// 编码器校准
		if(ret == 0)
		{
			CheckMotorInfoVality(&motor);	// 检测电机信息有效性
			MM_printf("EncoderOffsetCalibration-Exit midway\n");
		}
		else if(ret == 1)
		{
			if(motor.ErrorInfo == Error_PolePairsError
				|| motor.ErrorInfo <= Error_EncoderOffsetError)
			{
				motor.ErrorInfo = Error_Null;
			}
			CheckMotorInfoVality(&motor);	// 检测电机信息有效性
			MM_printf("EncoderOffsetCalibration-Success\nDirection:%s\nOffsetCount:%d\nPolePairs:%d\n", motor.Direction == 1 ? "CW" : "CCW", Encoder.OffsetCount, motor.PolePairs);
		}
		else if(ret == -1)
		{/// 编码器偏置错误
			motor.ErrorInfo = Error_EncoderOffsetError;
			MM_printf("EncoderOffsetCalibration-EncoderError\n");
		}
		else if(ret == -2)
		{/// 极对数错误
			motor.ErrorInfo = Error_PolePairsError;
			MM_printf("EncoderOffsetCalibration-PolePairs error\nPolePairs:%d\n", motor.PolePairs);
		}
		else
		{
			motor.ErrorInfo = Error_EncoderOffsetError;
			MM_printf("EncoderOffsetCalibration-Unknown error\n");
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
		ret = AnticoggingCalibration(&motor, True);
		if(ret == 0)
		{
			motor.AnticoggingCalibratedFlag = False;
			MM_printf("AnticoggingCalibration-Exit midway\n");
		}
		else if(ret == 1)
		{
			motor.AnticoggingCalibratedFlag = True;
			MM_printf("AnticoggingCalibration-Success\n");
		}
		else if(ret == -1)
		{
			MM_printf("AnticoggingCalibration-Overtime\n");
		}
		else
		{
			MM_printf("AnticoggingCalibration-Unknown error\n");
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
		MM_printf("DetectingResistance-Start\n");
		motor.CurMode = MM_DetectingResistance;
		OpenPWM( );	// 开启PWM
		break;

	case MM_DetectingInductance:	// 进入电机电感检测模式
		if(motor.CurMode == MM_Error && motor.ErrorInfo != Error_InductanceError) break;
		MM_printf("DetectingInductance-Start\n");
		motor.CurMode = MM_DetectingInductance;
		OpenPWM( );	// 开启PWM
		break;

	case MM_EncoderCalibration:	// 进入编码器校准模式
		if(motor.CurMode == MM_Error &&
			!(motor.ErrorInfo == Error_EncoderOffsetError
				|| motor.ErrorInfo == Error_PolePairsError
				|| motor.ErrorInfo == Error_DirectionError))
			break;
		MM_printf("EncoderOffsetCalibration-Start\n");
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
		MM_printf("AnticoggingCalibration-Start\n");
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
	static float current = 0, speed = 0;	// 临时变量
	static int8_t ret = 0;	// 返回值

	if(adc_interrupt_flag_get(ADC1, ADC_INT_FLAG_EOIC) == RESET)
	{/// 出现未知中断
		motor.CurMode = MM_Error;
		motor.ErrorInfo = Error_Unknown;
		ClosePWM( );	// 关闭PWM
		nvic_irq_disable(ADC0_1_IRQn); // 关闭ADC0_1中断
		return;
	}
	adc_interrupt_flag_clear(ADC1, ADC_INT_FLAG_EOIC);	// 清除ADC中断标志

	if(InterruptCount++ > FOC_CONTROL_FREQ) InterruptCount = 0;	// 中断计数
	GetMotorCurrent(&motor);	// 获取电机U、V、W相电流
	if(motor.ErrorInfo != Error_EncoderReadError)
	{
		if(EncoderUpdateValue( ) < 0)
		{
			ClosePWM( );	// 关闭PWM
			motor.NextMode = MM_Error;
			motor.ErrorInfo = Error_EncoderReadError;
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
		ret = DetectingResistance(&motor, motor.MaxCurrent * _1_DIV_3, motor.Udc * _2_DIV_3, False);
		if(ret == 1)	// 电阻检测完成
		{
			motor.NextMode = MM_NULL;
			UpdatePIDInfo(&motor);
		}
		else if(ret < 0)	// 电阻检测错误
			motor.NextMode = MM_Error;
		break;

	case MM_DetectingInductance:	// 检测电机电感
		ret = DetectingInductance(&motor, motor.MaxCurrent * motor.Resistance * _1_DIV_3, False);
		if(ret == 1)	// 电感检测完成
		{
			motor.NextMode = MM_NULL;
			UpdatePIDInfo(&motor);
		}
		else if(ret < 0)	// 电感检测错误
			motor.NextMode = MM_Error;
		break;

	case MM_EncoderCalibration:	// 编码器校准
		ret = EncoderOffsetCalibration(&motor, False);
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
		ret = AnticoggingCalibration(&motor, False);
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
		if(motor.IsOpenAntiCoggingFlag == 1 && \
			motor.AnticoggingCalibratedFlag == 1 && \
			motor.CurMode != MM_AnticoggingCalibration)
		{// 抗齿槽力矩补偿
			current = motor.TargetCurrent + \
				motor.AnticogongTorqueTable[(uint32_t)floorf((float)Encoder.RawCount / ANTICOGING_INCREMENT)];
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



