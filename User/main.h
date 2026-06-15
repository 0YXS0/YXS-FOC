#ifndef __MAIN_H
#define __MAIN_H

#include <stdint.h>
#include "define.h"

/// 定义系统信息
#define TIMER_PRESCALER 3  // 定时器预分频数
#define TIMER_PERIOD 1000  // 定时器周期
#define FOC_CONTROL_FREQ 20000	// FOC控制频率 = PWM频率(中央对齐模式,频率减半)(120MHz / 3 / 2 / 1000 = 20kHz)
#define FOC_CONTROL_PERIOD (1.0F / FOC_CONTROL_FREQ)    // FOC控制周期
#define CONFIG_CHANGED_FLAG_ADDR (0x0803B000)   // 配置改变标志位地址
#define SYSTEM_CONFIG_INFO_ADDR (CONFIG_CHANGED_FLAG_ADDR + 1)  // 系统配置信息地址
#define ANTICOGING_TABLE_ADDR (0x0803B800)  // 抗齿槽力矩表地址
#define MCU_UID_ADDR (0x1FFFF7E8)            // GD32F30x 96位唯一ID基址

// 定义编码器信息
#define ENCODER_PULSE 16383	// 编码器最大计数值(2^n-1)(n代表编码器位数)
#define ANTICOGING_TABLE_NUM 4096	// 抗齿槽力矩表大小(<=4096)
_Static_assert(ANTICOGING_TABLE_NUM <= 4096, "ANTICOGING_TABLE_NUM must be less than or equal to 4096");
#define ANTICOGING_INCREMENT (int8_t)((ENCODER_PULSE + 1) / ANTICOGING_TABLE_NUM)	// 抗齿槽力矩对应位置增量
#define Encoder_DT FOC_CONTROL_PERIOD // 编码器数值更新周期

// 定义检测信息
#define MAX_POLEPAIRS 30    // 极对数最大值
#define DETECTINGRESISTANCE_KI 20.0F    // 检测电机电阻积分增益 

/* 警告标志 (位掩码，可同时存在多个) */
typedef union _WarningFlags
{
    uint16_t us;
    struct
    {
        uint16_t PowerLowVoltage : 1;   // bit 0: 电源电压过低
        uint16_t TemperatureHigh : 1;   // bit 1: 温度过高
        uint16_t OverCurrent : 1;       // bit 2: 过流
        uint16_t PowerHighVoltage : 1;  // bit 3: 电源电压过高
        uint16_t PhaseImbalance : 1;    // bit 4: 相电流不平衡
        uint16_t reserved : 11;         // bits 5-15
    } bits;
} WarningFlags_t;

/* 错误标志 (位掩码，可同时存在多个) */
typedef union _ErrorFlags
{
    uint16_t us;
    struct
    {
        uint16_t EncoderRead : 1;       // bit 0: 编码器读取错误
        uint16_t PowerLowVoltage : 1;   // bit 1: 电源电压过低
        uint16_t PowerHighVoltage : 1;  // bit 2: 电源电压过高
        uint16_t PolePairs : 1;         // bit 3: 极对数错误
        uint16_t Resistance : 1;        // bit 4: 电阻错误
        uint16_t Inductance : 1;        // bit 5: 电感错误
        uint16_t EncoderOffset : 1;     // bit 6: 编码器偏置错误
        uint16_t Direction : 1;         // bit 7: 方向错误
        uint16_t OverCurrent : 1;       // bit 8: 过流
        uint16_t TemperatureHigh : 1;   // bit 9: 温度过高
        uint16_t reserved : 6;          // bits 10-15
    } bits;
} ErrorFlags_t;

/* 迟滞计数器 */
typedef struct _Hysteresis
{
    uint8_t count;      // 当前计数值
    uint8_t state;      // 0=正常, 1=异常
} Hysteresis_t;

/* 错误检测上下文 */
typedef struct _ErrorMonitor
{
    Hysteresis_t power_low;     // 低压错误迟滞
    Hysteresis_t power_high;    // 高压错误迟滞
    Hysteresis_t temp_high;     // 高温错误迟滞
    Hysteresis_t overcurrent;   // 过流错误迟滞
    Hysteresis_t warn_power_low;    // 低压警告迟滞
    Hysteresis_t warn_power_high;   // 高压警告迟滞
    Hysteresis_t warn_temp_high;    // 高温警告迟滞
    Hysteresis_t warn_overcurrent;  // 过流警告迟滞
    uint16_t static_check_counter;  // 静态参数检测间隔计数器
} ErrorMonitor_t;

/* 运行时异常阈值 */
#define ERR_VOLTAGE_LOW                 11.10f  // 低压错误阈值 (V)
#define ERR_VOLTAGE_HIGH                16.80f  // 高压错误阈值 (V)
#define WARN_VOLTAGE_HIGH               15.50f  // 高压警告阈值 (V)
#define WARN_VOLTAGE_LOW                11.40f  // 低压警告阈值 (V)
#define ERR_TEMP_HIGH                   65.0f   // 高温错误阈值 (°C)
#define WARN_TEMP_HIGH                  55.0f   // 高温警告阈值 (°C)
#define ERR_OVERCURRENT_FACTOR          1.2f    // 过流错误 = MaxCurrent × 1.2
#define WARN_OVERCURRENT_FACTOR         0.95f   // 过流警告 = MaxCurrent × 0.95
#define HARDWARE_OVERCURRENT_FACTOR     1.5f    // 硬件过流 = MaxCurrent × 1.5 (ISR 逐周期检测)
#define IMBALANCE_FACTOR                0.3f    // 相电流不平衡 = MaxCurrent × 0.3

/* 迟滞计数值 (主循环每轮约 1ms) */
#define HYST_ASSERT_POWER       100     // 电源异常 100ms 后置位
#define HYST_DEASSERT_POWER     200     // 电源正常 200ms 后复位
#define HYST_ASSERT_TEMP        200     // 温度异常 200ms 后置位
#define HYST_DEASSERT_TEMP      500     // 温度正常 500ms 后复位
#define HYST_ASSERT_CURRENT     20      // 过流错误 20ms 后置位
#define HYST_DEASSERT_CURRENT   50      // 过流错误 50ms 后复位
#define HYST_ASSERT_WARN_POWER  300     // 电源警告 300ms 后置位
#define HYST_DEASSERT_WARN_POWER 500    // 电源警告 500ms 后复位
#define HYST_ASSERT_WARN_TEMP   500     // 温度警告 500ms 后置位
#define HYST_DEASSERT_WARN_TEMP 800     // 温度警告 800ms 后复位
#define HYST_ASSERT_WARN_CURRENT 50     // 过流警告 50ms 后置位
#define HYST_DEASSERT_WARN_CURRENT 100  // 过流警告 100ms 后复位
#define HYST_ASSERT_WARN_POWER_HIGH 300 // 高压警告 300ms 后置位
#define HYST_DEASSERT_WARN_POWER_HIGH 500 // 高压警告 500ms 后复位

/* 编码器恢复与看门狗延时 */
#define ENCODER_RETRY_INTERVAL   1000   // 编码器重试间隔 (中断次数，约 50ms)
#define ENCODER_RETRY_SUCCESS_COUNT 10  // 连续成功 N 次后清除错误
#define WDG_FORCE_STOP_DELAY_MS  2000   // 看门狗触发后延时 2000ms 强制停机
#define STATIC_CHECK_INTERVAL    100    // 静态参数检测间隔 (主循环轮数，约 100ms)

#pragma pack(1)
typedef struct
{
    uint8_t MotorID;    //电机ID
    uint8_t PolePairs;  //电机极对数
    int8_t Direction;   //电机转向
    float Resistance;   //电机电阻
    float Inductance;   //电机电感
    int32_t EncoderOffset;  //编码器偏置
    uint8_t MotorMode;	//电机模式
    int16_t ReductionRatio;  // 电机减速箱减速比
    uint8_t IsOpenAntiCoggingFlag;	//是否开启抗齿槽力矩
    uint8_t AnticoggingCalibratedFlag;	//抗齿槽力矩校准标志(1:已校准,0:未校准)
    float MaxCurrent;	//最大电流
    float MaxSpeed;	//最大速度
    float SpeedKp;	//速度环P参数
    float SpeedKi;	//速度环I参数
    float PositionKp;	//位置环P参数
    float PositionKi;	//位置环I参数
    uint8_t HeartbeatFlag;	//心跳是否开启标志
    uint8_t HeartbeatCycle;	//心跳周期(单位:ms)
}SystemConfigInfo;	//系统配置信息
#pragma pack()
extern volatile SystemConfigInfo const* const SystemInfo;

#endif // __MAIN_H


