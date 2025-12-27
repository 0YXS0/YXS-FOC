#include "systick.h"
#include "gd32f30x.h"

#define Frequency 10    // 系统滴答定时器频率(单位:Hz)
static volatile uint32_t Systick_time_us = 1000000U / Frequency; // 系统时间(us)

/// @brief 系统滴答定时器配置
void SystickConfig(void)
{
    if(SysTick_Config(SystemCoreClock / Frequency))
    {
        while(1);
    }
}

/// @brief 获取当前系统时间(us)
/// @return 当前系统时间(us)
inline uint64_t GetNowTime(void)
{
    return (Systick_time_us - (SysTick->VAL / (SystemCoreClock / 1000000U)));
}

/// @brief 系统滴答定时器中断服务函数
void SysTick_Handler(void)
{
    Systick_time_us += 1000000U / Frequency; // 时间增加
}
