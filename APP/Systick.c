#include "systick.h"
#include "gd32f30x.h"

#define Frequency 10
volatile static uint32_t Systick_time_us = 1000000U / Frequency; // 系统时间(us)

/// @brief 系统滴答定时器配置
void SystickConfig(void)
{
    if(SysTick_Config(SystemCoreClock / Frequency))
    {
        while(1);
    }
    NVIC_SetPriority(SysTick_IRQn, 0x00U);
}

/// @brief 获取当前系统时间(us)
/// @return 当前系统时间(us)
uint64_t GetNowTime(void)
{
    return (Systick_time_us - (SysTick->VAL / (SystemCoreClock / 1000000U)));
}

/// @brief 系统滴答定时器中断服务函数
void SysTick_Handler(void)
{
    Systick_time_us += 1000000U / Frequency; // 时间增加
}
