#include "Time.h"
#include "gd32f30x.h"

static volatile uint8_t InterruptFlag = 0; // 中断标志位
static volatile uint64_t TimePeriodCount = 0;   // 时间周期计数
static uint32_t TimePeriod = 1000;  // 时间调度周期(单位:微秒)
static uint32_t _1us_Clocks = 15;   // 1微秒所需的时钟数

/// @brief 时间初始化
/// @param timeFerq 时间调度频率
void TimeInit(uint32_t timeFerq)
{
    extern uint32_t SystemCoreClock; // 系统时钟频率
    _1us_Clocks = SystemCoreClock / 8 / 1000000UL;
    TimePeriod = 1000000UL / timeFerq;
    SysTick->LOAD = ((SystemCoreClock / 8 / timeFerq) & SysTick_LOAD_RELOAD_Msk) - 1U; // 设置重装载寄存器
    SysTick->VAL = 0; // 清除计数器
    NVIC_SetPriority(SysTick_IRQn, (1UL << __NVIC_PRIO_BITS) - 1UL);
    TimePeriodCount = (SysTick->LOAD / _1us_Clocks) + 1000000U; // 初始化计数器，防止刚启动时溢出
    SysTick->CTRL = SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

/// @brief 获取当前系统时间(单位:微秒)
uint64_t GetNowTime_us(void)
{
    uint64_t time = 0;
    do
    {
        InterruptFlag = 0;
        time = TimePeriodCount - ((SysTick->VAL) / _1us_Clocks);
    } while(InterruptFlag == 1);
    return time;
}

/// @brief 获取当前系统时间(单位:毫秒)
uint64_t GetNowTime_ms(void)
{
    uint64_t time = 0;
    do
    {
        InterruptFlag = 0;
        time = TimePeriodCount - ((SysTick->VAL) / _1us_Clocks);
    } while(InterruptFlag == 1);
    return time / 1000;
}

/// @brief 微秒级延时
void Delay_us(uint32_t xus)
{
    uint64_t StartTime = GetNowTime_us( );
    while(GetNowTime_us( ) - StartTime < xus);
}

/// @brief 毫秒级延时
void Delay_ms(uint32_t xms)
{
    uint64_t StartTime = GetNowTime_us( );
    while(GetNowTime_us( ) - StartTime < xms * 1000);
}

/// @brief 秒级延时
void Delay_s(uint32_t xs)
{
    while(xs--) Delay_ms(1000);
}

/// @brief 系统滴答定时器中断服务函数
void SysTick_Handler(void)
{
    InterruptFlag = 1;
    TimePeriodCount += TimePeriod;   // 增加时间周期计数
    SysTick->VAL = 0; // 清除计数器
}
