#ifndef __SYSTICK_H
#define __SYSTICK_H

#include <stdint.h>

void SystickConfig(void);  // 系统滴答定时器配置
uint64_t GetNowTime(void); // 获取当前系统时间(us)

#endif /* __SYSTICK_H */
