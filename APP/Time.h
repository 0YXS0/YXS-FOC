#ifndef __TIME_H
#define __TIME_H

#include <stdint.h>

void TimeInit(uint32_t timeFreq);
uint64_t GetNowTime_us(void);
uint64_t GetNowTime_ms(void);
void Delay_us(uint32_t xus);
void Delay_ms(uint32_t xms);
void Delay_s(uint32_t xs);

#endif /* __TIME_H */