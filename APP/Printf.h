#ifndef __PRINTF_H
#define __PRINTF_H

#include <stdarg.h>  //可变参数头文件

void Printf(const char* fmt, ...);
void PrintfLazy(const char* fmt, ...);
int vsprintf(char* buf, const char* fmt, va_list args);
int sprintf(char* buf, const char* fmt, ...);

#endif // !__PRINTF_H
