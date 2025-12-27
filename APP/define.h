#ifndef __DEFINE_H
#define __DEFINE_H

typedef enum __bool { false = 0, true = 1 }__attribute((packed)) bool;
typedef enum __Direction { CW = 1, CCW = -1 }__attribute((packed)) Direction_t;
#define ABS(x) ((x) > 0 ? (x) : -(x)) // 求绝对值
#define MIN(a, b) ((a) < (b) ? (a) : (b)) // 求最小值
#define MAX(a, b) ((a) > (b) ? (a) : (b)) // 求最大值
#define LIMIT(x, min, max) (x) = (((x) <= (min)) ? (min) : (((x) >= (max)) ? (max) : (x))) // 限幅
#define ALIGN2(x) (((x) + 1) & ~1) // 2字节对齐
#define ALIGN4(x) (((x) + 3) & ~3) // 4字节对齐

#endif // !__DEFINE_H
