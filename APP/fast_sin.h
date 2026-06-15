//
// Created by czt on 2023/1/30.
//
// https://github.com/chenzt2020/foc_learning/tree/main/3.fast_sin

#ifndef __FAST_SIN_H
#define __FAST_SIN_H

#define M_PI (3.1415926F)

// lolremez --float --degree 5 --range "1e-50:pi*pi"
// "(sin(sqrt(x))-sqrt(x))/(x*sqrt(x))" "1/(x*sqrt(x))"
// Estimated max error: 1.455468e-9
static inline float f1(float x)
{
  float u = 1.3528548e-10f;
  u = u * x + -2.4703144e-08f;
  u = u * x + 2.7532926e-06f;
  u = u * x + -0.00019840381f;
  u = u * x + 0.0083333179f;
  return u * x + -0.16666666f;
}
// lolremez --float --degree 5 --range "1e-50:pi*pi" "(cos(sqrt(x))-1)/x"
// "1/x"
// Estimated max error: 1.1846383e-8
static inline float f2(float x)
{
  float u = 1.7290616e-09f;
  u = u * x + -2.7093486e-07f;
  u = u * x + 2.4771643e-05f;
  u = u * x + -0.0013887906f;
  u = u * x + 0.041666519f;
  return u * x + -0.49999991f;
}
static inline float fast_sin(float x)
{
  // si = (int)(x / pi)
  int si = (int)(x * 0.31830988f);
  x = x - (float)si * M_PI;
  if(si & 1)
  {
    x = x > 0.0f ? x - M_PI : x + M_PI;
  }
  return x + x * x * x * f1(x * x);
}
static inline float fast_cos(float x)
{
  // si = (int)(x / pi)
  int si = (int)(x * 0.31830988f);
  x = x - (float)si * M_PI;
  if(si & 1)
  {
    x = x > 0.0f ? x - M_PI : x + M_PI;
  }
  return 1.0f + x * x * f2(x * x);
}
static inline void fast_sin_cos(float x, float* sin_x, float* cos_x)
{
  // si = (int)(x / pi)
  int si = (int)(x * 0.31830988f);
  x = x - (float)si * M_PI;
  if(si & 1)
  {
    x = x > 0.0f ? x - M_PI : x + M_PI;
  }
  *sin_x = x + x * x * x * f1(x * x);
  *cos_x = 1.0f + x * x * f2(x * x);
}

/// @brief 快速浮点取模 (整数截断归约，替代标准库 fmodf)
/// @param x 被除数
/// @param y 除数
/// @return x - trunc(x/y) * y，符号与 x 相同
static inline float fmodf_fast(float x, float y)
{
  return x - (float)((int)(x / y)) * y;
}

#endif // __FAST_SIN_H
