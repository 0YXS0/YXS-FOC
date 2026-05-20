# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

YXS-FOC 是基于 GD32F30x (Cortex-M4F, 120MHz) 的 FOC 电机控制固件，支持编码器方式的电流/速度/位置三环控制。

## 构建与烧录

本项目使用 VS Code + **EIDE (Embedded IDE)** 扩展构建，编译器为 ARMCC (Keil) 或 ARMClang。

- **Keil 工程**: `Project/YXS-FOC.uvprojx`
- **EIDE 输出目录**: `Project/build/Keil/`

VS Code 任务 (`Ctrl+Shift+B`):
- `build` / `rebuild` — 编译/重新编译
- `flash` — 烧录
- `build and flash` — 编译并烧录
- `clean` — 清理

`.gitignore` 已忽略 `build/`、`.eide/`、`.vscode/` 等生成目录。

## 代码架构

### 入口与主循环 — `User/main.c`
- `main()` 初始化外设后进入后台主循环，处理: 电压监测、CAN 心跳、调试打印、任务调度、串口协议解析
- **FOC 控制完全在中断中执行** — `ADC0_1_IRQHandler()` 以 20kHz 频率运行 (PWM 中央对齐模式)

### FOC 核心 — `APP/Motor.c`
- Clarke/Park 变换及逆变换、SVPWM (7段式)
- 9 种工作模式状态机: Null → 参数检测 (电阻/电感/编码器/抗齿槽) → 电流/速度/位置控制 → VF/IF 开环
- 电阻检测: 注入直流电压 6 秒，积分电流误差
- 电感检测: 注入交变电压，测量 di/dt

### 编码器 — `APP/Encoder.c`
- AS5047P (SPI, 14位, 16383 CPR)，含 PLL 速度估计和角度插值
- PLL 带宽默认 1000Hz，速度输出经滑动平均滤波

### 控制环 — `APP/PID.c`
- 位置式 PID (带积分抗饱和) + 增量式 PID
- 级联结构: 位置环 → 速度环 → 电流环 (内环最快 20kHz)

### 通信
- **CAN** (`APP/CAN.c`): CAN0, 标准帧 11位ID。ID 编码: `(MotorID << 5) | CommandCode`。支持模式控制、参数读写、心跳
- **串口** (`APP/USART.c`): USART1 + DMA。LwPKT 封包 + LwSHELL 命令行 + JustFloat 实时数据协议 (12 个 float/帧)

### 辅助模块
- `APP/TaskQueue.c`: 简易任务调度器 (函数指针环形队列)
- `APP/Log.c`: Flash 日志系统，分级 (Error/Warn/Info/Debug)
- `APP/Flash.c`: Flash 页擦除/写入
- `APP/Filter.c`: 一阶/滑动平均/限幅平均/中值/卡尔曼滤波器
- `APP/Time.c`: SysTick 系统时间 (us/ms 精度)
- `APP/define.h`: 通用宏 — `ABS`, `MIN`, `MAX`, `LIMIT`, `ALIGN2`, `ALIGN4`，自定义 `bool` 类型、`CW`/`CCW` 方向枚举
- `APP/fast_sin.h`: 多项式快速正余弦近似 (无 math.h 依赖)，用于 FOC 变换

### LwSHELL 命令 (`User/Command.c`)
串口控制台支持以下命令:
- `getVer` — 获取固件版本
- `reBoot` — 重启系统
- `updateConfig` — 更新 Flash 配置
- `getVar` / `setVar` — 读写变量 (变量表通过 `VARINFO_REGISTER` 注册)
- `getInfo` / `listVar` / `listCmd` — 查看信息
- `calRes` / `calInd` / `calEnc` / `calCog` — 参数检测

### CAN 协议 (`User/Command.h`)
CAN ID 编码: `(MotorID << 5) | CommandCode`，命令码:
- `0x00` 心跳, `0x01` 设置模式, `0x02` 设目标位置, `0x03` 设目标速度
- `0x04` 设目标电流, `0x05` 设速度和电流限制, `0x06` 保存配置
- `0x1E` 读取数据, `0x1F` 返回数据

## 关键配置

- `FOC_CONTROL_FREQ` = 20000Hz (PWM 中央对齐: 120MHz / 3 / 2 / 1000)
- `TIMER_PERIOD` = 1000, `TIMER_PRESCALER` = 3
- 中断分组: `NVIC_PRIGROUP_PRE2_SUB2` (2位抢占, 2位响应)
- 系统配置 `SystemConfigInfo` 为 packed 结构体，存储在 Flash `0x0803B000` (`CONFIG_CHANGED_FLAG_ADDR`)，实际数据从 `0x0803B001` 开始
- 抗齿槽补偿表: 4096 个 float, 存储在 Flash `0x0803B800`
- `Encoder_DT` = `FOC_CONTROL_PERIOD` (50us)，编码器更新与 FOC 同频

## 注意事项

- **栈空间紧张**: lwprintf 因栈溢出已被移除，改用 `APP/Printf.c` 中的 MMPrintf。修改代码时注意栈使用
- **中断数据竞争**: Time 系统曾因中断竞争导致时间获取错误 (已修复)。访问被中断共享的变量时需注意
- **代码风格**: `.clang-format` 基于 Microsoft 风格
- 固件版本号定义在 `User/main.h`
- **无 math.h 依赖**: FOC 中正余弦计算使用 `APP/fast_sin.h` 的多项式逼近，不链接标准数学库
