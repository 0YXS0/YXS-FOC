# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

YXS-FOC 是基于 GD32F30x (Cortex-M4F, 120MHz) 的 FOC 电机控制固件，支持编码器方式的电流/速度/位置三环控制。

## 构建与烧录

本项目使用 VS Code + **EIDE (Embedded IDE)** 扩展构建，编译器为 ARMCC (Keil) 或 ARMClang。

- **Keil 工程**: `Project/YXS-FOC.uvprojx`
- **EIDE 输出目录**: `Project/build/Keil/`
- **EIDE 环境配置**: `Project/.eide/env.ini`（当前对应 Test 配置）

VS Code 任务 (`Ctrl+Shift+B`):
- `build` / `rebuild` — 编译/重新编译
- `flash` — 烧录
- `build and flash` — 编译并烧录
- `clean` — 清理

`.gitignore` 已忽略 `build/`、`.eide/`、`.vscode/` 等生成目录。

## 代码架构

### 入口与主循环 — `User/main.c`
- `main()` 初始化外设后进入后台主循环，处理: 电压监测、CAN 心跳、调试打印、任务调度、串口协议解析（LwPKT 封包 + LwSHELL 命令）、数据流上报
- **FOC 控制完全在中断中执行** — `ADC0_1_IRQHandler()` 以 20kHz 频率运行 (PWM 中央对齐模式)，抢占优先级 0，响应优先级 1
- SysTick 中断优先级为最低 (15)，仅用于时间基准和延迟

### FOC 核心 — `APP/Motor.c` / `APP/Motor.h`
- 9 种工作模式: `MM_NULL`(0) → `MM_DetectingResistance`(1) → `MM_DetectingInductance`(2) → `MM_EncoderCalibration`(3) → `MM_AnticoggingCalibration`(4) → `MM_CurrentControl`(5) → `MM_SpeedControl`(6) → `MM_PositionControl`(7) → `MM_OpenLoopVF`(8) / `MM_OpenLoopIF`(9)，错误状态 `MM_Error`(0xFF)
- Clarke/Park 变换及逆变换、SVPWM (7段式)
- 电阻检测: 注入直流电压 6 秒，积分电流误差 (`DETECTINGRESISTANCE_KI` = 20.0)
- 电感检测: 注入交变电压，测量 di/dt

### 编码器 — `APP/Encoder.c` / `APP/Encoder.h`
- 默认使用 AS5047P (SPI, 14位, 0-16383 CPR)，含 PLL 速度估计和角度插值
- 备用 AS5600 (I2C)，当前已注释掉，通过 `GetEncoderRawCount()` 内联函数切换
- PLL 带宽默认 1000Hz，速度输出经滑动平均滤波
- `Encoder_DT` = `FOC_CONTROL_PERIOD` (50us)，编码器更新与 FOC 同频

### 控制环 — `APP/PID.c` / `APP/PID.h`
- 位置式 PID (带积分抗饱和) + 增量式 PID
- 级联结构: 位置环 → 速度环 → 电流环 (Id/Iq 独立，内环最快 20kHz)

### 外设驱动层
- **ADC** (`APP/ADC.c`): ADC0 + DMA0 循环采样，采集 U/W 相电流（经 20x 放大、5mΩ 采样电阻、1.2V 内部参考）、母线电压和温度。电流经一阶互补滤波，电压经滑动平均滤波
- **SPI** (`APP/SPI.c`): SPI0 驱动 AS5047P 编码器
- **I2C** (`APP/I2C.c`): I2C0 驱动 AS5600（备用编码器方案）
- **Timer** (`APP/Timer.c`): PWM 中央对齐模式，TIMER0_CH0/1/2 输出三路互补 PWM
- **Flash** (`APP/Flash.c`): Bank0 页擦除(2KB/页)、半字/字写入。配置区 `0x0803B000` 起，抗齿槽表 `0x0803B800` 起

### 通信 — 双协议栈

**串口** (`APP/USART.c`):
- USART1 + DMA (TX/RX 环形缓冲区)。LwPKT 封包 + LwSHELL 命令行 + JustFloat 实时数据流(0x0F-0x11) + 变量读写(0x05-0x0E) + 长数据读写(0x0B-0x0C/0x12-0x13) + Bootloader(0x16-0x2A)
- 帧格式: `0xAA | From | To | SeqID | Cmd | Len | Data | CRC8 | 0x55`，CRC-8 多项式 0x07
- 完整协议定义见 `Doc/YXS-FOC：串口通信协议.md`

**CAN** (`APP/CAN.c`):
- CAN0, 标准帧 11位ID，编码: `(MotorID << 6) | CommandCode`
- 命令码（参照 `User/Command.h` 中的 `CanCommand` 枚举）:
  - `0x00` 心跳帧（数据帧: 模式+数据+警告+错误，默认周期 10ms）
  - `0x01` 设置电机模式, `0x02` 设目标位置, `0x03` 设目标速度
  - `0x04` 设目标电流, `0x05` 设速度和电流限制, `0x06` 保存配置
  - `0x07` 设置心跳周期, `0x08` 开启抗齿槽力矩补偿
  - `0x1D` 板载4P接口模式切换, `0x1E` 读取数据, `0x1F` 返回数据
- **注意**: `Doc/YXS-FOC：CAN协议.md` 中的命令码与 `Command.h` 代码不一致，以代码为准
- 完整协议定义见 `Doc/YXS-FOC：CAN协议.md`

### LwSHELL 命令 (`User/Command.c`)
串口控制台支持以下命令（定义在 `CmdTable`，使用 `VARINFO_REGISTER` 注册变量）:
- `getVer` — 获取固件版本
- `reboot` — 重启系统（需魔数 0x52455354）
- `updateConfig` — 固化配置到 Flash
- `getVar` / `setVar` — 读写变量（变量表通过 `VARINFO_REGISTER` 宏注册）
- `getInfo` / `listVar` / `listCmd` — 查看信息
- `calRes` / `calInd` / `calEnc` / `calCog` — 参数检测
- 完整命令列表见 `Doc/YXS-FOC：Shell命令.md`

### 辅助模块
- `APP/TaskQueue.c`: 简易任务调度器 (函数指针环形队列)
- `APP/Log.c`: Flash 日志系统，分级 (Debug/Info/Warn/Error/Critical)，2 字节编码
- `APP/Filter.c`: 一阶互补/滑动平均/限幅平均/中值/卡尔曼滤波器
- `APP/Time.c`: SysTick 系统时间 (us/ms 精度)，`TimeInit(1)` 以 1kHz 为基准
- `APP/define.h`: 通用宏 — `ABS`, `MIN`, `MAX`, `LIMIT`, `ALIGN2`, `ALIGN4`，自定义 `bool` 类型、`CW`/`CCW` 方向枚举
- `APP/fast_sin.h`: 多项式快速正余弦近似 (无 math.h 依赖)，用于 FOC 变换

### 第三方库 (`APP/` 下)
- **LwRB** (`lwrb/`): 轻量级环形缓冲区，用于 USART DMA 数据缓冲
- **LwPKT** (`lwpkt/`): 轻量级封包协议，在 LwRB 之上实现帧同步和 CRC 校验
- **LwSHELL** (`lwshell/`): 轻量级命令行 Shell，解析串口命令
- **lwprintf** (`lwprintf/`): 轻量级 printf（现已不使用，被 MMPrintf 替代）

## 关键配置

- `FOC_CONTROL_FREQ` = 20000Hz (PWM 中央对齐: 120MHz / 3 / 2 / 1000)
- `TIMER_PERIOD` = 1000, `TIMER_PRESCALER` = 3
- NVIC 中断分组: `NVIC_PRIGROUP_PRE2_SUB2` (2位抢占, 2位响应)；FOC 中断 ADC0_1 抢占优先级 0/响应 1；SysTick 优先级最低 15
- 系统配置 `SystemConfigInfo` 为 packed 结构体，存储在 Flash `0x0803B000` (`CONFIG_CHANGED_FLAG_ADDR`)，实际数据从 `0x0803B001` 开始。`0x0803B000` 存 Byte 标志: 0=已有配置, 非0=未配置
- 抗齿槽补偿表: 4096 个 float (`ANTICOGGING_TABLE_NUM`)，存储在 Flash `0x0803B800`
- Flash 页大小: 2KB (`FLASH_BANK0_PAGE_SIZE`)
- 固件版本号定义在 `User/main.h`

## 通信协议文档

协议细节不在本文件中展开，详见:
- `Doc/YXS-FOC：串口通信协议.md` — 串口帧格式、命令字(0x00-0x2A)、变量索引表(0-69)、Bootloader 协议、CRC 参数
- `Doc/YXS-FOC：CAN协议.md` — CAN ID 编码、命令码、帧格式（⚠ 命令码与代码不一致，以 `User/Command.h` 为准）
- `Doc/YXS-FOC：Shell命令.md` — LwSHELL 命令列表

## 注意事项

- **栈空间紧张**: lwprintf 因栈溢出已被移除，改用 `APP/Printf.c` 中的 MMPrintf。修改代码时注意栈使用，避免大数组局部变量和深度递归
- **中断数据竞争**: Time 系统曾因中断竞争导致时间获取错误 (已修复)。访问被中断共享的变量时需注意——FOC 在 ADC0_1 ISR 中运行，可抢占主循环但不会被 SysTick 抢占
- **代码风格**: `.clang-format` 位于 `Project/.clang-format`，基于 Microsoft 风格
- **无 math.h 依赖**: FOC 中正余弦计算使用 `APP/fast_sin.h` 的多项式逼近，不链接标准数学库
- **CAN 协议代码与文档不一致**: `Doc/YXS-FOC：CAN协议.md` 中 CAN 命令码（如 0x03=设置模式）与 `User/Command.h` 实际枚举值（0x01=设置模式）存在偏差。修改 CAN 协议时以 `Command.h` 中的 `CanCommand` 枚举为准
