# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

YXS-FOC 是基于 GD32F30x (Cortex-M4F, 120MHz) 的 FOC 电机控制固件，支持编码器方式的电流/速度/位置三环控制。

## 构建与烧录

本项目使用 VS Code + **EIDE (Embedded IDE)** 扩展构建，编译器为 ARMClang V6.21 (AC6)。

- **Keil 工程**: `Project/YXS-FOC.uvprojx`
- **EIDE 输出目录**: `Project/build/Keil/`
- **EIDE 环境配置**: `Project/.eide/env.ini`（当前对应 Test 配置）

VS Code 任务 (`Ctrl+Shift+B`):
- `build` / `rebuild` — 编译/重新编译
- `flash` — 烧录
- `build and flash` — 编译并烧录
- `clean` — 清理

VS Code 工作区文件为 `Project/YXS-FOC.code-workspace`，推荐扩展: `cl.eide`、`cortex-debug`、`hex-fmt`。

EIDE 构建配置 (`Project/.eide/eide.yml`):
- **Debug**: `-O0`, C11, `-Werror`
- **Release**: `-O2`, C11, `-Werror`
- 排除文件（这些文件已不在源码树中但仍列在排除列表）: `RingBuffer.c`(仅 Debug)、`Delay.c`、`Systick.c`
- 烧录器: OpenOCD + ST-Link

`.gitignore` 已忽略 `build/`、`.eide/`、`.vscode/`、`DebugConfig/`、`*.uvguix.*`、`*.uvoptx`、`*.code-workspace` 等生成目录和 IDE 配置文件。

## 代码架构

### 入口与主循环 — `User/main.c`
- `main()` 初始化外设后进入后台主循环，处理: 电压监测、CAN 心跳、任务调度、异常监控（`ErrorMonitor_Update`）、串口协议帧解析（`SP_Process`）、数据流上报（`SP_StreamProcess`）、事件通知发送（`SP_FlushEvents`）、缓冲区发送（`UsartFlushBuffer`）、通信看门狗检查（`SP_WatchdogCheck`）
- **FOC 控制完全在中断中执行** — `ADC0_1_IRQHandler()` 以 20kHz 频率运行 (PWM 中央对齐模式)，抢占优先级 0，响应优先级 1
- SysTick 中断优先级为最低 (15)，仅用于时间基准和延迟
- `motor` 为全局 `MotorInfo` 结构体变量，在 `main.c` 中以静态初始值定义，并在 `MotorInfoUpdate()` 中从 Flash 读取持久化配置覆盖

### FOC 核心 — `APP/Motor.c` / `APP/Motor.h`
- 10 种工作模式枚举值: `MM_NULL`(0) → `MM_DetectingResistance`(1) → `MM_DetectingInductance`(2) → `MM_EncoderCalibration`(3) → `MM_AnticoggingCalibration`(4) → `MM_CurrentControl`(5) → `MM_SpeedControl`(6) → `MM_PositionControl`(7) → `MM_OpenLoopVF`(8) → `MM_OpenLoopIF`(9)，错误状态 `MM_Error`(0xFF)
- 模式切换在中断中完成: `QuitMotorMode()` → `EnterMotorMode()`，通过 `NextMode` 字段触发
- Clarke/Park 变换及逆变换、SVPWM (7段式)
- 电阻检测: 注入直流电压（最大占空比 2/3），积分电流误差 (`DETECTINGRESISTANCE_KI` = 20.0)
- 电感检测: 注入交变电压，测量 di/dt
- 抗齿槽力矩补偿: 在电流环中根据编码器原始位置查表（4096 点），叠加到目标电流
- 位置环/速度环以 2kHz 运行（`InterruptCount % 10 == 0`），电流环以 20kHz 全速运行。控制环级联采用 fall-through 结构（Position → Speed → Current）

### 编码器 — `APP/Encoder.c` / `APP/Encoder.h`
- 默认使用 AS5047P (`APP/AS5047P.c`, SPI, 14位, 0-16383 CPR)，含 PLL 速度估计和角度插值
- 备用 AS5600 (`APP/AS5600.c`, I2C)，当前已注释掉，通过 `GetEncoderRawCount()` 内联函数切换
- PLL 带宽默认 1000Hz，速度输出经滑动平均滤波
- `Encoder_DT` = `FOC_CONTROL_PERIOD` (50us)，编码器更新与 FOC 同频
- `EncoderOffsetCalibration()` 在 ISR 中执行，同时检测极对数和方向（通过开环旋转一周测量电角度与机械角度的关系）

### 控制环 — `APP/PID.c` / `APP/PID.h`
- 位置式 PID (`PIDInfo`，带积分抗饱和 `maxIntegral` + 输出限幅 `maxOutput`) + 增量式 PID (`IncPIDInfo`)。抗饱和采用条件积分策略：当 `|lastOutput| > maxOutput * 2/3` 时仅累加反向偏差
- 级联结构: 位置环(2kHz) → 速度环(2kHz) → 电流环 Id/Iq 独立(20kHz)
- PID 参数可从 Flash 配置加载，也可通过串口协议在线修改

### 外设驱动层
- **ADC** (`APP/ADC.c`): ADC0 规则组 + DMA 循环采样，采集 U/W 相电流（经 20x 放大、5mΩ 采样电阻、1.2V 内部参考）、母线电压和温度。ADC1 注入组，由 TIMER0_CH3 上升沿触发同步采样。电流经一阶互补滤波，电压经滑动平均滤波。温度通过 NTC3950 (10k) 热敏电阻查表法计算。上电时调用 `AdcOffsetConfig()` 采样 1000 次取平均作为零电流偏置
- **SPI** (`APP/SPI.c`): SPI0 驱动 AS5047P 编码器
- **I2C** (`APP/I2C.c`): I2C0 驱动 AS5600（备用编码器方案）
- **Timer** (`APP/Timer.c`): PWM 中央对齐模式，TIMER0_CH0/1/2 输出三路互补 PWM，TIMER0_CH3 固定占空比用于触发 ADC1 注入组转换
- **Flash** (`APP/Flash.c`): Bank0 页擦除(2KB/页)、半字/字写入，含 `FMCErasePages`/`FMCWriteBytes`/`FMCWriteWords` 批量接口

### 通信 — 双协议栈

**串口** (`APP/USART.c` + `APP/SerialProtocol.c` + `APP/CRC8.c`):
- USART1 波特率 1152000 (1.152Mbps)，DMA (TX/RX 环形缓冲区，基于 `lwrb`)。协议栈由 `SerialProtocol` 模块统一处理（替代了早期的 LwPKT+LwSHELL+JustFloat 多模块组合）
- 帧格式: `0xAA | From | To | SeqID | Cmd | Len | Data | CRC8 | 0x55`，CRC-8 多项式 0x07
- 协议上下文 `SP_Context_t` 集成在 `MotorInfo.sp` 中，`SP_Process()` 在主循环中逐字节驱动帧解析状态机
- 支持的命令（`User/Command.c` 中的 `sp_cmd_table`，按 cmd 升序排列供二分查找）:
  - `0x00` 紧急停止, `0x01` UID 定位写入, `0x03` 配置固化到 Flash, `0x05` 批量变量写入
  - `0x07` 系统复位（魔数 0x52455354）, `0x09` 设备发现（随机延迟防碰撞）
  - `0x0B` 长数据读取(248B/片), `0x0D` 批量变量读取
  - `0x0F` 数据流配置, `0x12` 长数据写入(243B/片), `0x14` 批量变量读取
  - `0x1F` 事件通知配置, `0x21` Ping
  - Bootloader 命令 0x16-0x2A（协议定义完整，实现状态视版本而定）
- 变量映射表 `sp_var_map`（索引 0-68）直接映射 `MotorInfo` 结构体字段偏移，支持自定义读写函数（如 `spv_read_sysconfig` 读取 Flash 中的 `SystemConfigInfo`、`spv_read_logs` 读取日志数据）
- `SP_RegisterAppCommands()` 同时注册变量映射表、命令表、应用层回调（状态标志、看门狗触发、时间戳）
- 事件通知系统: `SP_EventNotify()` 在 ISR 中写入事件到 16 槽位环形缓冲区，`SP_FlushEvents()` 在主循环中发送。事件码: `SP_EVENT_MODE_SWITCH`、`SP_EVENT_DET`、`SP_EVENT_WARN`、`SP_EVENT_ERR`、`SP_EVENT_BL_STATUS`、`SP_EVENT_WDG_TIMEOUT`、`SP_EVENT_SYS_READY`
- 调试输出: `APP/USART.c` 提供 JustFloat 协议（`JustFloatShow`），兼容 VOFA+ 上位机实时数据波形显示
- 完整协议定义见 `Doc/YXS-FOC：串口通信协议.md`

**CAN** (`APP/CAN.c`):
- CAN0, 标准帧 11位ID，编码: `(MotorID << 5) | CommandCode`
- 命令码（参照 `User/Command.h` 中的 `CanCommand` 枚举，**以代码为准而非文档**）:
  - `0x00` 心跳帧（7 字节: CurMode(1B) + 模式相关数据(4B，CurrentControl 时发 Iq、SpeedControl 发速度、PositionControl 发位置) + WarningInfo(1B) + ErrorInfo(1B)，默认周期 10ms）
  - `0x01` 设置电机模式, `0x02` 设目标位置, `0x03` 设目标速度, `0x04` 设目标电流
  - `0x05` 设速度和电流限制(前4B速度+后4B电流), `0x06` 保存配置, `0x07` 设置心跳周期
  - `0x08` 开启抗齿槽力矩补偿
  - `0x1D` 板载4P接口模式切换, `0x1E` 读取数据(按索引拼接返回), `0x1F` 返回数据
- CAN 滤波器: 16 位掩码模式，允许节点自身 ID 和广播 ID (0x3F)，禁止自动重传
- `CanCommandAnalyze()` 在 CAN 接收中断中直接操作 `motor` 全局变量
- `DataIndex` 枚举定义了可查询的数据索引（0-18），单帧最多返回 8 字节

### 辅助模块
- `APP/TaskQueue.c`: 无锁双缓冲任务队列（通过原子操作 `atomic_fetch_xor` 翻转双缓冲，ISR 安全写入，主循环通过 `TaskScheduler()` 消费）
- `APP/Log.c` / `APP/Log.h`: Flash 持久化日志系统 — 见下方"日志系统"专节
- `APP/Filter.c`: 一阶互补/算术平均/滑动平均/限幅平均/中值/卡尔曼滤波器（共 6 种）
- `APP/Time.c`: SysTick 系统时间（us/ms 精度），`TimeInit(1)` 以 1kHz 为基准
- `APP/define.h`: 通用宏 — `ABS`, `MIN`, `MAX`, `LIMIT`, `ALIGN2`, `ALIGN4`，自定义 `bool` 类型、`CW`/`CCW` 方向枚举
- `APP/fast_sin.h`: 基于 Remez 算法的 5 次多项式快速正余弦近似（最大误差 ~1.5e-9），替代标准库 sin/cos 调用。其他浮点函数（`fmodf`、`fabsf`、`roundf`、`floorf`）仍使用 math.h
- `APP/Printf.c`: TinyPrintf 轻量级格式化输出（替代了因栈溢出被移除的 lwprintf）
- `APP/CRC8.c`: CRC-8 校验（多项式 0x07），供 `SerialProtocol` 帧校验使用

### 第三方库
- **LwRB** (`APP/lwrb/`): 轻量级环形缓冲区，用于 USART DMA 数据缓冲（`Usart1RxRingBuffer` / `Usart1TxRingBuffer`）
- **CMSIS** (`CMSIS/`): ARM Cortex-M4 CMSIS 头文件
- **FWLib** (`FWLib/`): GD32F30x 标准外设库

## 日志系统

`APP/Log.c` 实现了完整的 Flash 持久化日志系统:

- **等级**: Error < Warn < Info < Debug（编译期 `__LOG_LEVEL` 阈值控制，当前为 4=全部）
- **存储**: 每条日志 2 字节编码（`Log_t`），首字节 8 位为 `logIndex`，次字节为 `res`(3bit) + `level`(2bit) + `paramType`(3bit)
- **双缓冲架构**: RAM 环形缓冲区（`LOG_BUFFER_SIZE` 槽位，默认 32）→ `Log_Flush()` → Flash 持久化区域（2 页 × 2KB）
- **中断安全**: `_Log_Write()` 使用 CAS 原子操作竞争写入槽位，多生产者（主循环 + ISR）并发安全。`Log_Flush()` 和 `Log_Read()` 只能从主循环调用
- **带参数日志**: 支持 `WithParam` 变体，参数数据紧随日志头存储在额外槽位（Uint8/Int8/Uint16/Int16=1 个参数槽位，Uint32/Int32/Float=2 个参数槽位）
- **刷新策略**: `Log_Flush(0)` 仅在缓冲区 > 2/3 满时写入；`Log_Flush(1)` 强制写入。建议主循环每次迭代调用 `Log_Flush(0)`
- **读取**: `Log_Read(buffer, maxLen)` 从 Flash 读取已持久化日志（不含 RAM 缓冲区数据），最新日志在前
- 日志索引 `LogIndex` 枚举需在 `_LogIndex_None`(0xFF) 之前扩展
- 格式化输出通过 `Log_Printf(fmt, ...)` → `TinyPrintf()`

## 异常监控系统

`main.h` 中定义了完整的运行时异常监控（`ErrorMonitor_t`）:

- **结构**: 7 个迟滞计数器（`Hysteresis_t`），通过 `ErrorMonitor_Update()` 在主循环中更新
- **标志位**: `WarningFlags_t` / `ErrorFlags_t` 位掩码联合体，覆盖: 过流、温度异常、电源异常（过压/欠压）、编码器异常、极对数异常、电阻/电感异常、方向异常
- **迟滞阈值**（避免抖动）: 电源异常 100ms 置位/200ms 复位、温度异常 200ms/500ms、过流 20ms/50ms
- **运行时阈值**: 低压 11.1V、高压 16.8V、高温 65°C、过流 10A

## 关键配置

- Flash 总容量 256KB，RAM 48KB。Scatter 文件 `CMSIS/YXS-FOC.sct` 定义内存分区:
  - `ER_CODE` 0x08000000-0x08039FFF (232KB) — 代码区
  - `ER_LOG` 0x0803A000 (4KB) — 日志区（2页 × 2KB）
  - `ER_CONFIG` 0x0803B000 (2KB) — 配置区
  - `ER_TABLE` 0x0803B800 (16KB) — 抗齿槽补偿表（4096 个 float）
- `FOC_CONTROL_FREQ` = 20000Hz (PWM 中央对齐: 120MHz / 3 / 2 / 1000)
- `TIMER_PERIOD` = 1000, `TIMER_PRESCALER` = 3
- NVIC 中断分组: `NVIC_PRIGROUP_PRE2_SUB2` (2位抢占, 2位响应)；FOC 中断 ADC0_1 抢占优先级 0/响应 1；SysTick 优先级最低 15
- 系统配置 `SystemConfigInfo` 为 packed 结构体（`#pragma pack(1)`），存储在 Flash `0x0803B000` (`CONFIG_CHANGED_FLAG_ADDR`)，实际数据从 `0x0803B001` 开始。`0x0803B000` 存 Byte 标志: 0=已有有效配置, 非0=未配置
- 抗齿槽补偿表: 4096 个 float (`ANTICOGGING_TABLE_NUM`)，存储在 Flash `0x0803B800` (`ANTICOGING_TABLE_ADDR`)
- Flash 页大小: 2KB (`FLASH_BANK0_PAGE_SIZE`)
- 电机参数默认值在 `main.c` 的 `motor` 初始化器中定义，`MotorInfoUpdate()` 仅在 ConfigChangedFlag==0 时用 Flash 值覆盖
- `SP_LONG_READ_CHUNK` = 248B, `SP_LONG_WRITE_CHUNK` = 243B（帧最大数据 255B 减去开销）

## 通信协议文档

协议细节不在本文件中展开，详见:
- `Doc/YXS-FOC：串口通信协议.md` — 串口帧格式、命令字(0x00-0x2A)、变量索引表(0-69)、Bootloader 协议、CRC 参数
- `Doc/YXS-FOC：CAN协议.md` — CAN ID 编码、命令码、帧格式（⚠ 命令码与代码不一致，以 `User/Command.h` 为准）
- `Doc/YXS-FOC：共享定义.md` — 类型系统、版本号、CAN 与串口协议共享的数据结构定义

## 注意事项

- **栈空间紧张**: 避免大数组局部变量和深度递归。格式化打印使用栈友好的 `TinyPrintf`（`APP/Printf.c`），旧版 lwprintf 已因栈溢出被移除
- **中断数据竞争**: FOC 在 ADC0_1 ISR（优先级 0/1）中运行，可抢占主循环但不会被 SysTick（优先级 15）抢占。主循环访问被 ISR 修改的变量时需注意——CAN 接收中断和串口 DMA 中断也可并发访问 `motor` 全局变量
- **代码风格**: `.clang-format` 位于 `Project/.clang-format`，基于 `Microsoft` 风格，覆盖大括号为 Linux 风格（`BreakBeforeBraces: Linux`），允许短语句/循环/块单行，启用宏连续对齐和赋值连续对齐
- **fast_sin.h 仅替代 sin/cos**: FOC 中正余弦计算使用 `APP/fast_sin.h` 的 Remez 多项式逼近替代标准库 sin/cos，但 `fmodf`、`fabsf`、`roundf`、`floorf` 等仍来自 math.h。`_PI`、`_2PI`、`_1_DIV_3` 等常量在 `Motor.c`、`Encoder.c`、`main.c` 中各自独立定义
- **CAN 协议代码与文档不一致**: `Doc/YXS-FOC：CAN协议.md` 中 CAN 命令码与 `User/Command.h` 实际枚举值存在偏差，修改 CAN 协议时以 `Command.h` 中的 `CanCommand` 枚举为准
- **除零保护**: 代码未启用浮点异常，`fmodf`、`floorf` 等函数在除零时可能产生 inf/NaN，注意检查 `PolePairs`、`ReductionRatio` 等除数非零
