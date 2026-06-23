# YXS-FOC：共享定义

本文档定义 YXS-FOC 串口通信协议与 CAN 协议共用的基础定义。两个协议文档通过引用本文档避免重复，各协议特有的帧格式、命令字、通信流程等内容仍在其各自文档中定义。

---

## 1. 版本号格式

版本号表示**固件自身的版本**，1 字节，范围 0-255。百位和十位为主版本号，个位为次版本号。例如 123 → 主版本 12，次版本 3。

---

## 2. 数据类型定义

### 2.1 完整类型表

| 类型ID | 类型 | 字节数 | 说明 |
|--------|------|--------|------|
| 0x01 | uint8_t | 1 | 无符号8位整数 |
| 0x02 | uint16_t | 2 | 无符号16位整数 |
| 0x03 | uint32_t | 4 | 无符号32位整数 |
| 0x04 | uint64_t | 8 | 无符号64位整数 |
| 0x05 | int8_t | 1 | 有符号8位整数 |
| 0x06 | int16_t | 2 | 有符号16位整数 |
| 0x07 | int32_t | 4 | 有符号32位整数 |
| 0x08 | int64_t | 8 | 有符号64位整数 |
| 0x09 | float | 4 | IEEE 754 单精度浮点数 |
| 0x0A | double | 8 | IEEE 754 双精度浮点数 |
| 0x0B | Array | 变长 | 字节数组（最大长度由变量定义决定，通过长数据读写命令访问） |
| 0x0C | String | 变长 | UTF-8 字符串（最大长度由变量定义决定，读写时按实际长度传输） |

### 2.2 各协议限制

| 限制 | 串口协议 | CAN 协议 |
|------|---------|---------|
| 最大单帧载荷 | 255 字节 | 8 字节 |
| 不支持的类型 | 无（全部支持） | uint64_t(0x04)、int64_t(0x08)、double(0x0A)、Array(0x0B)、String(0x0C) |

> **注意**：CurMode、NextMode 统一使用 uint8_t (0x01) 传输，模式值定义见 [§3](#3-电机工作模式)。

---

## 3. 电机工作模式

| 值 | 模式 | 说明 |
|----|------|------|
| 0 | MM_NULL | 空模式（PWM关闭） |
| 1 | MM_DetectingResistance | 检测电机电阻 |
| 2 | MM_DetectingInductance | 检测电机电感 |
| 3 | MM_EncoderCalibration | 编码器校准 |
| 4 | MM_AnticoggingCalibration | 抗齿槽力矩校准 |
| 5 | MM_CurrentControl | 电流环控制 |
| 6 | MM_SpeedControl | 速度环控制 |
| 7 | MM_PositionControl | 位置环控制 |
| 8 | MM_OpenLoopVF | 开环VF控制 |
| 9 | MM_OpenLoopIF | 开环IF控制 |
| 0xFF | MM_Error | 错误状态 |

---

## 4. 变量索引表

变量索引表定义了可通过协议读写的所有变量，两个协议共用同一套索引体系。串口协议通过 0x05/0x0D 批量读写，大变量（如 SystemConfigInfo）通过长数据命令（0x0B/0x0C、0x12/0x13）读写；CAN 协议通过 0x0A/0x08 单变量读写。

### 4.1 电机标识 — 索引 0-3

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 0 | MotorID | uint8_t | RW | 电机ID（修改后立即生效，设备以新 ID 返回响应） |
| 1 | PolePairs | uint8_t | RO | 电机极对数 |
| 2 | Direction | int8_t | RO | 电机转向（1=CW, -1=CCW） |
| 3 | ReductionRatio | int16_t | RO | 减速器减速比（负数反向） |

### 4.2 基本参数 — 索引 4-8

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 4 | MAXPulse | uint32_t | RO | PWM定时器最大计数值 |
| 5 | Resistance | float | RO | 电机相电阻（Ω） |
| 6 | Inductance | float | RO | 电机相电感（H） |
| 7 | MaxCurrent | float | RO | 电机最大电流（A） |
| 8 | MaxSpeed | float | RO | 电机最大速度（rad/s） |

### 4.3 运行模式 — 索引 9-10

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 9 | CurMode | uint8_t | RO | 当前工作模式。取值见 [§3](#3-电机工作模式) |
| 10 | NextMode | uint8_t | RW | 目标工作模式。写此变量切换模式或触发参数检测（写 1/2/3/4 分别触发电阻/电感/编码器/抗齿槽检测） |

### 4.4 系统监测 — 索引 11-14

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 11 | Udc | float | RO | 母线电压（V） |
| 12 | Temp | float | RO | 温度（℃） |
| 13 | WarningInfo | uint16_t | RO | 警告信息（位掩码，2B，可同时存在多个警告）。编码见 [§5.1](#51-警告码) |
| 14 | ErrorInfo | uint16_t | RO | 错误信息（位掩码，可同时存在多个错误）。编码见 [§5.2](#52-错误码) |

### 4.5 电流变量 — 索引 17-25

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 17 | TargetCurrent | float | RW | 目标Iq电流（A）。范围: -LimitCurrent ~ +LimitCurrent |
| 18 | LimitCurrent | float | RW | 用户设定的最大电流（A）。范围: 0 ~ MaxCurrent |
| 19 | Ia | float | RO | U相电流（A） |
| 20 | Ib | float | RO | V相电流（A） |
| 21 | Ic | float | RO | W相电流（A） |
| 22 | Ialpha | float | RO | α轴电流（A） |
| 23 | Ibeta | float | RO | β轴电流（A） |
| 24 | Id | float | RO | d轴电流（A） |
| 25 | Iq | float | RO | q轴电流（A） |

### 4.6 速度变量 — 索引 26-30

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 26 | AxisSpeed | float | RO | 减速器输出轴速度（rad/s） |
| 27 | TargetSpeed | float | RW | 目标速度（rad/s）。范围: -LimitSpeed ~ +LimitSpeed |
| 28 | AxisTargetSpeed | float | RW | 减速器输出轴目标速度（rad/s） |
| 29 | LimitSpeed | float | RW | 用户设定的最大速度（rad/s） |
| 30 | AxisLimitSpeed | float | RW | 减速器输出轴限制速度（rad/s） |

### 4.7 位置变量 — 索引 31-35

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 31 | Angle | float | RO | 电机电角度（rad） |
| 32 | TargetAngle | float | RW | 目标电角度（rad） |
| 33 | AxisAngle | float | RO | 减速器输出轴单圈绝对角度（rad） |
| 34 | AxisAccAngle | float | RO | 减速器输出轴累积角度（rad） |
| 35 | AxisTargetAngle | float | RW | 减速器输出轴目标角度（rad） |

### 4.8 电压与 PWM — 索引 36-45

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 36 | Ualpha | float | RO | α轴电压（V） |
| 37 | Ubeta | float | RO | β轴电压（V） |
| 38 | Uq | float | RO | q轴电压（V） |
| 39 | Ud | float | RO | d轴电压（V） |
| 40 | Ua | float | RO | U相电压（V） |
| 41 | Ub | float | RO | V相电压（V） |
| 42 | Uc | float | RO | W相电压（V） |
| 43 | PulseA | uint32_t | RO | U相PWM占空比计数值 |
| 44 | PulseB | uint32_t | RO | V相PWM占空比计数值 |
| 45 | PulseC | uint32_t | RO | W相PWM占空比计数值 |

### 4.9 开环与补偿 — 索引 46-48

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 46 | OpenLoopTargetAngle | float | RW | 开环控制目标角度（rad）。CurMode=VF/IF 时生效 |
| 47 | IsOpenAntiCoggingFlag | uint8_t | RW | 是否开启抗齿槽力矩（0:关 1:开） |
| 48 | AnticoggingCalibratedFlag | uint8_t | RO | 抗齿槽力矩已校准标志（1:已校准） |

### 4.10 PID 参数 — 索引 49-60

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 49 | PIDInfoIQ.Kp | float | RW | q轴电流环 Kp |
| 50 | PIDInfoIQ.Ki | float | RW | q轴电流环 Ki |
| 51 | PIDInfoIQ.Kd | float | RW | q轴电流环 Kd |
| 52 | PIDInfoID.Kp | float | RW | d轴电流环 Kp |
| 53 | PIDInfoID.Ki | float | RW | d轴电流环 Ki |
| 54 | PIDInfoID.Kd | float | RW | d轴电流环 Kd |
| 55 | PIDInfoSpeed.Kp | float | RW | 速度环 Kp |
| 56 | PIDInfoSpeed.Ki | float | RW | 速度环 Ki |
| 57 | PIDInfoSpeed.Kd | float | RW | 速度环 Kd |
| 58 | PIDInfoPosition.Kp | float | RW | 位置环 Kp |
| 59 | PIDInfoPosition.Ki | float | RW | 位置环 Ki |
| 60 | PIDInfoPosition.Kd | float | RW | 位置环 Kd |

### 4.11 通信配置 — 索引 61-62

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 61 | CAN_HeartbeatFlag | uint8_t | RW | CAN 心跳开关（0:关 1:开）。**仅 CAN 接口有效** |
| 62 | CAN_HeartbeatCycle | uint8_t | RW | CAN 心跳周期（ms） |

### 4.12 扩展变量 — 索引 63-68

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 63 | Interface4PMode | uint8_t | RW | 板载4P接口模式：0=烧录模式，1=串口通信模式 |
| 64 | CommWatchdogTimeout | uint16_t | RW | 通信看门狗超时(ms)，0=关闭。建议值：点对点 500-1000ms，一主多从 2000ms |
| 65 | ValidFrameCount | uint32_t | RO | 有效帧累计计数（CRC 通过且地址匹配） |
| 66 | CRCErrorCount | uint32_t | RO | CRC 错误累计计数 |
| 67 | SystemConfigInfo | Array | RW | 完整配置结构体。通过长数据命令读写（串口 0x0B/0x12），写入后需保存到 Flash |
| 68 | LogDatas | Array | RO | 日志条目数组。每次从最新日志开始逆向返回（最新在前）。每条日志 2 字节编码（高字节=级别，低字节=事件码）。详见[串口协议 §4.8](YXS-FOC：串口通信协议.md#48-日志访问) |

### 4.13 CAN 心跳配置 — 索引 69

| 索引 | 变量名 | 类型 | 权限 | 说明 |
|------|--------|------|------|------|
| 69 | HeartbeatDataIndex | uint8_t | RW | CAN 心跳 Data 字段对应的变量索引号。**仅 CAN 接口有效**。上电默认值 25（Iq），写入后下一心跳周期切换 DLC 和 Data 布局。常用取值见下表 |
| 70-127 | (预留) | | | |

**索引 69 常用取值**：

| 索引 69 值 | Data 含义 | Data 类型 | 适用场景 |
|-----------|----------|----------|----------|
| 25 | Iq 电流 (A) | float | 电流环模式默认 |
| 26 | AxisSpeed (rad/s) | float | 速度环模式推荐 |
| 34 | AxisAccAngle (rad) | float | 位置环模式推荐 |
| 11 | Udc (V) | float | 监测母线电压 |
| 12 | Temp (℃) | float | 监测温度 |
| 9 | CurMode | uint8_t | 监测模式切换 |
| 13 | WarningInfo | uint16_t | 监测警告 |
| 其他 ≤4B 变量 | 对应变量值 | 对应类型 | 自由配置 |

> **CAN 可访问变量**：CAN 协议仅可访问单变量 ≤ 4 字节的索引（不支持 Array、String 及 8 字节类型），即索引 67（SystemConfigInfo）和 68（LogDatas）不可通过 CAN 访问。常用子集速查见 [CAN协议 §4.6](YXS-FOC：CAN协议.md#46-数据访问类0x08-0x0d)。

---

## 5. 警告码与错误码

### 5.1 警告码

WarningInfo 为 2 字节位掩码（变量索引 13），可同时存在多个警告。由固件内部设置与清除。

| 位 | 掩码值 | 名称 | 说明 |
|----|--------|------|------|
| 0 | 0x0001 | Warning_PowerLowVoltage | 电源电压过低（<11.4V） |
| 1 | 0x0002 | Warning_TemperatureHigh | 温度过高（>55℃） |
| 2 | 0x0004 | Warning_OverCurrent | 过流（>MaxCurrent×0.95） |
| 3-15 | - | 保留 | |

### 5.2 错误码

ErrorInfo 为 2 字节位掩码（变量索引 14），可同时存在多个错误。由固件内部设置与清除。

| 位 | 掩码值 | 名称 | 说明 |
|----|--------|------|------|
| 0 | 0x0001 | Error_EncoderReadError | 编码器读取错误 |
| 1 | 0x0002 | Error_PowerLowVoltage | 电源电压过低（<11.1V，带迟滞 100ms/200ms） |
| 2 | 0x0004 | Error_PowerHighVoltage | 电源电压过高（>16.8V，带迟滞 100ms/200ms） |
| 3 | 0x0008 | Error_PolePairsError | 极对数检测错误 |
| 4 | 0x0010 | Error_ResistanceError | 电阻检测错误 |
| 5 | 0x0020 | Error_InductanceError | 电感检测错误 |
| 6 | 0x0040 | Error_EncoderOffsetError | 编码器偏置校准错误 |
| 7 | 0x0080 | Error_DirectionError | 方向检测错误 |
| 8 | 0x0100 | Error_OverCurrent | 过流（>MaxCurrent×1.2，带迟滞 20ms/50ms） |
| 9 | 0x0200 | Error_TemperatureHigh | 温度过高（>65℃，带迟滞 200ms/500ms） |
| 10-15 | - | 保留 | |

> **串口协议**通过响应帧状态标志+变量 13/14 获取，详见[串口协议 §2](YXS-FOC：串口通信协议.md#2-响应帧状态标志)。  
> **CAN 协议**通过心跳帧 ErrorInfo 字段+WarningChangedFlag 机制获取，详见[CAN协议 §3](YXS-FOC：CAN协议.md#3-心跳帧)。

---

## 6. 通信看门狗超时行为

从机在通信看门狗超时后，根据当前工作模式执行安全动作：

| 模式 | 超时行为 |
|------|----------|
| 电流控制 (5) | 目标电流清零 |
| 速度控制 (6) | 目标速度清零，自然减速 |
| 位置控制 (7) | 保持当前位置 |
| 参数检测 (1-4) | 中止检测，模式置 MM_NULL，PWM 关断 |
| 开环 VF/IF (8-9) | 目标角度清零，模式置 MM_NULL |
| MM_NULL (0) / MM_Error (0xFF) | 无动作（已处于安全状态） |

> **上电抑制期**：上电/复位后前 5 秒不触发看门狗超时动作，仅累计有效帧计数。  
> **参数建议**：点对点 500-1000ms；一主多从 2000ms（应大于 Ping 周期 × 4）。  
> **串口协议**看门狗详见[串口协议 §7.3](YXS-FOC：串口通信协议.md#73-从机端通信看门狗)（含数据流保护延长机制）。  
> **CAN 协议**看门狗详见[CAN协议 §8.3](YXS-FOC：CAN协议.md#83-通信看门狗从机端)（含主机在线检测独立机制）。

---

## 7. 通用结果码

以下结果码同时用于串口协议的 NAK 响应（0xFF）和 CAN 协议的写入响应（0x0B）。

| 值 | 说明 |
|----|------|
| 0x01 | 数据长度无效 |
| 0x02 | 变量索引不存在 |
| 0x03 | 变量只读，不可写入 |
| 0x04 | 变量值超出安全范围 |
| 0x05 | 当前模式下不允许该操作 |
| 0x06 | Flash 写入失败 |
| 0x07 | 设备忙，请重试 |
| 0x08 | 设备忙，请重试（退避至少 10ms） |

> **串口 NAK 额外包含** `0x00 命令不支持`（见[串口协议 §4.9](YXS-FOC：串口通信协议.md#49-错误响应nak)）。  
> **CAN 写入响应额外包含** `0x00 成功`（见[CAN协议 §4.6](YXS-FOC：CAN协议.md#46-数据访问类0x08-0x0d)）。
