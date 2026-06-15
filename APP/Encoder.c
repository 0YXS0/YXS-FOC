#include "Encoder.h"
#include "math.h"
#include "Filter.h"
#include "main.h"

#define _PI 3.1415927F //PI
#define _2PI 6.2831853F //2PI
#define PLL_BANDWIDTH 1000  // PLL带宽
#define ESTIMATE_ACC_WRAP_REVS 100  // EstimateAccCount 回卷阈值（满100圈重置，保持float精度）

static const float PLL_Kp = 2.0F * PLL_BANDWIDTH; //PLL比例增益
static const float PLL_Ki = 0.25F * (PLL_Kp * PLL_Kp); //PLL积分增益
static const float _2PI_DIV_ENCODER_PULSE = _2PI / ENCODER_PULSE; // 预计算常数

EncoderInfo Encoder = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };   //编码器信息
MoveAverageFilterInfo FilterInfo_EncoderSpeed = { 10, 0, 0, 0 };    // 速度滑动滤波器参数

/// @brief 将值转换为 [-range, range] 范围内的值 (单次环绕)
/// @param value 要转换的值（假设最多偏离一个环绕窗口）
/// @param range 范围
/// @return 转换后的值
static inline float wrap_pm(float value, float range)
{
    float two_range = range + range;
    float t = value + range;
    if(t >= two_range) t -= two_range;
    else if(t < 0.0F) t += two_range;
    return t - range;
}

/// @brief 更新编码器值(角度、速度、累积角度)
/// @return 0:成功 <0:失败
int8_t EncoderUpdateValue(void)
{
    int8_t ret = GetEncoderRawCount(&Encoder.RawCount); // 获取原始计数
    if(ret != 0) return ret; // 获取原始计数失败

    Encoder.DiffCount = (int32_t)Encoder.RawCount - (int32_t)Encoder.LastRawCount; // 计算计数差值
    if(Encoder.DiffCount > (ENCODER_PULSE / 2)) Encoder.DiffCount -= ENCODER_PULSE;  // 逆时针旋转溢出处理
    else if(Encoder.DiffCount < -(ENCODER_PULSE / 2)) Encoder.DiffCount += ENCODER_PULSE;    // 顺时针旋转溢出处理

    Encoder.AccCount += Encoder.DiffCount; // 累积计数 (int64_t, 不溢出)
    Encoder.LastRawCount = Encoder.RawCount; // 更新上一次的原始计数

    // 预测计数值 (前向欧拉 — 运动学项无需 Tustin)
    Encoder.EstimateAccCount += Encoder_DT * Encoder.EstimateSpeedCount; // 预测累积计数
    Encoder.EstimateCount += Encoder_DT * Encoder.EstimateSpeedCount; // 预测单圈内计数

    // 离散相位检测
    float DeltaAccCount = (float)Encoder.AccCount - Encoder.EstimateAccCount; // 计算累积计数差值
    float DeltaCount = (float)Encoder.RawCount - Encoder.EstimateCount; // 计算单圈内计数差值
    DeltaCount = wrap_pm(DeltaCount, ENCODER_PULSE / 2); // 转换为 [-ENCODER_PULSE/2, ENCODER_PULSE/2]

    // PLL 反馈 — Tustin (双线性变换) 离散化，消除前向欧拉相位滞后
    {
        static float prev_DeltaCount = 0.0F;
        static float prev_DeltaAccCount = 0.0F;
        float deltaAvg = (DeltaCount + prev_DeltaCount) * 0.5F;
        float deltaAccAvg = (DeltaAccCount + prev_DeltaAccCount) * 0.5F;

        Encoder.EstimateAccCount += Encoder_DT * PLL_Kp * deltaAccAvg;
        Encoder.EstimateCount += Encoder_DT * PLL_Kp * deltaAvg;
        Encoder.EstimateSpeedCount += Encoder_DT * PLL_Ki * deltaAvg;

        prev_DeltaCount = DeltaCount;
        prev_DeltaAccCount = DeltaAccCount;
    }

    // 单圈计数归一到 [0, ENCODER_PULSE)
    if(Encoder.EstimateCount >= ENCODER_PULSE) Encoder.EstimateCount -= ENCODER_PULSE;
    else if(Encoder.EstimateCount < 0.0F) Encoder.EstimateCount += ENCODER_PULSE;

    // 速度 snap-to-zero
    char snap_to_zero_Speed = 0;
    if(fabsf(Encoder.EstimateSpeedCount) < 0.5F * Encoder_DT * PLL_Ki)
    {
        Encoder.EstimateSpeedCount = 0.0F;
        snap_to_zero_Speed = 1;
    }

    // 插值计算
    if(snap_to_zero_Speed)
        Encoder.IntterpolationValue = 0.5F;
    else
    {
        Encoder.IntterpolationValue += Encoder_DT * Encoder.EstimateSpeedCount;
        if(Encoder.IntterpolationValue > 1.0F) Encoder.IntterpolationValue = 1.0F;
        else if(Encoder.IntterpolationValue < 0.0F) Encoder.IntterpolationValue = 0.0F;
    }

    // 计算角度 (单次环绕，替代 fmodf)
    {
        float rawAngle = (Encoder.RawCount + Encoder.IntterpolationValue - Encoder.OffsetCount) * _2PI_DIV_ENCODER_PULSE;
        if(rawAngle >= _2PI) rawAngle -= _2PI;
        else if(rawAngle < 0.0F) rawAngle += _2PI;
        Encoder.Angle = rawAngle;
    }

    Encoder.AccAngle = Encoder.EstimateAccCount * _2PI_DIV_ENCODER_PULSE; // 计算累积角度
    Encoder.Speed = MoveAverageFilter(&FilterInfo_EncoderSpeed, Encoder.EstimateSpeedCount * _2PI_DIV_ENCODER_PULSE); // 计算速度

    // EstimateAccCount 定期回卷重置（保持 float 精度，同步调整 AccCount）
    {
        float absAcc = Encoder.EstimateAccCount;
        if(absAcc < 0.0F) absAcc = -absAcc;
        if(absAcc > (float)(ENCODER_PULSE * ESTIMATE_ACC_WRAP_REVS))
        {
            int revs = (int)(Encoder.EstimateAccCount * (1.0F / ENCODER_PULSE));
            float correction = (float)revs * (float)ENCODER_PULSE;
            Encoder.EstimateAccCount -= correction;
            Encoder.AccCount -= (int64_t)revs * (int64_t)ENCODER_PULSE;
        }
    }

    return 0;
}
