#include "Motor.h"
#include "fast_sin.h"
#include "gd32f30x.h"
#include "math.h"
#include "main.h"
#include "Encoder.h"
#include "Log.h"

#define NULL 0

#define _PI 3.1415927F
#define _2PI 6.2831853F
#define _SQRT3 1.73205078F   // sqrt(3)
#define _SQRT3_DIV_2 0.866025388F    // sqrt(3)/2
#define _SQRT3_DIV_3 0.57735026F    // sqrt(3)/3
#define _1_DIV_3 0.33333333F    // 1/3
#define _2_DIV_3 0.66666666F    // 2/3 

static char PWMState = -1; //PWM状态(0:关闭,1:开启)
void OpenPWM(void)
{
    if(PWMState == 1) return;
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_0, 0U); // U相
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_1, 0U); // V相
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_2, 0U); // W相

    timer_channel_output_state_config(TIMER0, TIMER_CH_0, TIMER_CCX_ENABLE);
    timer_channel_output_state_config(TIMER0, TIMER_CH_1, TIMER_CCX_ENABLE);
    timer_channel_output_state_config(TIMER0, TIMER_CH_2, TIMER_CCX_ENABLE);
    timer_channel_complementary_output_state_config(TIMER0, TIMER_CH_0, TIMER_CCXN_ENABLE);
    timer_channel_complementary_output_state_config(TIMER0, TIMER_CH_1, TIMER_CCXN_ENABLE);
    timer_channel_complementary_output_state_config(TIMER0, TIMER_CH_2, TIMER_CCXN_ENABLE);
    PWMState = 1;
}

void ClosePWM(void)
{
    if(PWMState == 0) return;
    timer_channel_output_state_config(TIMER0, TIMER_CH_0, TIMER_CCX_DISABLE);
    timer_channel_output_state_config(TIMER0, TIMER_CH_1, TIMER_CCX_DISABLE);
    timer_channel_output_state_config(TIMER0, TIMER_CH_2, TIMER_CCX_DISABLE);
    timer_channel_complementary_output_state_config(TIMER0, TIMER_CH_0, TIMER_CCXN_DISABLE);
    timer_channel_complementary_output_state_config(TIMER0, TIMER_CH_1, TIMER_CCXN_DISABLE);
    timer_channel_complementary_output_state_config(TIMER0, TIMER_CH_2, TIMER_CCXN_DISABLE);
    PWMState = 0;
}

/// @brief 设置PWM
/// @param motor 电机信息
static inline void setPWM(MotorInfo* motor)	//设置PWM
{
    if(motor->Direction == CW)  // 正转
    {
        // 设置占空比
        timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_2, motor->PulseA); // U
        timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_1, motor->PulseB); // V
        timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_0, motor->PulseC); // W
    }
    else if(motor->Direction == CCW)    // 反转
    {
        // 设置占空比
        timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_2, motor->PulseA); // U
        timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_1, motor->PulseC); // V
        timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_0, motor->PulseB); // W
    }
    // int32_t pulse = MAX(motor->PulseA, motor->PulseB);
    // pulse = MAX(pulse, motor->PulseC);
    // pulse = MIN(pulse + 50, motor->MAXPulse);
    // timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_3, pulse); // ADC采样控制PWM
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_3, 990); // ADC采样控制PWM
}

/// @brief Clarke变换
/// @param info 电机信息
void ClarkeTransf(MotorInfo* info)
{
    info->Ialpha = (2 * info->Ia - info->Ib - info->Ic) * _1_DIV_3;
    info->Ibeta = (info->Ib - info->Ic) * _SQRT3_DIV_3;   //0.57735026 = sqrt(3)/3
}

void RevClarkeTransf(MotorInfo* info)
{
    info->Ua = info->Ualpha;
    info->Ub = -0.5f * info->Ualpha + _SQRT3_DIV_2 * info->Ubeta;  //0.8660254 = sqrt(3)/2
    info->Uc = -0.5f * info->Ualpha - _SQRT3_DIV_2 * info->Ubeta;
}

/// @brief Park变换
/// @param info 电机信息
void ParkTransf(MotorInfo* info)
{
    info->Id = info->Ialpha * info->cosValue + info->Ibeta * info->sinValue;
    info->Iq = -info->Ialpha * info->sinValue + info->Ibeta * info->cosValue;
}

/// @brief 逆Park变换
/// @param info 电机信息
void RevParkTransf(MotorInfo* info)
{
    info->Ualpha = info->Ud * info->cosValue - info->Uq * info->sinValue;
    info->Ubeta = info->Ud * info->sinValue + info->Uq * info->cosValue;
}

void SVPWM(MotorInfo* info)
{
    uint8_t sector = 0; //扇区
    float temp = 0, Tx = 0, Ty = 0, Tz = 0;

    //判断所处扇区
    temp = _SQRT3 * info->Ualpha;
    sector = info->Ubeta >= 0.0F ? 1 : 0;
    sector = temp >= info->Ubeta ? sector | 0x02 : sector;
    sector = -temp >= info->Ubeta ? sector | 0x04 : sector;

    //计算时间比例
    switch(sector)
    {
    case 3: //第一扇区
        Tx = (1.5F * info->Ualpha - _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        Ty = _SQRT3 * info->Ubeta * info->MAXPulse / info->Udc;
        if(Tx + Ty > info->MAXPulse)
        {
            Tx = info->MAXPulse * Tx / (Tx + Ty);
            Ty = info->MAXPulse * Ty / (Tx + Ty);
        }
        Tz = (info->MAXPulse - Tx - Ty) / 2;
        info->PulseA = Tz;
        info->PulseB = Tx + Tz;
        info->PulseC = Ty + info->PulseB;
        break;
    case 1: //第二扇区
        Tx = (1.5F * info->Ualpha + _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        Ty = (-1.5F * info->Ualpha + _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        if(Tx + Ty > info->MAXPulse)
        {
            Tx = info->MAXPulse * Tx / (Tx + Ty);
            Ty = info->MAXPulse * Ty / (Tx + Ty);
        }
        Tz = (info->MAXPulse - Tx - Ty) / 2;
        info->PulseA = Ty + Tz;
        info->PulseB = Tz;
        info->PulseC = Tx + info->PulseA;
        break;
    case 5: //第三扇区
        Tx = _SQRT3 * info->Ubeta * info->MAXPulse / info->Udc;
        Ty = (-1.5F * info->Ualpha - _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        if(Tx + Ty > info->MAXPulse)
        {
            Tx = info->MAXPulse * Tx / (Tx + Ty);
            Ty = info->MAXPulse * Ty / (Tx + Ty);
        }
        Tz = (info->MAXPulse - Tx - Ty) / 2;
        info->PulseA = Ty + Tx + Tz;
        info->PulseB = Tz;
        info->PulseC = Tx + Tz;
        break;
    case 4: //第四扇区
        Tx = (-1.5F * info->Ualpha + _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        Ty = -_SQRT3 * info->Ubeta * info->MAXPulse / info->Udc;
        if(Tx + Ty > info->MAXPulse)
        {
            Tx = info->MAXPulse * Tx / (Tx + Ty);
            Ty = info->MAXPulse * Ty / (Tx + Ty);
        }
        Tz = (info->MAXPulse - Tx - Ty) / 2;
        info->PulseA = Tx + Ty + Tz;
        info->PulseB = Ty + Tz;
        info->PulseC = Tz;
        break;
    case 6: //第五扇区
        Tx = (-1.5F * info->Ualpha - _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        Ty = (1.5F * info->Ualpha - _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        if(Tx + Ty > info->MAXPulse)
        {
            Tx = info->MAXPulse * Tx / (Tx + Ty);
            Ty = info->MAXPulse * Ty / (Tx + Ty);
        }
        Tz = (info->MAXPulse - Tx - Ty) / 2;
        info->PulseA = Tx + Tz;
        info->PulseB = Ty + info->PulseA;
        info->PulseC = Tz;
        break;
    case 2: //第六扇区
        Tx = -_SQRT3 * info->Ubeta * info->MAXPulse / info->Udc;
        Ty = (1.5F * info->Ualpha + _SQRT3_DIV_2 * info->Ubeta) * info->MAXPulse / info->Udc;
        if(Tx + Ty > info->MAXPulse)
        {
            Tx = info->MAXPulse * Tx / (Tx + Ty);
            Ty = info->MAXPulse * Ty / (Tx + Ty);
        }
        Tz = (info->MAXPulse - Tx - Ty) / 2;
        info->PulseA = Tz;
        info->PulseB = Tx + Ty + Tz;
        info->PulseC = Ty + Tz;
        break;
    }
}

/// @brief 将电机信息应用到电机
/// @param info 电机信息
void ApplyMotorInfo(MotorInfo* info)
{
    RevParkTransf(info);  // 逆Park变换
    SVPWM(info);    // SVPWM
    LIMIT(info->PulseA, 0, info->MAXPulse);
    LIMIT(info->PulseB, 0, info->MAXPulse);
    LIMIT(info->PulseC, 0, info->MAXPulse);
    setPWM(info);   // 设置PWM
}

/// @brief 初始化电阻检测
/// @param info 电机信息
/// @param DetectingCurrent 检测电流(A)
/// @param MaxDetectingVoltage 最大检测电压(V)
void DetectingResistance_Init(MotorInfo* info, float DetectingCurrent, float MaxDetectingVoltage)
{
    DetectingResistanceInfo_t* s = &info->DetRes;
    s->State = 0;
    s->ret = 0;
    s->LoopCount = 0;
    s->DetectingCurrent = DetectingCurrent;
    s->MaxDetectingVoltage = MaxDetectingVoltage;
}

/// @brief 步进电阻检测 (在 ISR 中每次调用)
/// @param info 电机信息
/// @return 0:检测未完成 1:检测完成 -1:电压超出限制 -2:电流误差大于10% -3:未知错误 -4:参数错误
int8_t DetectingResistance_Step(MotorInfo* info)
{
    DetectingResistanceInfo_t* s = &info->DetRes;

    if(info == NULL) return (s->ret = -4);

    switch(s->State)
    {
    case 0: // 初始化参数
        s->LoopCount = 0;
        info->Ud = 0.0F;
        info->Uq = 0.0F;
        s->Dir = info->Direction;  // 保存方向
        info->Direction = 1;
        info->Angle = 0.0F;
        s->State = 1;
        s->ret = 0;
        break;
    case 1:
        info->Ud += (DETECTINGRESISTANCE_KI * FOC_CONTROL_PERIOD) * (s->DetectingCurrent - fabsf(info->Ib));   //电压积分
        if(info->Ud > s->MaxDetectingVoltage)
        {/// 电压超出限制
            s->ret = -1;
            break;
        }
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue); //计算角度sin
        ApplyMotorInfo(info);   //将电机信息应用到电机
        if(s->LoopCount++ >= FOC_CONTROL_FREQ * 6)
        {/// 到达最大检测时间
            if((s->DetectingCurrent - fabsf(info->Ib)) / s->DetectingCurrent > 0.1F)
            {
                s->ret = -2;   /// 电流误差大于10%
            }
            else
            {/// 检测完成
                info->Resistance = info->Ud / s->DetectingCurrent;
                s->ret = 1;
            }
            info->Ud = 0.0F;
            info->Angle = 0.0F;
            info->Direction = s->Dir; // 恢复方向
        }
        break;
    default:
        info->Ud = 0.0F;
        s->ret = -3;
        break;
    }
    return s->ret;
}

/// @brief 退出电阻检测 (恢复状态并返回最终结果)
/// @param info 电机信息
/// @return 最终检测结果
int8_t DetectingResistance_Exit(MotorInfo* info)
{
    DetectingResistanceInfo_t* s = &info->DetRes;
    if(s->State != 0)
        info->Direction = s->Dir; // 恢复方向
    s->State = 0;
    return s->ret;
}

/// @brief 初始化电感检测
/// @param info 电机信息
/// @param DetectingVoltage 检测电压(V)
void DetectingInductance_Init(MotorInfo* info, float DetectingVoltage)
{
    DetectingInductanceInfo_t* s = &info->DetInd;
    s->State = 0;
    s->ret = 0;
    s->LoopCount = 0;
    s->Current[0] = 0.0F;
    s->Current[1] = 0.0F;
    s->DetectingVoltage = DetectingVoltage;
}

/// @brief 步进电感检测 (在 ISR 中每次调用)
/// @param info 电机信息
/// @return 0:检测未完成 1:检测完成 -1:未知错误 -2:参数错误
int8_t DetectingInductance_Step(MotorInfo* info)
{
    DetectingInductanceInfo_t* s = &info->DetInd;

    if(info == NULL) return (s->ret = -2);

    switch(s->State)
    {
    case 0:/// 初始化参数
        s->Current[0] = 0.0F;
        s->Current[1] = 0.0F;
        info->Ud = -s->DetectingVoltage;
        info->Uq = 0.0F;
        s->Dir = info->Direction;
        info->Direction = 1;
        info->Angle = 0.0F;
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue); //计算角度sin
        ApplyMotorInfo(info);
        s->LoopCount = 0;
        s->State = 1;
        s->ret = 0;
        break;
    case 1:
        if(s->LoopCount++ & 0x01)
        {
            s->Current[0] += info->Ib;
            info->Ud = -s->DetectingVoltage;
        }
        else
        {
            s->Current[1] += info->Ib;
            info->Ud = s->DetectingVoltage;
        }
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue); //计算角度sin
        ApplyMotorInfo(info);
        if(s->LoopCount >= FOC_CONTROL_FREQ)
        {/// 达到最大检测时间
            float dI_DIV_dt = (s->Current[1] - s->Current[0]) / (FOC_CONTROL_PERIOD * (s->LoopCount + 1));
            info->Inductance = fabsf(s->DetectingVoltage / dI_DIV_dt);
            info->Ud = 0.0F;
            s->ret = 1;
        }
        break;
    default:
        s->ret = -1;
        break;
    }
    return s->ret;
}

/// @brief 退出电感检测 (恢复状态并返回最终结果)
/// @param info 电机信息
/// @return 最终检测结果
int8_t DetectingInductance_Exit(MotorInfo* info)
{
    DetectingInductanceInfo_t* s = &info->DetInd;
    if(s->State != 0)
        info->Direction = s->Dir; // 恢复方向
    info->Ud = 0.0F;
    s->State = 0;
    return s->ret;
}

#define EOC_NUM 2
#define CALIBRAATING_SPEED (_2PI * EOC_NUM)
/// @brief 初始化编码器校准
/// @param info 电机信息
void EncoderOffsetCalibration_Init(MotorInfo* info)
{
    EncoderCalibrationInfo_t* s = &info->EncCal;
    s->State = 0;
    s->ret = 0;
    s->LoopCount = 0;
    s->Diff = 0;
    s->StartCount = 0;
    s->AccAngle = 0.0F;
    s->AccCount = 0;
    s->SampleValuesSum = 0.0F;
    s->Count = 0;
}

/// @brief 步进编码器校准 (在 ISR 中每次调用)
/// @param info 电机信息
/// @return 0:校准未完成 1:校准完成 -1:编码器错误 -2:极对数错误 -3:未知错误 -4:参数错误
int8_t EncoderOffsetCalibration_Step(MotorInfo* info)
{
    EncoderCalibrationInfo_t* s = &info->EncCal;

    if(info == NULL) return (s->ret = -4);

    switch(s->State)
    {
    case 0:
        s->ret = 0;
        s->State = 0;
        info->Ud = 0.0F;
        info->Direction = CW;
        info->Angle = 0.0F;
        s->AccAngle = 0.0F;
        s->AccCount = 0;
        s->SampleValuesSum = 0.0F;
        info->Uq = info->MaxCurrent * info->Resistance * 0.2;
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue); //计算角度sin,cos
        ApplyMotorInfo(info);
        s->State = 1;
        break;
    case 1: /// 先定位1s
        if(s->LoopCount++ >= FOC_CONTROL_FREQ)
        {
            s->LoopCount = 0;
            s->StartCount = Encoder.AccCount;
            s->State = 2;
        }
        break;
    case 2: /// 转动8PI
        s->AccAngle += CALIBRAATING_SPEED * FOC_CONTROL_PERIOD;
        info->Angle = fmodf(s->AccAngle, _2PI);
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue); //计算角度sin,cos
        ApplyMotorInfo(info);
        if(s->LoopCount % 100 == 0) s->AccCount += Encoder.AccCount - s->StartCount;
        if(++s->LoopCount >= FOC_CONTROL_FREQ * EOC_NUM)
        {
            s->LoopCount = 0;
            s->State = 3;
        }
        break;
    case 3: /// 判断方向与极对数
        s->Diff = Encoder.AccCount - s->StartCount;
        if(s->Diff > 100) info->Direction = CW;    // 正转
        else if(s->Diff < -100) info->Direction = CCW; // 反转
        else
        {// 编码器出错
            info->Direction = 0;
            s->ret = -1;
        }
        info->PolePairs = roundf((CALIBRAATING_SPEED * EOC_NUM / _2PI * ENCODER_PULSE) / ABS(s->Diff));
        if(info->PolePairs < 1 || info->PolePairs > 30)
        {
            s->ret = -2;
        }
        info->Angle = 0.0F;
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue); //计算角度sin,cos
        ApplyMotorInfo(info);
        s->State = 4;
        break;
    case 4: /// 定位1s
        if(s->LoopCount++ >= FOC_CONTROL_FREQ)
        {
            s->LoopCount = 0;
            s->StartCount = Encoder.AccCount;
            s->State = 5;
        }
        break;
    case 5: /// 偏置校准与误差估计--正转
        s->AccAngle += CALIBRAATING_SPEED * FOC_CONTROL_PERIOD;
        info->Angle = fmodf(s->AccAngle, _2PI);
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue);    //计算角度sin
        ApplyMotorInfo(info);

        if(s->LoopCount % 10 == 0)
        {
            int32_t RefCount = ((float)ENCODER_PULSE / (float)info->PolePairs) * (s->AccAngle / _2PI); // 计算理想值
            s->SampleValuesSum += Encoder.AccCount - s->StartCount - RefCount;    // 计算实际至于理想值的差
            s->Count++;
        }

        if(++s->LoopCount >= FOC_CONTROL_FREQ / EOC_NUM * info->PolePairs)
        {/// 电机转动一圈
            s->LoopCount = 0;
            s->State = 6;
        }
        break;
    case 6: /// 定位1s
        if(s->LoopCount++ >= FOC_CONTROL_FREQ)
        {
            s->LoopCount = 0;
            s->StartCount = Encoder.AccCount;
            s->State = 7;
        }
        break;
    case 7: /// 偏置校准与误差估计--反转
        s->AccAngle -= CALIBRAATING_SPEED * FOC_CONTROL_PERIOD;
        info->Angle = fmodf(s->AccAngle, _2PI);
        fast_sin_cos(info->Angle, &info->sinValue, &info->cosValue);    //计算角度sin
        ApplyMotorInfo(info);

        if(s->LoopCount % 10 == 0)
        {
            int32_t RefCount = ((float)ENCODER_PULSE / (float)info->PolePairs) * (s->AccAngle / _2PI); // 计算理想值
            s->SampleValuesSum += Encoder.AccCount - s->StartCount - RefCount;    // 计算实际至于理想值的差
            s->Count++;
        }

        if(++s->LoopCount >= FOC_CONTROL_FREQ / EOC_NUM * info->PolePairs)
        {/// 电机转动一圈
            s->LoopCount = 0;
            s->State = 8;
        }
        break;
    case 8:
        Encoder.OffsetCount = (s->SampleValuesSum / (FOC_CONTROL_FREQ / EOC_NUM * info->PolePairs * 10 * 2));
        Encoder.OffsetCount %= ENCODER_PULSE / info->PolePairs;
        if(Encoder.OffsetCount < 0) Encoder.OffsetCount += ENCODER_PULSE / info->PolePairs;
        if(Encoder.OffsetCount < ENCODER_PULSE / info->PolePairs / 2)
            Encoder.OffsetCount += ENCODER_PULSE / info->PolePairs;
        if(!(info->PolePairs & 0x01)) Encoder.OffsetCount += ENCODER_PULSE / info->PolePairs / 2;

        s->LoopCount = 0;
        s->ret = 1;
        break;
    default:
        s->ret = -3;
        break;
    }
    return s->ret;
}

/// @brief 退出编码器校准 (恢复状态并返回最终结果)
/// @param info 电机信息
/// @return 最终校准结果
int8_t EncoderOffsetCalibration_Exit(MotorInfo* info)
{
    EncoderCalibrationInfo_t* s = &info->EncCal;
    info->Ud = 0.0F;
    s->State = 0;
    return s->ret;
}

/// @brief 初始化抗齿槽校准
/// @param info 电机信息
void AnticoggingCalibration_Init(MotorInfo* info)
{
    AnticoggingCalibrationInfo_t* s = &info->AntiCogCal;
    s->State = 0;
    s->ret = 0;
    s->LoopCount = 0;
    s->Index = 0;
    s->Diff = 0.0F;
    s->Increment = 0.0F;
}

/// @brief 步进抗齿槽校准 (在 ISR 中每次调用)
/// @param info 电机信息
/// @return 0:校准未完成 1:校准完成 -1:校准超时 -2:未知错误
int8_t AnticoggingCalibration_Step(MotorInfo* info)
{
    AnticoggingCalibrationInfo_t* s = &info->AntiCogCal;

    if(info == NULL) return (s->ret = -3);

    switch(s->State)
    {
    case 0:
        s->ret = 0;
        s->Index = 0;
        s->LoopCount = 0;
        s->Diff = 0.0F;
        info->AnticoggingCalibratedFlag = 0;
        s->Increment = _2PI / ANTICOGING_TABLE_NUM;    // 每次增加的角度
        info->TargetAngle = Encoder.AccAngle - ((float)Encoder.RawCount / ENCODER_PULSE * _2PI);  // 让电机处于编码器的零点
        s->State = 1;
        break;
    case 1:/// 正转一圈
        s->Diff = info->TargetAngle - Encoder.AccAngle; // 计算角度差
        if(fabsf(s->Diff) < s->Increment / 5.0F && fabsf(Encoder.Speed) < 0.15F)
        {/// 到达目标位置
            info->AnticogongTorqueTable[s->Index++] = info->PIDInfoSpeed.integral * info->PIDInfoSpeed.Ki; // 记录校准力矩
            Log_Printf("index:%d, Torque:%.6f\n", s->Index - 1, info->AnticogongTorqueTable[s->Index - 1]);    // 打印校准力矩
            info->TargetAngle += s->Increment;  // 下一个目标位置
            s->LoopCount = 0;  // 重置计数
        }
        else
        {/// 未到达目标位置
            s->LoopCount++;
        }
        if(s->LoopCount > FOC_CONTROL_FREQ * 60)
        {/// 超时
            s->ret = -1;
        }
        if(s->Index >= ANTICOGING_TABLE_NUM)  // 正转校准完成
        {
            s->Index = ANTICOGING_TABLE_NUM - 1;
            s->LoopCount = 0;
            s->State = 2;
        }
        break;
    case 2:
        s->ret = 1;
        break;
    default:
        s->ret = -2;
        break;
    }
    return s->ret;
}

/// @brief 退出抗齿槽校准 (恢复状态并返回最终结果)
/// @param info 电机信息
/// @return 最终校准结果
int8_t AnticoggingCalibration_Exit(MotorInfo* info)
{
    AnticoggingCalibrationInfo_t* s = &info->AntiCogCal;
    s->State = 0;
    return s->ret;
}

/// @brief 更新PID参数
/// @param info 电机信息
void UpdatePIDInfo(MotorInfo* info)
{
    // 电流环PID参数
    info->PIDInfoIQ.Kp = (FOC_CONTROL_FREQ / 20 * info->Inductance) * 0.15F;
    info->PIDInfoIQ.Ki = (info->Resistance / info->Inductance / FOC_CONTROL_FREQ) * 0.15F;
    info->PIDInfoIQ.Kd = 0.0F;
    info->PIDInfoIQ.maxOutput = info->MaxCurrent * info->Resistance;
    if(info->PIDInfoIQ.Ki == 0.0F) info->PIDInfoIQ.maxIntegral = 0.0F;
    else
        info->PIDInfoIQ.maxIntegral = info->PIDInfoIQ.maxOutput * _2_DIV_3 / ABS(info->PIDInfoIQ.Ki);

    info->PIDInfoID.Kp = info->PIDInfoIQ.Kp;
    info->PIDInfoID.Ki = info->PIDInfoIQ.Ki;
    info->PIDInfoID.Kd = 0.0F;
    info->PIDInfoID.maxOutput = info->PIDInfoIQ.maxOutput;
    info->PIDInfoID.maxIntegral = info->PIDInfoIQ.maxIntegral;

    /// 速度环PID参数
    info->PIDInfoSpeed.maxOutput = info->MaxCurrent;
    if(info->PIDInfoSpeed.Ki == 0.0F) info->PIDInfoSpeed.maxIntegral = 0.0F;
    else
        info->PIDInfoSpeed.maxIntegral = info->PIDInfoSpeed.maxOutput * _2_DIV_3 / ABS(info->PIDInfoSpeed.Ki);

    /// 位置环PID参数
    info->PIDInfoPosition.maxOutput = info->MaxSpeed;
    if(info->PIDInfoPosition.Ki == 0.0F) info->PIDInfoPosition.maxIntegral = 0.0F;
    else
        info->PIDInfoPosition.maxIntegral = info->PIDInfoPosition.maxOutput * _2_DIV_3 / ABS(info->PIDInfoPosition.Ki);
}

/// @brief 迟滞更新函数
/// @param h 迟滞结构体指针
/// @param abnormal 是否异常 (1:异常, 0:正常)
/// @param assert_thresh 断言阈值 (达到该值后 state=1)
/// @param deassert_thresh 解除断言阈值 (达到该值后 state=0)
static void hysteresis_update(Hysteresis_t* h, uint8_t abnormal, uint16_t assert_thresh, uint16_t deassert_thresh)
{
    if(abnormal)
    {
        if(!h->state) { h->count++; if(h->count >= assert_thresh) { h->state = 1; h->count = 0; } }
        else h->count = 0;
    }
    else
    {
        if(h->state) { h->count++; if(h->count >= deassert_thresh) { h->state = 0; h->count = 0; } }
        else h->count = 0;
    }
}

/// @brief 错误检测与监控 (标志位设立时立即写入日志)
/// @param info 电机信息
void ErrorMonitor_Update(MotorInfo* info)
{
    ErrorMonitor_t* em = &info->em;

    /* 入口数据快照，避免 ISR 修改导致的撕裂读 */
    float iqSnap = info->Iq;
    float udcSnap = info->Udc;
    float tempSnap = info->Temp;
    float iqAbs = fabsf(iqSnap);

    /* ===== 静态参数检测 (间隔执行，约 100ms 一次) ===== */
    if(++em->static_check_counter >= STATIC_CHECK_INTERVAL)
    {
        em->static_check_counter = 0;

        // 极对数
        {
            uint8_t old = info->ErrorInfo.bits.PolePairs;
            if(info->PolePairs < 1 || info->PolePairs > MAX_POLEPAIRS)
            {
                if(info->CurMode != MM_EncoderCalibration && info->NextMode != MM_EncoderCalibration)
                    info->NextMode = MM_Error;
                info->ErrorInfo.bits.PolePairs = 1;
            }
            else
                info->ErrorInfo.bits.PolePairs = 0;
            if(info->ErrorInfo.bits.PolePairs && !old)
            {
                Log_ErrorWithParam(LogIndex_Err_PolePairs, &info->ErrorInfo.us);
                SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
            }
        }

        // 电阻
        {
            uint8_t old = info->ErrorInfo.bits.Resistance;
            if(info->Resistance < 0.01F || info->Resistance > 30.0F)
            {
                if(info->CurMode != MM_DetectingResistance && info->NextMode != MM_DetectingResistance)
                    info->NextMode = MM_Error;
                info->ErrorInfo.bits.Resistance = 1;
            }
            else
                info->ErrorInfo.bits.Resistance = 0;
            if(info->ErrorInfo.bits.Resistance && !old)
            {
                Log_ErrorWithParam(LogIndex_Err_Resistance, &info->ErrorInfo.us);
                SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
            }
        }

        // 电感
        {
            uint8_t old = info->ErrorInfo.bits.Inductance;
            if(info->Inductance < 0.0001F || info->Inductance > 1.0F)
            {
                if(info->CurMode != MM_DetectingInductance && info->NextMode != MM_DetectingInductance)
                    info->NextMode = MM_Error;
                info->ErrorInfo.bits.Inductance = 1;
            }
            else
                info->ErrorInfo.bits.Inductance = 0;
            if(info->ErrorInfo.bits.Inductance && !old)
            {
                Log_ErrorWithParam(LogIndex_Err_Inductance, &info->ErrorInfo.us);
                SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
            }
        }

        // 转向
        {
            uint8_t old = info->ErrorInfo.bits.Direction;
            if(info->Direction != CW && info->Direction != CCW)
            {
                if(info->CurMode != MM_EncoderCalibration && info->NextMode != MM_EncoderCalibration)
                    info->NextMode = MM_Error;
                info->ErrorInfo.bits.Direction = 1;
            }
            else
                info->ErrorInfo.bits.Direction = 0;
            if(info->ErrorInfo.bits.Direction && !old)
            {
                Log_ErrorWithParam(LogIndex_Err_Direction, &info->ErrorInfo.us);
                SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
            }
        }
    }

    /* ===== 运行时异常检测 (带迟滞，标志设立时立即记日志) ===== */

    // 电源低压 (错误)
    {
        uint8_t old = info->ErrorInfo.bits.PowerLowVoltage;
        hysteresis_update(&em->power_low, udcSnap < ERR_VOLTAGE_LOW, HYST_ASSERT_POWER, HYST_DEASSERT_POWER);
        info->ErrorInfo.bits.PowerLowVoltage = em->power_low.state;
        info->NextMode = em->power_low.state ? MM_Error : info->NextMode;
        if(info->ErrorInfo.bits.PowerLowVoltage && !old)
        {
            Log_ErrorWithParam(LogIndex_Err_PowerLowVoltage, &info->ErrorInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
        }
    }
    // 低压警告 (带迟滞)
    {
        uint8_t old = info->WarningInfo.bits.PowerLowVoltage;
        hysteresis_update(&em->warn_power_low, udcSnap < WARN_VOLTAGE_LOW, HYST_ASSERT_WARN_POWER, HYST_DEASSERT_WARN_POWER);
        info->WarningInfo.bits.PowerLowVoltage = em->warn_power_low.state;
        if(info->WarningInfo.bits.PowerLowVoltage && !old)
        {
            Log_WarnWithParam(LogIndex_Warn_PowerLowVoltage, &info->WarningInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_WARN, (uint8_t*)&info->WarningInfo.us, 2);
        }
    }

    // 电源高压 (错误)
    {
        uint8_t old = info->ErrorInfo.bits.PowerHighVoltage;
        hysteresis_update(&em->power_high, udcSnap > ERR_VOLTAGE_HIGH, HYST_ASSERT_POWER, HYST_DEASSERT_POWER);
        info->ErrorInfo.bits.PowerHighVoltage = em->power_high.state;
        info->NextMode = em->power_high.state ? MM_Error : info->NextMode;
        if(info->ErrorInfo.bits.PowerHighVoltage && !old)
        {
            Log_ErrorWithParam(LogIndex_Err_PowerHighVoltage, &info->ErrorInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
        }
    }
    // 高压警告 (带迟滞) — 新增
    {
        uint8_t old = info->WarningInfo.bits.PowerHighVoltage;
        hysteresis_update(&em->warn_power_high, udcSnap > WARN_VOLTAGE_HIGH, HYST_ASSERT_WARN_POWER_HIGH, HYST_DEASSERT_WARN_POWER_HIGH);
        info->WarningInfo.bits.PowerHighVoltage = em->warn_power_high.state;
        if(info->WarningInfo.bits.PowerHighVoltage && !old)
        {
            Log_WarnWithParam(LogIndex_Warn_PowerHighVoltage, &info->WarningInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_WARN, (uint8_t*)&info->WarningInfo.us, 2);
        }
    }

    // 温度错误 (带迟滞)
    {
        uint8_t old = info->ErrorInfo.bits.TemperatureHigh;
        hysteresis_update(&em->temp_high, tempSnap > ERR_TEMP_HIGH, HYST_ASSERT_TEMP, HYST_DEASSERT_TEMP);
        info->ErrorInfo.bits.TemperatureHigh = em->temp_high.state;
        info->NextMode = em->temp_high.state ? MM_Error : info->NextMode;
        if(info->ErrorInfo.bits.TemperatureHigh && !old)
        {
            Log_ErrorWithParam(LogIndex_Err_TemperatureHigh, &info->ErrorInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
        }
    }
    // 温度警告 (带迟滞)
    {
        uint8_t old = info->WarningInfo.bits.TemperatureHigh;
        hysteresis_update(&em->warn_temp_high, tempSnap > WARN_TEMP_HIGH, HYST_ASSERT_WARN_TEMP, HYST_DEASSERT_WARN_TEMP);
        info->WarningInfo.bits.TemperatureHigh = em->warn_temp_high.state;
        if(info->WarningInfo.bits.TemperatureHigh && !old)
        {
            Log_WarnWithParam(LogIndex_Warn_TemperatureHigh, &info->WarningInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_WARN, (uint8_t*)&info->WarningInfo.us, 2);
        }
    }

    // 过流错误 (带迟滞)
    {
        uint8_t old = info->ErrorInfo.bits.OverCurrent;
        hysteresis_update(&em->overcurrent, iqAbs > info->MaxCurrent* ERR_OVERCURRENT_FACTOR, HYST_ASSERT_CURRENT, HYST_DEASSERT_CURRENT);
        info->ErrorInfo.bits.OverCurrent = em->overcurrent.state;
        info->NextMode = em->overcurrent.state ? MM_Error : info->NextMode;
        if(info->ErrorInfo.bits.OverCurrent && !old)
        {
            Log_ErrorWithParam(LogIndex_Err_OverCurrent, &info->ErrorInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_ERR, (uint8_t*)&info->ErrorInfo.us, 2);
        }
    }
    // 过流警告 (带迟滞，仅运行模式有效)
    {
        uint8_t old = info->WarningInfo.bits.OverCurrent;
        if(info->CurMode != MM_NULL)
            hysteresis_update(&em->warn_overcurrent, iqAbs > info->MaxCurrent * WARN_OVERCURRENT_FACTOR, HYST_ASSERT_WARN_CURRENT, HYST_DEASSERT_WARN_CURRENT);
        else
            hysteresis_update(&em->warn_overcurrent, 0, HYST_ASSERT_WARN_CURRENT, HYST_DEASSERT_WARN_CURRENT);
        info->WarningInfo.bits.OverCurrent = em->warn_overcurrent.state;
        if(info->WarningInfo.bits.OverCurrent && !old)
        {
            Log_WarnWithParam(LogIndex_Warn_OverCurrent, &info->WarningInfo.us);
            SP_EventNotify(&info->sp, SP_EVENT_WARN, (uint8_t*)&info->WarningInfo.us, 2);
        }
    }

    /* 相电流不平衡 — ISR 中置位，此处处理停机清除 */
    if(info->WarningInfo.bits.PhaseImbalance && info->CurMode == MM_NULL)
        info->WarningInfo.bits.PhaseImbalance = 0;
}

