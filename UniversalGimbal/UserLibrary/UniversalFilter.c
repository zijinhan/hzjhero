/**
 * @attention   采用UTF-8字符集编码
 * @brief       通用滤波器库
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-24
 * @details     实现了通用的滤波器
 */

#include "header.h"

/// @brief 一阶IIR低通滤波器初始化
/// @param filter       滤波器类
/// @param deltaTime    采样周期
/// @param cutOffFreq   截止频率
void LPF_1stOrderIIR_Init(LPF_1stOrderIIR_t* filter, float deltaTime, float cutOffFreq)
{
    filter->DeltaTime = deltaTime;
    filter->Factor = filter->DeltaTime * 2 * PI * cutOffFreq;

    filter->Output = 0;
}

void LPF_1stOrderIIR_Update(LPF_1stOrderIIR_t* filter, float value)
{
    if (filter->Factor > 1) //不满足采样定理
        filter->Output = value;

    filter->Output = filter->Factor * value + (1 - filter->Factor) * filter->Output;
}
