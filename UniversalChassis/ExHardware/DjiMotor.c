/**
 * @attention   采用UTF-8字符集编码
 * @brief       大疆电机接口
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     M3508 M2006 GM6020等电机的通用维护函数
 *              采用注册机制维护了一个索引表 进而统一了不同电机
 */

#include "header.h"

// 大疆电机的列表 对应三个CANID 用于统一发送 在各电机子类的初始化函数中被注册进入列表
// 修改电调ID后只需修改电机初始化时的ID 理论上无需维护本文件
DjiMotor_t *DjiMotor_CanID_0x1FF_List[4] = {NULL};
DjiMotor_t *DjiMotor_CanID_0x200_List[4] = {NULL};
DjiMotor_t *DjiMotor_CanID_0x2FF_List[3] = {NULL};

void M3508_Init(M3508_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M3508;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 3591.f / 187.f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void M3508P100_Init(M3508_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M3508;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 100.f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void M3508P14_Init(M3508_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M3508;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 14;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void M2006_Init(M2006_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M2006;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 36.f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void GM6020_Init(GM6020_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_GM6020;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 1;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x1FF_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 7)
        DjiMotor_CanID_0x2FF_List[ID - 5] = motor;
}

/// @brief 将DJI电机的电调电流值转换为实际电流值
/// @param range
/// @param raw
/// @return real current
float DjiMotor_Current_Command2Real(int32_t command_range, float Real_range, int32_t raw)
{
    if (raw > command_range)
        raw = command_range;
    else if (raw < -command_range)
        raw = -command_range;
    return ((float)raw / (float)command_range) * Real_range;
}

/// @brief 将实际电流值转换为DJI电机的电调电流值
/// @param command_range
/// @param Real_range
/// @param real
/// @return int32_t
int32_t DjiMotor_Current_Real2Command(int32_t command_range, float Real_range, float real)
{
    if (real > Real_range)
        real = Real_range;
    else if (real < -Real_range)
        real = -Real_range;
    return (real / Real_range) * command_range;
}

/// @brief 电机功率估计
/// @param motor  电机指针
/// @param Real_current  电流值,单位:A
/// @param Omega  角速度，单位:rad/s
/// @return void
void DjiMotor_PowerEstimate(Motor_t *motor)
{
    DjiMotor_PowerControl_t *DjiMotor_PowerControl = motor->SpecialData;
    float Real_current = DjiMotor_Current_Command2Real(16384, 20, motor->Current.Real);
    float Omega = RPM2Rads(motor->Speed.Real);
    DjiMotor_PowerControl->PowerEstiValue = DjiMotor_PowerControl->PowerEstiPara.Power_K_0 * Real_current * Omega + DjiMotor_PowerControl->PowerEstiPara.Power_K_1 * Real_current + DjiMotor_PowerControl->PowerEstiPara.Power_K_2 * Real_current * Real_current + DjiMotor_PowerControl->PowerEstiPara.Power_A;
}

/// @brief DJI电机功率控制
/// @param motor
void DjiMotor_PowerControl_Calc(Motor_t *motor, float PowerLimitFactor)
{
    DjiMotor_PowerControl_t *DjiMotor_PowerControl = motor->SpecialData;
    float RealCurrent, Omega;
    RealCurrent = DjiMotor_Current_Command2Real(16384, 20, motor->Current.Real);
    Omega = RPM2Rads(motor->Speed.Real);

    // 若功率为正则考虑功率控制限制
    if (DjiMotor_PowerControl->PowerEstiValue > 0.0f)
    {
        if (PowerLimitFactor >= 1.0f)
        {
            DjiMotor_PowerControl->TargetCurrent = RealCurrent; // 无需功率控制，直接输出目标电流
        }
        else
        {
            // 需要功率控制

            // 根据功率估计公式解一元二次方程求电流值
            float a = DjiMotor_PowerControl->PowerEstiPara.Power_K_2;
            float b = DjiMotor_PowerControl->PowerEstiPara.Power_K_0 * Omega;
            float c = DjiMotor_PowerControl->PowerEstiPara.Power_A + DjiMotor_PowerControl->PowerEstiPara.Power_K_1 * Omega * Omega - PowerLimitFactor * DjiMotor_PowerControl->PowerEstiValue;
            float delta, h;
            delta = b * b - 4 * a * c;
            if (delta < 0.0f) // 无解
            {
                DjiMotor_PowerControl->TargetCurrent = 0.0f;
            }
            else
            {
                arm_sqrt_f32(delta, &h);
                float result_1, result_2;
                result_1 = (-b + h) / (2.0f * a);
                result_2 = (-b - h) / (2.0f * a);

                // 两个潜在的可行电流值, 取绝对值最小的那个
                if ((result_1 > 0.0f && result_2 < 0.0f) || (result_1 < 0.0f && result_2 > 0.0f))
                {
                    if ((DjiMotor_PowerControl->TargetCurrent > 0.0f && result_1 > 0.0f) || (DjiMotor_PowerControl->TargetCurrent < 0.0f && result_1 < 0.0f))
                        DjiMotor_PowerControl->TargetCurrent = result_1;
                    else
                        DjiMotor_PowerControl->TargetCurrent = result_2;
                }
                else
                {
                    if (abs(result_1) < abs(result_2))
                        DjiMotor_PowerControl->TargetCurrent = result_1;
                    else
                        DjiMotor_PowerControl->TargetCurrent = result_2;
                }
            }
        }
    }
    motor->Current.Set = DjiMotor_Current_Real2Command(16384, 20, DjiMotor_PowerControl->TargetCurrent); // 转换为电调电流值
}

/// @brief 更新电机数据
/// @param motor
/// @param data
/// @return void
void DjiMotor_Update(DjiMotor_t *motor, uint8_t data[8])
{
    motor->Position.Real = (int16_t)((data[0] << 8) | data[1]);
    motor->Speed.Real = (int16_t)((data[2] << 8) | data[3]);
    motor->Current.Real = (int16_t)((data[4] << 8) | data[5]);
    if (motor->Type != MOTOR_TYPE_M2006)
        motor->Temperature = data[6];

    motor->LastOnlineTick = HAL_GetTick();
}

void DjiMotor_OfflineDetect(DjiMotor_t *motor)
{
    uint32_t Timelag = 0;

    Timelag = HAL_GetTick() - motor->LastOnlineTick;
    if (Timelag > 2000)
    {
        motor->isOffline = SET;
    }
    else
    {
        motor->isOffline = RESET;
    }
}

void DjiMotor_CanID_0x1FF_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[8] = {0};

    TxMessage.StdId = 0x1FF;
    TxMessage.DLC = 8;

    for (int i = 0; i < 4; i++)
    {
        if (DjiMotor_CanID_0x1FF_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x1FF_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x1FF_List[i]->Current.Set);
        }
    }
    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void DjiMotor_CanID_0x200_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[8] = {0};

    TxMessage.StdId = 0x200;
    TxMessage.DLC = 8;

    for (int i = 0; i < 4; i++)
    {
        if (DjiMotor_CanID_0x200_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x200_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x200_List[i]->Current.Set);
        }
    }

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void DjiMotor_CanID_0x2FF_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[8] = {0};

    TxMessage.StdId = 0x2FF;
    TxMessage.DLC = 8;

    for (int i = 0; i < 3; i++)
    {
        if (DjiMotor_CanID_0x2FF_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x2FF_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x2FF_List[i]->Current.Set);
        }
    }

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}
