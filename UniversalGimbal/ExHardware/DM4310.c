/**
 * @attention   采用UTF-8字符集编码
 * @brief       达妙4310电机接口
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     DM4310电机的维护函数
 *              采用Motor的SpecialData指向顺序表的不同成员 进而存储了达妙电机特殊的数据 进而统一了不同电机
 */

#include "header.h"

typedef struct
{
    DM4310_t* Parent;

    int RxID;
    int TxID;
    int isEnable;
    int ErrorFlag;
} DM4310_Special_t;

#define DM4310_LIST_MAX_LENGTH 4
int DM4310_ListCounter = 0;
DM4310_Special_t DM4310_List[DM4310_LIST_MAX_LENGTH] = { 0 };

/// @brief DM4310初始化
/// @param motor    电机结构体
/// @param RxID     DM4310反馈报文的CANID 对应上位机中的MasterID
/// @param TxID     DM4310控制报文的CANID 对应上位机中的CANID
void DM4310_Init(DM4310_t* motor, int RxID, int TxID, float kP, float kD)
{
    motor->Type = MOTOR_TYPE_DM4310;
    motor->EncoderResolution = 65536; /* P_MAX = pi，反馈覆盖一圈。 */
    motor->GearRatio = 1.0f;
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

    if (DM4310_ListCounter < DM4310_LIST_MAX_LENGTH)
    {
        DM4310_List[DM4310_ListCounter].Parent = motor;
        DM4310_List[DM4310_ListCounter].RxID = RxID;
        DM4310_List[DM4310_ListCounter].TxID = TxID;
        motor->MIT_Data.kp = kP;
        motor->MIT_Data.kd = kD;
        motor->MIT_Data.TargetPos = 0;
        motor->MIT_Data.TargetVel = 0;
        motor->MIT_Data.TorqueFF  = 0;
        DM4310_List[DM4310_ListCounter].isEnable = RESET;
        DM4310_List[DM4310_ListCounter].ErrorFlag = 0;

        motor->SpecialData = &DM4310_List[DM4310_ListCounter];
        DM4310_ListCounter++;
    }
}

/// @brief 由于DM4310的ID需要手动设置 不具有一致性 因此调用此函数来查找有无对应ID的DM4310 再进一步进行更新
/// @param ID   报文的CANID
/// @param data 报文数据
void DM4310_TryUpdate(int ID, uint8_t data[8])
{
    for (int i = 0; i < DM4310_LIST_MAX_LENGTH; i++)
    {
        if (DM4310_List[i].Parent != NULL && DM4310_List[i].RxID == ID)
        {
            DM4310_Update(DM4310_List[i].Parent, data);
            return;
        }
    }
}

void DM4310_Update(DM4310_t* motor, uint8_t data[8])
{
    DM4310_Special_t* DM4310_Special = motor->SpecialData;

    DM4310_Special->ErrorFlag = data[0] >> 4;

    uint16_t p_int = (data[1] << 8) | (data[2]);
    uint16_t v_int = (data[3] << 4) | (data[4] >> 4);
    uint16_t t_int = ((data[4] & 0xF) << 8) | (data[5]);

    motor->MIT_Data.RealPosRad = uint_to_float(p_int, DM_P_MIN, DM_P_MAX, 16);
    motor->MIT_Data.RealVelRad = uint_to_float(v_int, DM_V_MIN, DM_V_MAX, 12);

    motor->Position.Real = p_int;
    motor->Current.Real = t_int;
    motor->Speed.Real = (int)(motor->MIT_Data.RealVelRad * 60.0f / (2.0f * PI));
    motor->Torque.Real = uint_to_float(t_int, DM_T_MIN, DM_T_MAX, 12);

    motor->Temperature = data[6] > data[7] ? data[6] : data[7];
    motor->LastOnlineTick = HAL_GetTick();
}

/// @brief MIT 物理量接口：TargetPos(rad)、TargetVel(rad/s)、TorqueFF(N*m)
/// @param motor 电机结构体
void DM4310_MitOutput(DM4310_t* motor)
{
    DM4310_Special_t* DM4310_Special = motor->SpecialData;
    
    if (!DM4310_Special->isEnable)
    {
        DM4310_Enable(motor);
        return;
    }

    float p_des = motor->MIT_Data.TargetPos;
    float v_des = motor->MIT_Data.TargetVel;
    float kp    = motor->MIT_Data.kp;
    float kd    = motor->MIT_Data.kd;
    float t_ff  = motor->MIT_Data.TorqueFF;

    uint16_t pos_int = float_to_uint(p_des, DM_P_MIN, DM_P_MAX, 16);
    uint16_t vel_int = float_to_uint(v_des, DM_V_MIN, DM_V_MAX, 12);
    uint16_t kp_int  = float_to_uint(kp, 0.0f, 500.0f, 12);
    uint16_t kd_int  = float_to_uint(kd, 0.0f, 5.0f, 12);
    uint16_t tor_int = float_to_uint(t_ff, DM_T_MIN, DM_T_MAX, 12);

    CAN_TxHeaderTypeDef TxMessage = { 0 };
    uint8_t Data[8] = { 0 };

    TxMessage.StdId = DM4310_Special->TxID;
    TxMessage.DLC = 8;

    Data[0] = (pos_int >> 8);
    Data[1] = pos_int;
    Data[2] = (vel_int >> 4);
    Data[3] = ((vel_int & 0xF) << 4) | (kp_int >> 8);
    Data[4] = kp_int;
    Data[5] = (kd_int >> 4);
    Data[6] = ((kd_int & 0xF) << 4) | (tor_int >> 8);
    Data[7] = tor_int;

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void DM4310_Enable(DM4310_t* motor)
{
    DM4310_Special_t* DM4310_Special = motor->SpecialData;
    
	CAN_TxHeaderTypeDef TxMessage = { 0 };
	uint8_t Data[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC };

	TxMessage.StdId = DM4310_Special->TxID;
	TxMessage.DLC = 8;

    uint32_t TxFifoUsed;
    if (HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed) == HAL_OK)
        DM4310_Special->isEnable = SET;
}

void DM4310_Disable(DM4310_t* motor)
{
    DM4310_Special_t* DM4310_Special = motor->SpecialData;
    
	CAN_TxHeaderTypeDef TxMessage = { 0 };
	uint8_t Data[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD };

	TxMessage.StdId = DM4310_Special->TxID;
	TxMessage.DLC = 8;

    uint32_t TxFifoUsed;
    if (HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed) == HAL_OK)
        DM4310_Special->isEnable = RESET;
}

void DM4310_SetZero(DM4310_t* motor)
{
    DM4310_Special_t* DM4310_Special = motor->SpecialData;
    
	CAN_TxHeaderTypeDef TxMessage = { 0 };
	uint8_t Data[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE };

	TxMessage.StdId = DM4310_Special->TxID;
	TxMessage.DLC = 8;

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

// static uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
// {
//     float span = x_max - x_min;
//     float offset = x_min;
//     if (x > x_max)
//     {
//         x = x_max;
//     }

//     if (x < x_min)
//     {
//         x = x_min;
//     }

//     return (uint16_t)( (x - offset) * ( (float)( (1 << bits) - 1 ) ) / span );
// }

// static float uint_to_float(int x_int, float x_min, float x_max, int bits)
// {
//     float span = x_max - x_min;
//     float offset = x_min;
//     return ((float)x_int * span / (float)((1 << bits) - 1)) + offset;
// }
