/**
 * @attention   采用UTF-8字符集编码
 * @brief       超级电容
 * @authors     北工大PIP战队 严博凯
 * @version     v1.0
 * @date        2024-10-26
 * @details     
 */

#include "header.h"

SuperCap_t SuperCap = { 0 };

void SuperCap_SendRemotePower(void)
{
    CAN_TxHeaderTypeDef TxMessage = { 0 };

    TxMessage.RTR = CAN_RTR_REMOTE;
    TxMessage.DLC = 0;
    uint32_t TxFifoUsed;
    TxMessage.StdId = 0x612;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, NULL, &TxFifoUsed);
    TxMessage.StdId = 0x611;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, NULL, &TxFifoUsed);
}

void SuperCap_SendRemoteState(void)
{
    CAN_TxHeaderTypeDef TxMessage = { 0 };

    TxMessage.RTR = CAN_RTR_REMOTE;
    TxMessage.DLC = 0;
    uint32_t TxFifoUsed;
    TxMessage.StdId = 0x612;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, NULL, &TxFifoUsed);
    TxMessage.StdId = 0x611;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, NULL, &TxFifoUsed);
}

void SuperCap_SendInputPower(void)
{
    CAN_TxHeaderTypeDef TxMessage = { 0 };
    uint8_t Data[8] = { 0 };

    uint16_t Set = (uint16_t)(ConstrainF(SuperCap.InputPower.Set, 150.f, 50.f) * 100.f);

    TxMessage.DLC = 8;
    TxMessage.StdId = 0x601;
    Data[0] = Set >> 8;
    Data[1] = Set;
    Data[2] = 0;
    Data[3] = 0;
    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void SuperCap_SendOutputVoltage(void)
{
    CAN_TxHeaderTypeDef TxMessage = { 0 };
    uint8_t Data[8] = { 0 };

    uint16_t Set = (uint16_t)(ConstrainF(SuperCap.OutputVoltage.Set, 24.f, 6.f) * 100.f);

    TxMessage.DLC = 8;
    TxMessage.StdId = 0x602;
    Data[0] = Set >> 8;
    Data[1] = Set;
    Data[2] = 0;
    Data[3] = 0;
    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void SuperCap_RxCallback(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case 0x610:
      SuperCap.State.Raw = data[0] << 8 | data[1];
      SuperCap.Fault.Raw = data[2] << 8 | data[3];
      break;
    case 0x611:
      SuperCap.InputPower.Real = (int16_t)(data[0] << 8 | data[1]) * 0.01f;
      SuperCap.InputVoltage.Real = (int16_t)(data[2] << 8 | data[3]) * 0.01f;
      SuperCap.InputCurrent.Real = (int16_t)(data[4] << 8 | data[5]) * 0.01f;
      break;
    case 0x612:
      SuperCap.OutputPower.Real = (int16_t)(data[0] << 8 | data[1]) * 0.01f;
      SuperCap.OutputVoltage.Real = (int16_t)(data[2] << 8 | data[3]) * 0.01f;
      SuperCap.OutputCurrent.Real = (int16_t)(data[4] << 8 | data[5]) * 0.01f;
      break;
    default:
      break;
    }
}
