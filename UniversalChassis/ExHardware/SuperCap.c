/**
 * @attention   采用UTF-8字符集编码
 * @brief       超级电容
 * @authors     北工大PIP战队 刘诗厚
 * @version     v1.2
 * @date        2025-10-6
 * @details     新版超级电容
 */

#include "header.h"

SuperCap_t SuperCap = {0};

void SuperCap_RxCallback(uint8_t data[8])
{
  SuperCap.Rx.errorCode = data[0];
  memcpy(&SuperCap.Rx.chassisPower, &data[1], sizeof(float));
  SuperCap.Rx.chassisPowerLimit = data[5] << 8 | data[6];
  SuperCap.Rx.capEnergy = data[7];

  SuperCap.LastOnlineTick = HAL_GetTick();
}

void SuperCap_SendMessage(void)
{
  CAN_TxHeaderTypeDef TxMessage = {0};
  uint32_t TxFifoUsed;
  TxMessage.DLC = 8;
  TxMessage.StdId = 0x61;

  HAL_CAN_AddTxMessage(&hcan1, &TxMessage, (uint8_t*)&SuperCap.Tx, &TxFifoUsed);
}
