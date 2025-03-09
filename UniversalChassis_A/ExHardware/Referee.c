/**
 * @attention   采用UTF-8字符集编码
 * @brief       裁判系统读取
 * @authors     北工大PIP战队 李君豪 孙绍博 冯星侨 樊郡捷
 * @version     v1.1
 * @date        2025-03-08
 * @details
 */

 #include "header.h"

 uint8_t RefereeRxBuf[192];
 Referee_t Referee = { 0 };
 
 void Referee_Init(void)
 {
     Referee.LastOnlineTick = 0;
     Referee.ErrorCount = 0;
 
     HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RefereeRxBuf, 192);
     __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
 }
 
 void Referee_RxCallback(uint8_t* rxBuf, int rxSize)
 {
     //寻找帧头
     if (rxBuf[0] != 0xA5)
     {
         for (int i = 0; i < rxSize; i++)
         {
             rxBuf++;
             rxSize--;
             if (rxBuf[0] == 0xA5)
                 break;
         }
     }
 
     int DataLength = (rxBuf[1]) | (rxBuf[2] << 8);
     if (rxSize < 5 ||   //帧头至少5字节
         rxSize < 5 + 2 + DataLength + 2)
     {
         memcpy(RefereeRxBuf, rxBuf, rxSize);
         HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RefereeRxBuf + rxSize, 192 - rxSize); //继续接收丢失的部分
         __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
         return;
     }
 
     if (!CRC8_VerifyChecksum(rxBuf, 5) ||                        //帧头CRC8
         !CRC16_VerifyChecksum(rxBuf, 5 + 2 + DataLength + 2))    //数据CRC16
     {
         Referee.ErrorCount++;
         HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RefereeRxBuf, 192);
         __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
         return;
     }
     Referee.PackageCount++;
     Referee.LastOnlineTick = HAL_GetTick();
 
     GimbalBoard_SendReferee(rxBuf);
 
     int CmdId = (rxBuf[5]) | (rxBuf[6] << 8);
     uint8_t* Data = &rxBuf[7];
     switch (CmdId)
     {
     case 0x0001:
         memcpy(&Referee.GameStatus, Data, 11);
         break;
     case 0x0002:
         memcpy(&Referee.GameResult, Data, 1);
         break;
     case 0x0003:
         memcpy(&Referee.GameRobotHP, Data, 32);
         break;
     case 0x0101:
         memcpy(&Referee.EventData, Data, 4);
         break;
     case 0x0102:
         memcpy(&Referee.ExtSupplyProjectileAction, Data, 4);
         break;
     case 0x0104:
         memcpy(&Referee.RefereeWarning, Data, 3);
         break;
     case 0x0105:
         memcpy(&Referee.DartInfo, Data, 3);
         break;
     case 0x0201:
         memcpy(&Referee.RobotStatus, Data, 13);
         break;
     case 0x0202:
         memcpy(&Referee.PowerHeatData, Data, 16);
         break;
     case 0x0203:
         memcpy(&Referee.RobotPos, Data, 12);
         break;
     case 0x0204:
         memcpy(&Referee.Buff, Data, 6);
         break;
     case 0x0205:
         memcpy(&Referee.AirSupportData, Data, 2);
         break;
     case 0x0206:
         memcpy(&Referee.HurtData, Data, 1);
         switch (Referee.HurtData.ArmorId)
         {
         case 0:
             Referee.LastHurtTick.Front = HAL_GetTick();
             break;
         case 1:
             Referee.LastHurtTick.Left = HAL_GetTick();
             break;
         case 2:
             Referee.LastHurtTick.Back = HAL_GetTick();
             break;
         case 3:
             Referee.LastHurtTick.Right = HAL_GetTick();
             break;
         default:
             break;
         }
         break;
     case 0x0207:
         memcpy(&Referee.ShootData, Data, 7);
         break;
     case 0x0208:
         memcpy(&Referee.ProjectileAllowance, Data, 6);
         break;
     case 0x0209:
         memcpy(&Referee.RfidStatus, Data, 4);
         break;
     case 0x020A:
         memcpy(&Referee.DartClientCmd, Data, 6);
         break;
     case 0x020B:
         memcpy(&Referee.GroundRobotPosition, Data, 40);
         break;
     case 0x020C:
         memcpy(&Referee.RadarMarkData, Data, 6);
         break;
     case 0x020D:
         memcpy(&Referee.SentryInfo, Data, 6);
         break;
     case 0x020E:
         memcpy(&Referee.RadarInfo, Data, 1);
         break;
     case 0x0301:
         break;
     case 0x0303:
         memcpy(&Referee.MapCommand, Data, 12);
         break;
     default:
         break;
     }
 
     rxBuf += 5 + 2 + DataLength + 2;
     rxSize -= 5 + 2 + DataLength + 2;
     if (rxSize > 0)
     {
         Referee.StickyCount++;
         Referee_RxCallback(rxBuf, rxSize);
     }
     else
     {
         HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RefereeRxBuf, 192);
         __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
     }
 }
 