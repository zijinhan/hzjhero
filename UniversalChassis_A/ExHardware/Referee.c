/**
 * @attention   采用UTF-8字符集编码
 * @brief       裁判系统读取
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2025-02-12
 * @details
 */

#include "header.h"

uint8_t RefereeRxBuf[192];
Referee_t Referee = { 0 };
uint8_t RefereeFlag = 0;

void Referee_Init(void)
{
    Referee.LastOnlineTick = 0;
    Referee.ErrorCount = 0;

    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RefereeRxBuf, 192);
}

void Referee_RxCallback(int size)
{
    int DataLength = (RefereeRxBuf[1]) | (RefereeRxBuf[2] << 8);
    if (size < 5 |                                                      //帧头5字节
        RefereeRxBuf[0] != 0xA5 |                                       //SOF
        !CRC8_VerifyChecksum(RefereeRxBuf, 5) |                         //CRC8
        !CRC16_VerifyChecksum(RefereeRxBuf, 5 + 2 + DataLength + 2))    //CRC16
    {
        Referee.ErrorCount++;
        HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RefereeRxBuf, 192);
        return;
    }
    Referee.LastOnlineTick = HAL_GetTick();
    
    RefereeFlag = 1;

    int CmdId = (RefereeRxBuf[5]) | (RefereeRxBuf[6] << 8);
    uint8_t* Data = &RefereeRxBuf[7];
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

    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, RefereeRxBuf, 192);
}
