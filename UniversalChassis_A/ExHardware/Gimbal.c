/**
 * @attention   采用UTF-8字�?�集编码
 * @brief       云台接口
 * @authors     北工�?PIP战队 樊郡�?
 * @version     v1.0
 * @date        2024-10-14
 * @details     负责实现上下板通信逻辑
 */

#include "header.h"

Gimbal_t Gimbal;

void Gimbal_Init(void)
{
    GM6020_Init(&Gimbal.MotorYaw, 1);
    
    Gimbal.LastOnlineTick = 0;
}

/// @brief 接收云台�?发的DBUS数据 将其重组成完整数�?包后 交由DBUS模块进�?�解�?
/// @param canHeader    CAN报文�?
/// @param data         数据
void GimbalBoard_ReceiveDBUS(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    static unsigned DbusCanMessageFlag = 0; //CAN标准报文�?能传�?8�?字节 上下板通信将DBUS数据拆分为三�?�?

    switch (canHeader->StdId)
    {
    case BOARD_COMM_DBUS_PAD_CANID:
        memcpy(&DbusBuf[0], &data[0], 6);
        memcpy(&DbusBuf[16], &data[6], 2);
        DbusCanMessageFlag |= (1 << 0);
        break;
    case BOARD_COMM_DBUS_MOUSE_CANID:
        memcpy(&DbusBuf[6], &data[0], 8);
        DbusCanMessageFlag |= (1 << 1);
        break;
    case BOARD_COMM_DBUS_KEY_CANID:
        memcpy(&DbusBuf[14], &data[0], 2);
        DbusCanMessageFlag |= (1 << 2);
        break;
    default:
        break;
    }

    if (DbusCanMessageFlag == 0x7)
    {
        DbusCanMessageFlag = 0;
        RC_DBUS_RxCallback();
    }
}

/// @brief 接收云台转发的DBUS数据 将其重组成完整数据包后 交由DBUS模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveVTM(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    static unsigned VtmCanMessageFlag = 0; //CAN标准报文只能传输8个字节 上下板通信将DBUS数据拆分为三个包

    switch (canHeader->StdId)
    {
    case BOARD_COMM_DBUS_MOUSE_CANID:
        memcpy(&VtmBuf[0], &data[0], 8);
        VtmCanMessageFlag |= (1 << 0);
        break;
    case BOARD_COMM_DBUS_KEY_CANID:
        memcpy(&VtmBuf[8], &data[0], 2);
        VtmCanMessageFlag |= (1 << 1);
        break;
    default:
        break;
    }

    if (VtmCanMessageFlag == 0x3)
    {
        VtmCanMessageFlag = 0;
        RC_VTM_RxCallback();
    }
}
/// @brief 接收云台�?发的视�?�遥控数�? 将其重组成完整数�?包后 交由视�?�遥控模块进行解�?
/// @param canHeader    CAN报文�?
/// @param data         数据
void GimbalBoard_ReceiveRcVision(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    static unsigned RcVisionCanMessageFlag = 0;

    switch (canHeader->StdId)
    {
    case BOARD_COMM_RC_VISION_MOUSE_CANID:
        memcpy(&RC_Vision_RxBuf[0], &data[0], 8);
        RcVisionCanMessageFlag |= (1 << 0);
        break;
    case BOARD_COMM_RC_VISION_KEY_CANID:
        memcpy(&RC_Vision_RxBuf[8], &data[0], 2);
        RcVisionCanMessageFlag |= (1 << 1);
        break;
    default:
        break;
    }

    if (RcVisionCanMessageFlag == 0x3)
    {
        RcVisionCanMessageFlag = 0;
        RC_Vision_RxCallback();
    }
}

void GimbalBoard_ReceiveYawOutput(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_YAW_OUTPUT_CANID:
        Gimbal.MotorYaw.Current.Set = (int16_t)((data[0] << 8) | data[1]);
        Gimbal_Output();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveError(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_ERROR_CANID:
        Daemon.ErrorFlag &= ~0xFFFF0000;    //清空�?16�?
        Daemon.ErrorFlag |= ((data[0] << 8) | data[1]) << 16;
        Gimbal.LastOnlineTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveState(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_STATE_CANID:
        Gimbal.FrictionOn = (data[0] & (1 << 0)) ? SET : RESET;
        Gimbal.ShootingOn = (data[0] & (1 << 1)) ? SET : RESET;
        Gimbal.AimingOn = (data[0] & (1 << 2)) ? SET : RESET;
        Gimbal.AimingInvRotateEnable = (data[0] & (1 << 3)) ? SET : RESET;
        Gimbal.isNucOnline = (data[0] & (1 << 4) ? SET : RESET);
        Gimbal.isBoxOn = (data[0] & (1 << 5) ? SET : RESET);
        Gimbal.VisionMode = (VisionMode_t)data[1];
        Gimbal.VisionTargetID = data[2] - 10;
        break;
    default:
        break;
    }
}

void ChassisBoard_ReceiveShooting(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_SHOOTING_CANID:
   // Shooting_Once();    
	Shooting.Feeding.isEnable = (data[0] >> 0) & 0x1;
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveFusionInsSpeed(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_FUSION_INS_SPEED_CANID:
        FusionINS.Robot.Speed.FB = (int16_t)((data[0] << 8) | data[1]) / 32768.f * 4.f;
        FusionINS.Robot.Speed.LR = (int16_t)((data[2] << 8) | data[3]) / 32768.f * 4.f;
        FusionINS.World.Speed.X = (int16_t)((data[4] << 8) | data[5]) / 32768.f * 4.f;
        FusionINS.World.Speed.Y = (int16_t)((data[6] << 8) | data[7]) / 32768.f * 4.f;
        break;
    default:
        break;
    }
}

/// @brief 每当底盘接收到裁判数据的时候 将其转发至云台  
void GimbalBoard_SendReferee(const uint8_t* RefereeRxBuf)
{
    static int BufUsing = 0;    //使用双缓冲区 避免粘包后连续发送导致互相覆盖

    int dataLen = (RefereeRxBuf[1]) | (RefereeRxBuf[2] << 8);
    int totalLen = 5 + 2 + dataLen + 2;

    BufUsing = BufUsing == 0 ? 1 : 0;

    int offset = 0;
    unsigned int packIndex = 0; // 用于标记发送第几个分包
    while (offset < totalLen)
    {
        BoardCommCanMail_t* pMail = (BoardCommCanMail_t*)osMailCAlloc(BoardCommTxMailQueue, 0);
        if (pMail != NULL)
        {
            pMail->ID = (BufUsing ? REFEREE_CAN_BUF1_BASE_ID : REFEREE_CAN_BUF2_BASE_ID) + packIndex;

            uint8_t remain = totalLen - offset;
            pMail->DLC = (remain > 8) ? 8 : remain;

            // 拷贝数据并放入发送队列  
            memcpy(pMail->Data, &RefereeRxBuf[offset], pMail->DLC);
            osMailPut(BoardCommTxMailQueue, pMail);
        }
        offset += 8;
        packIndex++;
    }
}

void GimbalBoard_SendError(void)
{
    BoardCommCanMail_t* ErrorMail = (BoardCommCanMail_t*)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (ErrorMail != NULL)
    {
        ErrorMail->ID = BOARD_COMM_CHASSIS_ERROR_CANID;
        ErrorMail->DLC = 2;
        ErrorMail->Data[0] = (uint8_t)(Daemon.ErrorFlag >> 8);
        ErrorMail->Data[1] = (uint8_t)(Daemon.ErrorFlag);
        osMailPut(BoardCommTxMailQueue, ErrorMail);
    }
}

void GimbalBoard_SendSpeed(void)
{
    BoardCommCanMail_t* SpeedMail = (BoardCommCanMail_t*)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (SpeedMail != NULL)
    {
        SpeedMail->ID = BOARD_COMM_CHASSIS_ODOMETER_SPEED_CANID;
        SpeedMail->DLC = 8;
        memcpy(&SpeedMail->Data[0], (uint8_t*)&Controller.Move.FB.Real, 4);
        memcpy(&SpeedMail->Data[4], (uint8_t*)&Controller.Move.LR.Real, 4);
        osMailPut(BoardCommTxMailQueue, SpeedMail);
    }
}

void GimbalBoard_SendState(void)
{
    BoardCommCanMail_t* StateMail = (BoardCommCanMail_t*)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (StateMail != NULL)
    {
        StateMail->ID = BOARD_COMM_CHASSIS_STATE_CANID;
        StateMail->DLC = 5;
        StateMail->Data[0] = ((Controller.isSpinMode ? 1 : 0) << 0);
        StateMail->Data[1] = (Gimbal.MotorYaw.Position.Real >> 8);
        StateMail->Data[2] = (Gimbal.MotorYaw.Position.Real);
        StateMail->Data[3] = (Gimbal.MotorYaw.Speed.Real >> 8);
        StateMail->Data[4] = (Gimbal.MotorYaw.Speed.Real);
        osMailPut(BoardCommTxMailQueue, StateMail);
    }
}

void Gimbal_Output(void)
{
    DjiMotor_CanID_0x1FF_Output();
}
