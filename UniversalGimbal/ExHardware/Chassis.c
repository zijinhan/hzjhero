/**
 * @attention   采用UTF-8字符集编码
 * @brief       底盘接口
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     负责实现上下板通信逻辑
 *
 */

#include "header.h"

Chassis_t Chassis;

void Chassis_Init(void)
{
    Chassis.LastOnlineTick = 0;
}

void ChassisBoard_ReceiveError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_CHASSIS_ERROR_CANID:
        Daemon.ErrorFlag &= ~0x0000FFFF; // 清空低16位
        Daemon.ErrorFlag |= ((data[0] << 8) | data[1]);
        Chassis.LastOnlineTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void ChassisBoard_ReceiveState(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_CHASSIS_STATE_CANID:
        Chassis.isSpinMode = data[0] ? SET : RESET;
        break;
    default:
        break;
    }
}

void ChassisBoard_ReceiveShootingError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_CHASSIS_SHOOTING_CANID:
        Shooting.Errflag = data[0];
        Shooting.LastFeedbackTick = HAL_GetTick();
        Chassis.LastOnlineTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void ChassisBoard_ReceiveSpeed(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_CHASSIS_ODOMETER_SPEED_CANID:
        memcpy(&Controller.Move.FB.Real, &data[0], 4);
        memcpy(&Controller.Move.LR.Real, &data[4], 4);
        FusionKF_UpdateMeasurement(&FusionINS.KF, Controller.Move.FB.Real, Controller.Move.LR.Real);
        break;
    default:
        break;
    }
}

/// @brief 接收底盘转发的裁判数据 将其重组成完整数据包后 交由Referee模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveRefereeBuf1(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static uint8_t s_RefereeRxBuf[REFEREE_CAN_MAX_LEN] = {0}; // 累计接收的帧数据暂存
    static uint16_t s_BytesReceived = 0;                      // 当前已收到的总字节数
    static uint16_t s_TotalFrameLen = 0;                      // 维护当前整帧数据长度(还未确定的话为0)

    if (canHeader->StdId < REFEREE_CAN_BUF1_BASE_ID || canHeader->StdId >= REFEREE_CAN_BUF1_BASE_ID + REFEREE_CAN_MAX_PACKET)
        return;

    uint16_t packIndex = canHeader->StdId - REFEREE_CAN_BUF1_BASE_ID;

    if (packIndex > 24) // 24*8=192 字节，若超过则忽略
        return;

    uint16_t offset = packIndex * 8;
    uint8_t dlc = canHeader->DLC;

    if ((offset + dlc) <= REFEREE_CAN_MAX_LEN)
    {
        memcpy(&s_RefereeRxBuf[offset], data, dlc);

        // 更新“已收到的字节”计数：取最大覆盖范围
        uint16_t endPos = offset + dlc;
        if (endPos > s_BytesReceived)
        {
            s_BytesReceived = endPos;
        }
    }

    if ((s_TotalFrameLen == 0) && (s_BytesReceived >= 7))
    {
        uint16_t dataLen = (s_RefereeRxBuf[1]) | (s_RefereeRxBuf[2] << 8);
        s_TotalFrameLen = 5 + 2 + dataLen + 2; // 整个帧 = 帧头5 + DataLen2 + 有效载荷 + CRC16(2)
    }

    if ((s_TotalFrameLen != 0) && (s_BytesReceived >= s_TotalFrameLen))
    {
        memcpy(RefereeRxBuf, s_RefereeRxBuf, s_TotalFrameLen);
        Referee_RxCallback_Parsing(s_RefereeRxBuf, s_TotalFrameLen);

        // 调用完后重置相关状态，等待下一帧
        s_BytesReceived = 0;
        s_TotalFrameLen = 0;
    }
}

/// @brief 接收底盘转发的裁判数据 将其重组成完整数据包后 交由Referee模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveRefereeBuf2(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static uint8_t s_RefereeRxBuf[REFEREE_CAN_MAX_LEN] = {0}; // 累计接收的帧数据暂存
    static uint16_t s_BytesReceived = 0;                      // 当前已收到的总字节数
    static uint16_t s_TotalFrameLen = 0;                      // 维护当前整帧数据长度(还未确定的话为0)

    if (canHeader->StdId < REFEREE_CAN_BUF2_BASE_ID || canHeader->StdId >= REFEREE_CAN_BUF2_BASE_ID + REFEREE_CAN_MAX_PACKET)
        return;

    uint16_t packIndex = canHeader->StdId - REFEREE_CAN_BUF2_BASE_ID;

    if (packIndex > 24) // 24*8=192 字节，若超过则忽略
        return;

    uint16_t offset = packIndex * 8;
    uint8_t dlc = canHeader->DLC;

    if ((offset + dlc) <= REFEREE_CAN_MAX_LEN)
    {
        memcpy(&s_RefereeRxBuf[offset], data, dlc);

        // 更新“已收到的字节”计数：取最大覆盖范围
        uint16_t endPos = offset + dlc;
        if (endPos > s_BytesReceived)
        {
            s_BytesReceived = endPos;
        }
    }

    if ((s_TotalFrameLen == 0) && (s_BytesReceived >= 7))
    {
        uint16_t dataLen = (s_RefereeRxBuf[1]) | (s_RefereeRxBuf[2] << 8);
        s_TotalFrameLen = 5 + 2 + dataLen + 2; // 整个帧 = 帧头5 + DataLen2 + 有效载荷 + CRC16(2)
    }

    if ((s_TotalFrameLen != 0) && (s_BytesReceived >= s_TotalFrameLen))
    {
        memcpy(RefereeRxBuf, s_RefereeRxBuf, s_TotalFrameLen);
        Referee_RxCallback_Parsing(s_RefereeRxBuf, s_TotalFrameLen);

        // 调用完后重置相关状态，等待下一帧
        s_BytesReceived = 0;
        s_TotalFrameLen = 0;
    }
}

/**
 * @brief 接收底盘板转发的 Yaw 电机反馈，供控制及参数辨识使用。
 * @note 8 字节布局：[0..1]编码器，[2..3]转速，[4..5]电流，
 *       [6]温度，[7]底盘侧原始电机反馈有效标志。
 */
void ChassisBoard_ReceiveYawData(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_CHASSIS_YAWDATA_CANID:
        memcpy(&Gimbal.Yaw.Motor.Position.Real, &data[0], 2);
        memcpy(&Gimbal.Yaw.Motor.Speed.Real, &data[2], 2);
        memcpy(&Gimbal.Yaw.Motor.Current.Real, &data[4], 2);
        Gimbal.Yaw.Motor.Temperature = data[6];
        /* 只有原始反馈有效时才刷新在线时间，避免板间帧制造“假在线”。 */
        if (data[7])
        {
            Gimbal.Yaw.Motor.Torque.Real =
                Gimbal.Yaw.Motor.Current.Real *
                GM6020_TORQUE_PER_COUNT;
            Gimbal.Yaw.Motor.LastOnlineTick = HAL_GetTick();
        }
        else
        {
            Gimbal.Yaw.Motor.Current.Real = 0;
            Gimbal.Yaw.Motor.Torque.Real = 0.0f;
            Gimbal.Yaw.Motor.LastOnlineTick = 0U;
        }
        break;
    default:
        break;
    }
}

/*  以下为发送数据函数  */

/// @brief 每当云台接收到DBUS数据的时候 将其转发至底盘
void ChassisBoard_SendDBUS(void)
{
    BoardCommCanMail_t *PadMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (PadMail != NULL)
    {
        PadMail->ID = BOARD_COMM_DBUS_PAD_CANID;
        PadMail->DLC = 8;
        memcpy(&PadMail->Data[0], &DbusBuf[0], 6);  // ch0-ch3 s1 s2
        memcpy(&PadMail->Data[6], &DbusBuf[16], 2); // ch4
        osMailPut(BoardCommTxMailQueue, PadMail);
    }

    BoardCommCanMail_t *MouseMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (MouseMail != NULL)
    {
        MouseMail->ID = BOARD_COMM_DBUS_MOUSE_CANID;
        MouseMail->DLC = 8;
        memcpy(&MouseMail->Data[0], &DbusBuf[6], 8); // x y z l r
        osMailPut(BoardCommTxMailQueue, MouseMail);
    }

    BoardCommCanMail_t *KeyMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (KeyMail != NULL)
    {
        KeyMail->ID = BOARD_COMM_DBUS_KEY_CANID;
        KeyMail->DLC = 2;
        memcpy(&KeyMail->Data[0], &DbusBuf[14], 2); // key raw
        osMailPut(BoardCommTxMailQueue, KeyMail);
    }
}

/// @brief 每当云台接收到SBUS数据的时候 将其转发至底盘
void ChassisBoard_SendSBUS(void)
{
    extern uint8_t SbusBuf[SBUS_FRAME_LENGTH];
    extern uint8_t SbusForwardBuf[SBUS_FRAME_LENGTH - 2];

    static const uint16_t CanId[3] =
    {
        BOARD_COMM_SBUS_RAW1_CANID,
        BOARD_COMM_SBUS_RAW2_CANID,
        BOARD_COMM_SBUS_RAW3_CANID,
    };

    static const uint8_t Offset[3] = {1, 9, 17};
    static const uint8_t Length[3] = {8, 8, 7};

    BoardCommCanMail_t *Mail[3] = {NULL, NULL, NULL};

    for (uint8_t i = 0; i < 3; ++i)
    {
        Mail[i] = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);

        if (Mail[i] == NULL)
        {
            while (i > 0)
            {
                --i;
                osMailFree(BoardCommTxMailQueue, Mail[i]);
            }

            return;
        }
    }

    for (uint8_t i = 0; i < 3; ++i)
    {
        Mail[i]->ID = CanId[i];
        Mail[i]->DLC = Length[i];
        memcpy(Mail[i]->Data, &SbusForwardBuf[Offset[i] - 1], Length[i]);

        if (osMailPut(BoardCommTxMailQueue, Mail[i]) != osOK)
        {
            osMailFree(BoardCommTxMailQueue, Mail[i]);
        }
    }
}

void ChassisBoard_SendVTM(void)
{
    BoardCommCanMail_t *MouseMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (MouseMail != NULL)
    {
        MouseMail->ID = BOARD_COMM_VTM_MOUSE_CANID;
        MouseMail->DLC = 8;
        memcpy(&MouseMail->Data[0], &VtmBuf[8], 8); // x y z l r
        osMailPut(BoardCommTxMailQueue, MouseMail);
    }

    BoardCommCanMail_t *KeyMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (KeyMail != NULL)
    {
        KeyMail->ID = BOARD_COMM_VTM_KEY_CANID;
        KeyMail->DLC = 5;
        memcpy(&KeyMail->Data[0], &VtmBuf[16], 5); // key raw
        osMailPut(BoardCommTxMailQueue, KeyMail);
    }
    BoardCommCanMail_t *PadMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (PadMail != NULL)
    {
        PadMail->ID = BOARD_COMM_VTM_Pad_CANID;
        PadMail->DLC = 8;
        memcpy(&PadMail->Data[0], &VtmBuf[0], 8); // key raw
        osMailPut(BoardCommTxMailQueue, PadMail);
    }
}

/// @brief 每当云台接收到视觉控制链路的控制数据的时候 将其转发至底盘
void ChassisBoard_SendRcVision(void)
{
    BoardCommCanMail_t *MouseMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (MouseMail != NULL)
    {
        MouseMail->ID = BOARD_COMM_RC_VISION_MOUSE_CANID;
        MouseMail->DLC = 8;
        memcpy(&MouseMail->Data[0], &NUC.RC.Mouse, 8); // x y z l r
        osMailPut(BoardCommTxMailQueue, MouseMail);
    }

    BoardCommCanMail_t *KeyMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (KeyMail != NULL)
    {
        KeyMail->ID = BOARD_COMM_RC_VISION_KEY_CANID;
        KeyMail->DLC = 2;
        memcpy(&KeyMail->Data[0], &NUC.RC.Key.Raw, 2); // key raw
        osMailPut(BoardCommTxMailQueue, KeyMail);
    }
}

void ChassisBoard_SendYawOutput(float YawCurrentSet)
{
    BoardCommCanMail_t *YawOutputMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (YawOutputMail != NULL)
    {
        YawOutputMail->ID = BOARD_COMM_GIMBAL_YAW_OUTPUT_CANID;
        YawOutputMail->DLC = 2;
        int16_t YawCurrentSet_int16 = (int16_t)YawCurrentSet;
        YawOutputMail->Data[0] = (uint8_t)(YawCurrentSet_int16 >> 8);
        YawOutputMail->Data[1] = (uint8_t)YawCurrentSet_int16;
        osMailPut(BoardCommTxMailQueue, YawOutputMail);
    }
}

void ChassisBoard_SendError(void)
{
    BoardCommCanMail_t *ErrorMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (ErrorMail != NULL)
    {
        ErrorMail->ID = BOARD_COMM_GIMBAL_ERROR_CANID;
        ErrorMail->DLC = 2;
        ErrorMail->Data[0] = (uint8_t)(Daemon.ErrorFlag >> 8 >> 16);
        ErrorMail->Data[1] = (uint8_t)(Daemon.ErrorFlag >> 16);
        osMailPut(BoardCommTxMailQueue, ErrorMail);
    }
}

void ChassisBoard_SendState(void)
{
    BoardCommCanMail_t *StateMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (StateMail != NULL)
    {
        StateMail->ID = BOARD_COMM_GIMBAL_STATE_CANID;
        StateMail->DLC = 4;
        StateMail->Data[0] =
            ((Controller.FrictionOn ? 1 : 0) << 0) |
            ((Controller.ShootingOn ? 1 : 0) << 1) |
            ((Controller.AimingOn ? 1 : 0) << 2) |
            ((Controller.isBossMode ? 1 : 0) << 3) |
            ((HAL_GetTick() - Vision.NUC->LastOnlineTick < 200 ? 1 : 0) << 4) |
            //((Controller.isBoxOn ? 1 : 0) << 5) |
            ((Controller.isBossMode ? 1 : 0) << 6);
        StateMail->Data[1] = (int)Controller.VisionMode;
        StateMail->Data[2] = 10;
        StateMail->Data[3] = NUC.ShootingPremision;
        osMailPut(BoardCommTxMailQueue, StateMail);
    }
}

void ChassisBoard_SendShooting(GimbalCommand_e cmd)
{
    BoardCommCanMail_t *ShootingMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (ShootingMail != NULL)
    {
        ShootingMail->ID = BOARD_COMM_GIMBAL_SHOOTING_CANID;
        ShootingMail->DLC = 1;
        ShootingMail->Data[0] = (uint8_t)cmd;
        for (uint8_t i = 1; i < 8; ++i)
        {
            ShootingMail->Data[i] = 0;
        }
        osMailPut(BoardCommTxMailQueue, ShootingMail);
    }
}

void ChassisBoard_SendFusionInsSpeed(void)
{
    BoardCommCanMail_t *SpeedMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (SpeedMail != NULL)
    {
        SpeedMail->ID = BOARD_COMM_GIMBAL_FUSION_INS_SPEED_CANID;
        SpeedMail->DLC = 8;
        int16_t RobotFB = FusionINS.Robot.Speed.FB / 4.f * 32768;
        SpeedMail->Data[0] = (uint8_t)(RobotFB >> 8);
        SpeedMail->Data[1] = (uint8_t)(RobotFB);
        int16_t RobotLR = FusionINS.Robot.Speed.LR / 4.f * 32768;
        SpeedMail->Data[2] = (uint8_t)(RobotLR >> 8);
        SpeedMail->Data[3] = (uint8_t)(RobotLR);
        int16_t WorldX = FusionINS.World.Speed.X / 4.f * 32768;
        SpeedMail->Data[4] = (uint8_t)(WorldX >> 8);
        SpeedMail->Data[5] = (uint8_t)(WorldX);
        int16_t WorldY = FusionINS.World.Speed.Y / 4.f * 32768;
        SpeedMail->Data[6] = (uint8_t)(WorldY >> 8);
        SpeedMail->Data[7] = (uint8_t)(WorldY);
        osMailPut(BoardCommTxMailQueue, SpeedMail);
    }
}

void ChassisBoard_SendDebug(void)
{
    BoardCommCanMail_t *DebugMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (DebugMail != NULL)
    {
        DebugMail->ID = BOARD_COMM_GIMBAL_DEBUGDATA_CANID;
        DebugMail->DLC = 8;
        // memcpy(DebugMail->Data, (const void*)DebugData.SendValue, 8);
        memcpy(DebugMail->Data, (const void *)DebugData.Value, 8);
        osMailPut(BoardCommTxMailQueue, DebugMail);
    }
}

void ChassisBoard_SendUIData(void)
{
    BoardCommCanMail_t *UIDataMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (UIDataMail != NULL)
    {
        UIDataMail->ID = BOARF_COMM_GIMBAL_UIDATA_CANID;
        UIDataMail->DLC = 8;
        memcpy(&UIDataMail->Data[0], &Inertial.Pitch, 4);
        memcpy(&UIDataMail->Data[4], &Inertial.Yaw, 4);
        //memcpy(UIDataMail->Data[4], (const void *)Vision.NUC->VisonResult, sizeof(Vision.NUC->VisonResult));
        // UIDataMail->Data[4] = Vision.NUC->VisonResult;
        osMailPut(BoardCommTxMailQueue, UIDataMail);
    }
}
