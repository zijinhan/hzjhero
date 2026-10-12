/**
 * @attention   采用UTF-8字符集编码
 * @brief       云台接口
 * @authors     北工大PIP战队 樊郡捷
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

/// @brief 接收云台转发的DBUS数据 将其重组成完整数据包后 交由DBUS模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveDBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static unsigned DbusCanMessageFlag = 0; // CAN标准报文只能传输8个字节 上下板通信将DBUS数据拆分为三个包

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

/// @brief 接收云台转发的SBUS数据 将其重组成完整数据包后 交由SBUS模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveSBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static unsigned SbusCanMessageFlag = 0;
    static uint32_t SbusAssemblyStartTick = 0;

    extern uint8_t SbusBuf[25]; 

    switch (canHeader->StdId)
    {
    case BOARD_COMM_SBUS_RAW1_CANID:
        SbusCanMessageFlag = 0;
        SbusAssemblyStartTick = HAL_GetTick();
        memcpy(&SbusBuf[1], data, 8);
        SbusCanMessageFlag = 1U << 0;
        break;
    case BOARD_COMM_SBUS_RAW2_CANID:
        if (SbusCanMessageFlag != 0 &&
            HAL_GetTick() - SbusAssemblyStartTick <= 10)
        {
            memcpy(&SbusBuf[9], data, 8);
            SbusCanMessageFlag |= 1U << 1;
        }
        break;
    case BOARD_COMM_SBUS_RAW3_CANID:
        if (SbusCanMessageFlag != 0 &&
            HAL_GetTick() - SbusAssemblyStartTick <= 10)
        {
            memcpy(&SbusBuf[17], data, 7);
            SbusCanMessageFlag |= 1U << 2;
        }
        break;
    default:
        break;
    }

    if (SbusCanMessageFlag == 0x7)
    {
        SbusCanMessageFlag = 0;

        SbusBuf[0] = 0x0F; 
        SbusBuf[24] = 0x00;
        
        RC_SBUS_RxCallback();
    }
    
}

/// @brief 接收云台转发的VTM数据 将其重组成完整数据包后 交由DBUS模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveVTM(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    static unsigned VtmCanMessageFlag = 0; // CAN标准报文只能传输8个字节 上下板通信将DBUS数据拆分为三个包

    switch (canHeader->StdId)
    {
    case BOARD_COMM_VTM_MOUSE_CANID:
        memcpy(&VtmBuf[8], &data[0], 8);
        VtmCanMessageFlag |= (1 << 0);
        break;
    case BOARD_COMM_VTM_KEY_CANID:
        memcpy(&VtmBuf[16], &data[0], 5);
        VtmCanMessageFlag |= (1 << 1);
        break;
    case BOARD_COMM_VTM_Pad_CANID:
        memcpy(&VtmBuf[0], &data[0], 8);
        VtmCanMessageFlag |= (1 << 2);
    default:
        break;
    }

    if (VtmCanMessageFlag == 0x7)
    {
        VtmCanMessageFlag = 0;
        RC_VTM_RxCallback();
    }
}

/// @brief 接收云台转发的视觉遥控数据 将其重组成完整数据包后 交由视觉遥控模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveRcVision(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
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

void GimbalBoard_ReceiveYawOutput(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_YAW_OUTPUT_CANID:
    {
        uint32_t OtherErrors =
            Daemon.ErrorFlag & ~ERR_GIMBAL_INERTIACALI_INIT;
        uint8_t InertiaCalibrationActive =
            (uint8_t)(READ_BIT(Daemon.ErrorFlag,
                               ERR_GIMBAL_INERTIACALI_INIT) &&
                      (OtherErrors == 0U));

        if (Controller_IsNormalControlEnabled() ||
            InertiaCalibrationActive)
            Gimbal.MotorYaw.Current.Set =
                (int16_t)((data[0] << 8) | data[1]);
        else
            Gimbal.MotorYaw.Current.Set = 0;
        Gimbal_Output();
        break;
    }
    default:
        break;
    }
}

void GimbalBoard_ReceiveError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_ERROR_CANID:
        Daemon.ErrorFlag &= ~0xFFFF0000; // 清空高16位
        Daemon.ErrorFlag |= ((data[0] << 8) | data[1]) << 16;
        Gimbal.LastOnlineTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveState(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_STATE_CANID:
        Gimbal.FrictionOn = (data[0] & (1 << 0)) ? SET : RESET;
        Gimbal.ShootingOn = (data[0] & (1 << 1)) ? SET : RESET;
        Gimbal.AimingOn = (data[0] & (1 << 2)) ? SET : RESET;
        // Gimbal.AimingInvRotateEnable = (data[0] & (1 << 3)) ? SET : RESET;
        Gimbal.isNucOnline = (data[0] & (1 << 4) ? SET : RESET);
        Gimbal.isBoxOn = (data[0] & (1 << 5) ? SET : RESET);
        Gimbal.isBossMode = (data[0] & (1 << 6) ? SET : RESET);
        Gimbal.VisionMode = (VisionMode_t)data[1];
        Gimbal.VisionTargetID = data[2] - 10;
        Gimbal.ShootingPremision = data[3];
        ChassisShooting.isFritionRealOn = data[4];
        break;
    default:
        break;
    }
}

/// @brief 底盘接收到射击信息后的处理函数
/// @param canHeader
/// @param data
void GimbalBoard_ReceiveShooting(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARD_COMM_GIMBAL_SHOOTING_CANID:
        uint8_t command0 = data[0];
        GimbalCommand_e gimbalcmd = (GimbalCommand_e)command0;
        // 传入data以便之后扩展
        ChassisShooting_OnCANReceive(gimbalcmd, data);
        // Feeding_Once();
        break;
    default:
        break;
    }
}

void GimbalBoard_ReceiveDebugData(CAN_RxHeaderTypeDef *canheader, uint8_t data[8])
{
    switch (canheader->StdId)
    {
    case BOARD_COMM_GIMBAL_DEBUGDATA_CANID:
    {
        int16_t temp_int16Data[4];
        // memcpy(temp_int16Data, data, 8);
        memcpy(DebugData.TempValue, data, 8);
        // for (int i = 0; i < 4; i++)
        // {
        //     DebugData.TempValue[i] = (float)temp_int16Data[i];
        // }
        break;
    }
    default:
        break;
    }
}

void GimbalBoard_ReceiveFusionInsSpeed(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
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

void GimbalBoarf_ReceiveUIData(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8])
{
    switch (canHeader->StdId)
    {
    case BOARF_COMM_GIMBAL_UIDATA_CANID:
        memcpy(&Gimbal.Pitch, &data[0], 4);
        memcpy(&Gimbal.Yaw, &data[4], 4);
        break;
    default:
        break;
    }
}

void GimbalBoard_SendError(void)
{
    BoardCommCanMail_t *ErrorMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (ErrorMail != NULL)
    {
        ErrorMail->ID = BOARD_COMM_CHASSIS_ERROR_CANID;
        ErrorMail->DLC = 2;
        ErrorMail->Data[0] = (uint8_t)(Daemon.ErrorFlag >> 8);
        ErrorMail->Data[1] = (uint8_t)(Daemon.ErrorFlag);
        osMailPut(BoardCommTxMailQueue, ErrorMail);
    }
}

void GimbalBoard_SendState(void)
{
    BoardCommCanMail_t *StateMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (StateMail != NULL)
    {
        StateMail->ID = BOARD_COMM_CHASSIS_STATE_CANID;
        StateMail->DLC = 1;
        StateMail->Data[0] = ((Controller.isSpinMode ? 1 : 0) << 0);
        osMailPut(BoardCommTxMailQueue, StateMail);
    }
}

// 将底盘火控错误标志上传到云台
void GimbalBoard_SendShootingState(void)
{
    BoardCommCanMail_t *StateMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (StateMail != NULL)
    {
        StateMail->ID = BOARD_COMM_CHASSIS_SHOOTING_CANID;
        StateMail->DLC = 1;
        StateMail->Data[0] = ChassisShooting.Errflag;
        osMailPut(BoardCommTxMailQueue, StateMail);
    }
}

void GimbalBoard_SendSpeed(void)
{
    BoardCommCanMail_t *SpeedMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (SpeedMail != NULL)
    {
        SpeedMail->ID = BOARD_COMM_CHASSIS_ODOMETER_SPEED_CANID;
        SpeedMail->DLC = 8;
        memcpy(&SpeedMail->Data[0], (uint8_t *)&Controller.Move.FB.Real, 4);
        memcpy(&SpeedMail->Data[4], (uint8_t *)&Controller.Move.LR.Real, 4);
        osMailPut(BoardCommTxMailQueue, SpeedMail);
    }
}

/// @brief 每当底盘接收到裁判数据的时候 将其转发至云台
void GimbalBoard_SendReferee(const uint8_t *RefereeRxBuf)
{
    static int BufUsing = 0; // 使用双缓冲区 避免粘包后连续发送导致互相覆盖

    int dataLen = (RefereeRxBuf[1]) | (RefereeRxBuf[2] << 8);
    int totalLen = 5 + 2 + dataLen + 2;

    BufUsing = BufUsing == 0 ? 1 : 0;

    int offset = 0;
    unsigned int packIndex = 0; // 用于标记发送第几个分包
    while (offset < totalLen)
    {
        BoardCommCanMail_t *pMail = (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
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

/**
 * @brief 将底盘板直连的 Yaw 电机反馈转发给云台板。
 * @note 8 字节布局：[0..1]编码器，[2..3]转速，[4..5]电流，
 *       [6]温度，[7]原始电机反馈有效标志。
 */
void GimbalBoard_SendYawData(void)
{
    BoardCommCanMail_t *YawDataMail =
        (BoardCommCanMail_t *)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (YawDataMail != NULL)
    {
        YawDataMail->ID = BOARD_COMM_CHASSIS_YAWDATA_CANID;
        YawDataMail->DLC = 8;
        memcpy(&YawDataMail->Data[0], (uint8_t *)&Gimbal.MotorYaw.Position.Real, 2);
        memcpy(&YawDataMail->Data[2], (uint8_t *)&Gimbal.MotorYaw.Speed.Real, 2);
        memcpy(&YawDataMail->Data[4], (uint8_t *)&Gimbal.MotorYaw.Current.Real, 2);
        YawDataMail->Data[6] = (uint8_t)Gimbal.MotorYaw.Temperature;
        /* 显式转发在线状态，防止持续发送的板间帧掩盖电机反馈超时。 */
        YawDataMail->Data[7] =
            (uint8_t)((Gimbal.MotorYaw.LastOnlineTick != 0U) &&
                      ((HAL_GetTick() -
                        Gimbal.MotorYaw.LastOnlineTick) <=
                       MOTOR_FEEDBACK_TIMEOUT_MS));
        if (osMailPut(BoardCommTxMailQueue, YawDataMail) != osOK)
            osMailFree(BoardCommTxMailQueue, YawDataMail);
    }
}

void Gimbal_Output(void)
{
    //DjiMotor_CanID_0x1FF_Output();
    DjiMotor_CanID_0x1FE_Output();
}
