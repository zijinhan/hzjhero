/**
 * @attention   采用GB2312字符集编码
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
    GM6020_Init(&Gimbal.MotorYaw, 4);
    
    Gimbal.LastOnlineTick = 0;
}

/// @brief 接收云台转发的DBUS数据 将其重组成完整数据包后 交由DBUS模块进行解析
/// @param canHeader    CAN报文头
/// @param data         数据
void GimbalBoard_ReceiveDBUS(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8])
{
    static unsigned DbusCanMessageFlag = 0; //CAN标准报文只能传输8个字节 上下板通信将DBUS数据拆分为三个包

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
        Controller.ErrorFlag &= ~0xFFFF0000;    //清空高16位
        Controller.ErrorFlag |= ((data[0] << 8) | data[1]) << 16;
        Gimbal.LastOnlineTick = HAL_GetTick();
        break;
    default:
        break;
    }
}

void GimbalBoard_SendError(void)
{
    BoardCommCanMail_t* ErrorMail = (BoardCommCanMail_t*)osMailCAlloc(BoardCommTxMailQueue, 0);
    if (ErrorMail != NULL)
    {
        ErrorMail->ID = BOARD_COMM_CHASSIS_ERROR_CANID;
        ErrorMail->DLC = 2;
        ErrorMail->Data[0] = (uint8_t)(Controller.ErrorFlag >> 8);
        ErrorMail->Data[1] = (uint8_t)(Controller.ErrorFlag);
        osMailPut(BoardCommTxMailQueue, ErrorMail);
    }
}

void Gimbal_Output(void)
{
    DjiMotor_CanID_0x1FF_Output();
}
