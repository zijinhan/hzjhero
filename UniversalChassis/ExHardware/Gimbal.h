#ifndef _GIMBAL_H_
#define _GIMBAL_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"

#include "DjiMotor.h"

typedef enum
{
    VISION_MODE_ARMOR = 0x3B,
    VISION_MODE_POWER_RUNE_LITTLE = 0x6D,
    VISION_MODE_POWER_RUNE_BIG = 0x9E
} VisionMode_t;

typedef struct
{
    GM6020_t MotorYaw;

    int FrictionOn;
    int ShootingOn;
    int isBoxOn;

    int isBossMode;

    int isNucOnline;
    int AimingOn;
    VisionMode_t VisionMode;
    // int AimingInvRotateEnable;
    int VisionTargetID;
    int ShootingPremision;

    float Pitch;
    float Yaw;
    // float Roll;

    uint32_t LastOnlineTick;
} Gimbal_t;

void Gimbal_Init(void);
void GimbalBoard_ReceiveDBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveSBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveVTM(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveRcVision(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveYawOutput(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveError(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveState(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveShooting(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveDebugData(CAN_RxHeaderTypeDef *canheader, uint8_t data[8]);
void GimbalBoard_ReceiveFusionInsSpeed(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoarf_ReceiveUIData(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_SendError(void);
void GimbalBoard_SendShootingState(void);
void GimbalBoard_SendState(void);
void GimbalBoard_SendSpeed(void);
void GimbalBoard_SendReferee(const uint8_t *RefereeRxBuf);
//void GimbalBoard_SendYawPosition(void);
void Gimbal_Output(void);

extern Gimbal_t Gimbal;

#endif
