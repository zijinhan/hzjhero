#ifndef _GIMBAL_H_
#define _GIMBAL_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"

#include "DjiMotor.h"

typedef struct
{
    GM6020_t MotorYaw;

    uint32_t LastOnlineTick;
} Gimbal_t;

void Gimbal_Init(void);
void GimbalBoard_ReceiveDBUS(CAN_RxHeaderTypeDef *canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveRcVision(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveYawOutput(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveError(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveState(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void ChassisBoard_ReceiveShooting(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveFusionInsSpeed(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void GimbalBoard_SendReferee(const uint8_t *RefereeRxBuf)  ;
void GimbalBoard_SendState(void);
void GimbalBoard_SendError(void);
void GimbalBoard_SendSpeed(void);
void Gimbal_Output(void);

extern Gimbal_t Gimbal;

#endif
