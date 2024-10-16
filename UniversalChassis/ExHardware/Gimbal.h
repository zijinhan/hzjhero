#ifndef _GIMBAL_H_
#define _GIMBAL_H_

/**
 * @attention   ²ÉÓÃGB2312×Ö·û¼¯±àÂë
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
void GimbalBoard_ReceiveYawOutput(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void GimbalBoard_ReceiveError(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void GimbalBoard_SendError(void);
void Gimbal_Output(void);

extern Gimbal_t Gimbal;

#endif
