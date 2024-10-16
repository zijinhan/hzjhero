#ifndef _CHASSIS_H_
#define _CHASSIS_H_

/**
 * @attention   ²ÉÓÃGB2312×Ö·û¼¯±àÂë
 */

#include "stm32f4xx_hal.h"
#include "stdint.h"

typedef struct
{
    uint32_t LastOnlineTick;
} Chassis_t;

void ChassisBoard_ReceiveError(CAN_RxHeaderTypeDef* canHeader, uint8_t data[8]);
void ChassisBoard_SendDBUS(void);
void ChassisBoard_SendVTM(void);
void ChassisBoard_SendYawOutput(float YawCurrentSet);
void ChassisBoard_SendError(void);

extern Chassis_t Chassis;

#endif
