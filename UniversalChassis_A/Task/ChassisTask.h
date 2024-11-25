#ifndef _CHASSIS_TASK_H_
#define _CHASSIS_TASK_H_

/**
 * @attention   ²ÉÓÃGB2312×Ö·û¼¯±àÂë
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "UniversalPID.h"
#include "DjiMotor.h"

#define CM_FL 0 //Chassis Motor Front Left
#define CM_FR 1 //Chassis Motor Front Right
#define CM_RL 2 //Chassis Motor Rear Left
#define CM_RR 3 //Chassis Motor Rear Right

typedef struct
{
    M3508_t Motor[4];
    PID_t MotorSpeedPID[4];

    struct
    {
        int FB;
        int LR;
        int CCW_CW; //Counter clockwise  Clockwise
    } Move; // RPM

    PID_t FollowPID;
} Chassis_t;

void ChassisTask(void const* argument);

extern Chassis_t Chassis;

#endif
