#ifndef _GIMBAL_TASK_H_
#define _GIMBAL_TASK_H_

/**
 * @attention   ²ÉÓÃGB2312×Ö·û¼¯±àÂë
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "DM4310.h"
#include "UniversalPID.h"

#define RC_DBUS_S2_PAD_CTRL         1
#define RC_DBUS_S2_COMPUTER_CTRL    2
#define RC_DBUS_S2_DISABLE_CTRL     3

typedef struct
{
    DM4310_t MotorPitch;
    PID_t PitchPositionPID;
    PID_t PitchSpeedPID;
    PID_t PitchConstrainPID;

    PID_t YawPositionPID;
    PID_t YawSpeedPID;
} Gimbal_t;

void GimbalTask(void const* argument);

extern Gimbal_t Gimbal;

#endif
