#ifndef _CONTROLLER_TASK_H_
#define _CONTROLLER_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

typedef struct
{
    int isEnable;
    uint32_t ErrorFlag; //底盘和云台各16个错误标记位 底盘低8位 通过上下板通信传递 取值为ERR_xxx(RobotConfig.h)

    int isSpinMode;
    struct
    {
        Key_t Up;
        Key_t Down;
    } PadS1;
		
    int FrictionOn;
    int ShootingOn;
		int ShootingCount;
		
    float AimingPID_AXIS_YAW_Error;
    int AimingOn;
    struct
    {
        struct
        {
            struct
            {
                float Raw;
                float Limited;
            } Set;
            float Real;
        } FB;   //Front Back
        struct
        {
            struct
            {
                float Raw;
                float Limited;
            } Set;
            float Real;
        } LR;   //Left Right
    } Move; // m/s
} Controller_t;

void ControllerTask(void const* argument);

extern Controller_t Controller;

#endif
