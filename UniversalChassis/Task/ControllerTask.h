#ifndef _CONTROLLER_TASK_H_
#define _CONTROLLER_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#define RC_COMPUTERDATA_FROM_VTM 1
#define RC_COMPUTERDATA_FROM_PC 2

typedef struct
{
    int isEnable;
    uint32_t ErrorFlag; // 底盘和云台各16个错误标记位 底盘低8位 通过上下板通信传递 取值为ERR_xxx(RobotConfig.h)

    int isSpinMode;
    int isRapid;
    
    int isHurtFeedbackOn;
    struct
    {
        struct
        {
            struct
            {
                float Raw;
                float Limited;
                float Ramped;
            } Set;
            float Real;
        } FB;   //Front Back
        struct
        {
            struct
            {
                float Raw;
                float Limited;
                float Ramped;
            } Set;
            float Real;
        } LR;   //Left Right
    } Move;     // m/s

    uint8_t ComputerDataSource;

    int isGimbalLockOn;
} Controller_t;

void ControllerTask(void const *argument);

extern Controller_t Controller;

#endif
