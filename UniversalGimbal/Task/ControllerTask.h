#ifndef _CONTROLLER_TASK_H_
#define _CONTROLLER_TASK_H_

/**
 * @attention   采用GB2312字符集编码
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
        float FB; //Front Back
        float LR; //Left Right
    } Move; // m/s

    struct
    {
        float Yaw;
        float Pitch;
    } View; // degree
    
} Controller_t;

void ControllerTask(void const* argument);

extern Controller_t Controller;

#endif
