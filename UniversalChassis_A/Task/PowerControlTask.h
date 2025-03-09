#ifndef _POWER_TASK_H_
#define _POWER_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

typedef struct
{
    SuperCap_t* Cap;

    PID_t PowerPID;

    float TotalEnergy;
} PowerControl_t;

void PowerControlTask(void const *argument);

extern PowerControl_t PowerControl;

#endif
