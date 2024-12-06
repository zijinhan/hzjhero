#ifndef _VISION_TASK_H_
#define _VISION_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "UniversalPID.h"

typedef struct
{
    NUC_t* NUC;

    PID_t AimingPID[2];
} Vision_t;

void VisionTask(void const* argument);

extern Vision_t Vision;

#endif
