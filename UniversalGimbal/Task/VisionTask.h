#ifndef _VISION_TASK_H_
#define _VISION_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "UniversalPID.h"
typedef enum
{
    VISION_MODE_ARMOR = 0x3B,
    VISION_MODE_POWER_RUNE_LITTLE = 0x6D,
    VISION_MODE_POWER_RUNE_BIG = 0x9E
} VisionMode_t;
typedef struct
	
{
    NUC_t* NUC;

    PID_t AimingPID[2];
    
    float YawAngularSpeed;  //目标角速度 rad/s
    float AmmoSpeed;
    float HeightErr;
} Vision_t;

void VisionTask(void const* argument);

extern Vision_t Vision;

#endif
