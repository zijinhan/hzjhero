#ifndef _VISION_TASK_H_
#define _VISION_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "UniversalPID.h"

#define VISION_FFT_LEN 128  //用来做频域分析的数据长度 实际计算时会继续补零
#define VISION_FFT_ZERO_PADDING 4   //4倍补0
#define VISION_FFT_POINT (VISION_FFT_LEN * VISION_FFT_ZERO_PADDING)

typedef enum
{
    VISION_MODE_ARMOR = 0x3B,
    VISION_MODE_POWER_RUNE_LITTLE = 0x6D,
    VISION_MODE_POWER_RUNE_BIG = 0x9E
} VisionMode_t;

typedef struct
{
    NUC_t* NUC;

    int isDetected;

    PID_t AimingPID[2];
    
    float AmmoSpeed;
    float HeightErr;
    float YawAngularSpeed;  //目标角速度 rad/s

} Vision_t;

void VisionTask(void const* argument);

extern Vision_t Vision;

#endif
