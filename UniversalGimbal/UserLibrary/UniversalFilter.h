#ifndef _UNIVERSAL_FILTER_H_
#define _UNIVERSAL_FILTER_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"

typedef struct
{
    float Factor;
    float DeltaTime;

    float Output;
} LPF_1stOrderIIR_t;   //一阶IIR低通滤波器

void LPF_1stOrderIIR_Init(LPF_1stOrderIIR_t* filter, float deltaTime, float cutOffFreq);
void LPF_1stOrderIIR_Update(LPF_1stOrderIIR_t* filter, float value);

#endif
