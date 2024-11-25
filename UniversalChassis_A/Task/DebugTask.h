#ifndef _DEBUG_TASK_H_
#define _DEBUG_TASK_H_

/**
 * @attention   ²ÉÓÃGB2312×Ö·û¼¯±àÂë
 */

#include "stdint.h"
#include "cmsis_os.h"

typedef struct
{
    uint32_t Head;
    float MoveFB_Set;
    float MoveFB_Real;
    uint32_t Tail;
} DebugData_t;

void DebugTask(void const * argument);

extern DebugData_t DebugData;

#endif
