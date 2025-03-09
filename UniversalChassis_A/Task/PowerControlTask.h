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
	
	float Plimit;

    float ChassisPower;
    float BufferEnergy;
    float ChassisPowerLimit;

    float TotalEnergy;
} PowerControl_t;

void PowerControlTask(void const *argument);
void get_chassis_power_and_buffer(float *power, float *buffer, float *powmax);

extern PowerControl_t PowerControl;

#endif
