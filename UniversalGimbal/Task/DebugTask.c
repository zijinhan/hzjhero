/**
 * @attention   采用GB2312字符集编码
 * @brief       调试任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     发送数据供上位机绘制曲线
 */

#include "header.h"

#define DEBUG_TASK_UPDATE_TICK 10

float* DebugValueList[6];

struct
{
    uint32_t Head;
    float Value[6];
    uint32_t Tail;
} DebugData = { 0 };

void DebugTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    DebugData.Head = 0x55AA55AA;
    DebugValueList[0] = &Controller.View.Pitch;
    DebugValueList[1] = &Inertial.Pitch;
    DebugValueList[2] = &Gimbal.PitchPositionPID.Output;
    DebugValueList[3] = &Inertial.Gyro[AX];
    DebugValueList[4] = &Gimbal.PitchSpeedPID.Output;
    DebugValueList[5] = NULL;
    DebugData.Tail = 0xAA55AA55;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, DEBUG_TASK_UPDATE_TICK);

        for (int i = 0; i < 6; i++)
        {
            if (DebugValueList[i] != NULL)
                DebugData.Value[i] = *(DebugValueList[i]);
            else
                DebugData.Value[i] = 0;
        }    

        HAL_UART_Transmit_DMA(&huart6, (uint8_t*)&DebugData, sizeof(DebugData));
    }
}
