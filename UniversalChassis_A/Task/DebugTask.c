/**
 * @attention   采用UTF-8字符集编码
 * @brief       调试任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     发送数据供上位机绘制曲线
 */

#include "header.h"

#define DEBUG_TASK_UPDATE_TICK 10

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
    DebugData.Tail = 0xAA55AA55;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, DEBUG_TASK_UPDATE_TICK);

        DebugData.Value[0] = FusionINS.Robot.Speed.FB;
        DebugData.Value[1] = PowerControl.TotalEnergy;
        DebugData.Value[2] = PowerControl.Cap->OutputVoltage.Set;
        DebugData.Value[3] = SuperCap.InputPower.Real;
        DebugData.Value[4] = PowerControl.Cap->OutputVoltage.Real;
        DebugData.Value[5] = SuperCap.OutputVoltage.Real;

        HAL_UART_Transmit_DMA(&huart7, (uint8_t*)&DebugData, sizeof(DebugData));
    }
}
