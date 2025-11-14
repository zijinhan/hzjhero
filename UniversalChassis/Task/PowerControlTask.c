/**
 * @attention   采用UTF-8字符集编码
 * @brief       功率控制任务
 * @authors     北工大PIP战队 严博凯
 * @version     v1.0
 * @date        2024-10-23
 * @details
 */

#include "header.h"

#define POWER_CONTROL_TASK_UPDATE_TICK 20

PowerControl_t PowerControl = {0};

void PowerControlTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PowerControl.Cap = &SuperCap;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, POWER_CONTROL_TASK_UPDATE_TICK);

        PowerControl.Cap->Tx.enableDCDC = 1;
        PowerControl.Cap->Tx.systemRestart = 0;
        PowerControl.Cap->Tx.feedbackRefereePowerLimit = Referee.RobotStatus.ChassisPowerLimit;
        PowerControl.Cap->Tx.feedbackRefereeEnergyBuffer = Referee.PowerHeatData.BufferEnergy;
        PowerControl.Cap->Tx.resv0 = 0;
        memset(PowerControl.Cap->Tx.resv1, 0, sizeof(PowerControl.Cap->Tx.resv1));

        // SuperCap_SendMessage();
    }
}
