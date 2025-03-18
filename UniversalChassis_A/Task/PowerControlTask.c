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

PowerControl_t PowerControl = { 0 };

void PowerControlTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PowerControl.Cap = &SuperCap;

    PID_InitStruct_t PID_InitParam = { 0 };
    PID_InitParam.DeltaTime = POWER_CONTROL_TASK_UPDATE_TICK / 1000.f;
    PID_InitParam.kP = 2.f;
    PID_InitParam.kI = 0.0;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxOutput = 125.f;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 5.f;
    PID_InitParam.I_Max = 10.f;
    PID_Init(&PowerControl.PowerPID, &PID_InitParam);

    PowerControl.Cap->InputPower.Set = 80;
    SuperCap_SendInputPower();
    PowerControl.Cap->OutputVoltage.Set = 24;
    SuperCap_SendOutputVoltage();

    PowerControl.TotalEnergy = 0;

    SuperCap_SendRemotePower();
    SuperCap_SendRemoteState();

    uint16_t PrevChassisPowerLimit = 80;
    uint32_t PrevStateUpdateTick;
    while (1)
    {
        osDelayUntil(&PreviousWakeTime, POWER_CONTROL_TASK_UPDATE_TICK);

        PowerControl.TotalEnergy += PowerControl.Cap->InputPower.Real * (POWER_CONTROL_TASK_UPDATE_TICK / 1000.f);

        //功率限制
        if (Referee.RobotStatus.ChassisPowerLimit != 0 && Referee.RobotStatus.ChassisPowerLimit != PrevChassisPowerLimit)
        {
            PowerControl.Cap->InputPower.Set = Constrain(Referee.RobotStatus.ChassisPowerLimit, 150, 45);
            //SuperCap_SendInputPower();
            PrevChassisPowerLimit = Referee.RobotStatus.ChassisPowerLimit;
        }
        if (Referee.PowerHeatData.BufferEnergy < 50)
        {
            PowerControl.Cap->InputPower.Set -= 4 * (POWER_CONTROL_TASK_UPDATE_TICK / 1000.f);
            PowerControl.Cap->InputPower.Set = Constrain(PowerControl.Cap->InputPower.Set, 150, 45);
            //SuperCap_SendInputPower();
        }
        if (Gimbal.isBossMode)
            PowerControl.Cap->InputPower.Set = 120;
        SuperCap_SendInputPower();
        //动能回收
        float RobotKineticEnergy = 0.5f * ROBOT_WEIGHT * (powf(FusionINS.Robot.Speed.FB, 2) + powf(FusionINS.Robot.Speed.LR, 2));
        PowerControl.Cap->OutputVoltage.Set = sqrtf(24 * 24 - 2 * RobotKineticEnergy / 5.f);
        SuperCap_SendOutputVoltage();

        SuperCap_SendRemotePower();
        if (HAL_GetTick() - PrevStateUpdateTick > 500)
        {
            SuperCap_SendRemoteState();
            PrevStateUpdateTick = HAL_GetTick();
        }
    }
}
