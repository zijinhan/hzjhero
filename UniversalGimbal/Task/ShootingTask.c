/** 拨弹命令任务：摩擦轮电机已迁出本板。 */
#include "header.h"

#define SHOOTING_TASK_UPDATE_TICK 2
#define FEEDING_PERIOD_TICK (1000 / SHOOTING_FREQ)
#define FEEDING_AIMINGON_PERIOD_TICK (600 / SHOOTING_FREQ)
Shooting_t Shooting;

void ShootingTask(void const *argument)
{
    uint32_t previousWakeTime = osKernelSysTick();
    int previousEnable = -1;
    while (1)
    {
        uint32_t now;
        int enable, feederReady, visionPermit;
        osDelayUntil(&previousWakeTime, SHOOTING_TASK_UPDATE_TICK);
        now = HAL_GetTick();
        enable = Controller.isMaster && Controller.RobotState == ROBOT_STATE_B;
        if (enable != previousEnable)
        {
            if (BoardCommTxMailQueue == NULL)
                continue;
            ChassisBoard_SendShooting(enable ? GIMBAL_CMD_ENABLE : GIMBAL_CMD_DISABLE);
            previousEnable = enable;
        }
        Shooting.isFritionRealOn = RESET; /* 本板不再拥有摩擦轮真实转速反馈。 */
        if (!enable)
            continue;
        feederReady = Shooting.LastFeedbackTick != 0U &&
            (uint32_t)(now - Shooting.LastFeedbackTick) <= MOTOR_FEEDBACK_TIMEOUT_MS &&
            !(Shooting.Errflag & (ERR_FEEDER_STUCK | ERR_FEEDER_FATAL_FAILURE));
        visionPermit = !Controller.AimingOn ||
            (NUC.NUC_State == NUC_STATE_RUNNING && NUC.LastOnlineTick != 0U &&
             (uint32_t)(now - NUC.LastOnlineTick) < 100U &&
             NUC.ShootingPremision == ENABLE_TO_SHOOT);
        Shooting.Feeding_Period_Tick = Controller.AimingOn ?
            FEEDING_AIMINGON_PERIOD_TICK : FEEDING_PERIOD_TICK;
        if (Controller.ShootingOn && Controller.FrictionOn && feederReady && visionPermit &&
            Referee.PowerHeatData.Shooter42mmBarrelHeat < 105 &&
            (uint32_t)(now - Shooting.LastFeedingTick) > (uint32_t)Shooting.Feeding_Period_Tick)
        {
            ChassisBoard_SendShooting(GIMBAL_CMD_SHOOT_ONE);
            Shooting.LastFeedingTick = now;
        }
    }
}
