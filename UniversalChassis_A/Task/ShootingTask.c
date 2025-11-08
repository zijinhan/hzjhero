/**
 * @attention   采用UTF-8字符集编码
 * @brief       射击火控任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-17
 * @details     实现了定频射击 卡弹检测
 */

#include "header.h"

#define SHOOTING_TASK_UPDATE_TICK 2
#define FEEDING_PERIOD_TICK (1000 * 1 / SHOOTING_FREQ)

Shooting_t Shooting;

void Shooting_FrictionSpeedPID_Calc(int frictionNum);
void Shooting_MotorOutput(void);
void Shooting_Disable(void);
void Shooting_CheckStuck(void);

uint32_t hal_tick_debug = 0;

void Feeding_Once(void)
{
    uint32_t NowTick = HAL_GetTick();
    if (NowTick - Shooting.Feeding.Motor.LastOnlineTick < 200 &&
        NowTick - Shooting.Feeding.LastFeedingTick > FEEDING_PERIOD_TICK && // 定频射击
        NowTick - Shooting.Feeding.LastStuckTick > 500)                     // 卡弹制动
    {
        if (Shooting.Feeding.StuckCounter != 0)
            Shooting.Feeding.StuckCounter--;
        Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Set += -(360.f / FEEDING_AMMO_PER_TURN);
        Shooting.Feeding.LastFeedingTick = NowTick;
    }
}

void ShootingTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PID_InitStruct_t PID_InitParam = { 0 };
    PID_InitParam.DeltaTime = SHOOTING_TASK_UPDATE_TICK / 1000.f;

    Shooting.Feeding.StuckCounter = 0;

    M3508_Init(&Shooting.Feeding.Motor, 7);

    PID_InitParam.kP = 120;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 4000;
    PID_InitParam.I_Max = 0;
    PID_InitParam.DeadBand = 2;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&Shooting.Feeding.PositionPID, &PID_InitParam);

    PID_InitParam.kP = 20;
    PID_InitParam.kI = 25;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 16000;
    PID_InitParam.I_Max = 1500;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 2000;
    PID_Init(&Shooting.Feeding.SpeedPID, &PID_InitParam);

    Shooting.Feeding.LastFeedingTick = 0;
    Shooting.Feeding.LastStuckTick = 0;

    osDelayUntil(&PreviousWakeTime, 500);
    Shooting.Feeding.Motor.Position.PrevReal = Shooting.Feeding.Motor.Position.Real;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, SHOOTING_TASK_UPDATE_TICK);

        Motor_UpdateUnwrap(&Shooting.Feeding.Motor); // 更新拨弹盘的累计角度->解卷绕 注意采样定理

        if (Controller.isEnable == RESET)
        {
            Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Set = Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Real;
            Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Set -= fmodf(Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Real, 60);

            Shooting_Disable();
            continue;
        }

        uint32_t NowTick = HAL_GetTick();
        hal_tick_debug = NowTick;



        // if (Shooting.Feeding.isEnable &&
        //     Controller.ShootingCount &&
        //     NowTick - Shooting.Feeding.LastFeedingTick > FEEDING_PERIOD_TICK && // 定频射击
        //     NowTick - Shooting.Feeding.LastStuckTick > 500)                     // 卡弹制动
        // {

        //     Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Set += -(360.f / FEEDING_AMMO_PER_TURN - 0.5);
        //     Controller.ShootingCount = 0;
        //     Shooting.Feeding.LastFeedingTick = NowTick;
        // }
        Shooting_CheckStuck();

        Motor_UnwrapedAfterGearPositionPID_Calc(&Shooting.Feeding.Motor, &Shooting.Feeding.PositionPID, &Shooting.Feeding.SpeedPID);

        Shooting_MotorOutput();
    }
}

// 判断是否卡弹
void Shooting_CheckStuck(void)
{
    float Error = Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Set - Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Real; // 计算误差

    uint32_t NowTick = HAL_GetTick();
    if ((NowTick - Shooting.Feeding.Motor.LastOnlineTick < 200) &&
        (NowTick - Shooting.Feeding.LastFeedingTick > 500) &&
        (-Error > 0.25f * 360.f / FEEDING_AMMO_PER_TURN) &&
        (abs(Shooting.Feeding.Motor.Current.Real) > 0.8f * Shooting.Feeding.SpeedPID.MaxOut))
    {
        if (Shooting.Feeding.StuckCounter == 0)
            Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Set -= -(2 * 360.f / FEEDING_AMMO_PER_TURN); // 反转
        else
            Shooting.Feeding.Motor.Position.UnwrapedAfterGear.Set -= -(1 * 360.f / FEEDING_AMMO_PER_TURN); // 反转
        Shooting.Feeding.StuckCounter = 2;
        Shooting.Feeding.LastStuckTick = NowTick; // 记录时间戳
    }
}

void Shooting_MotorOutput(void)
{

    // DjiMotor_CanID_0x1FF_Output();
    //DjiMotor_CanID_0x200_Output();
}

void Shooting_Disable(void)
{
    Shooting.Feeding.Motor.Current.Set = 0;
    Shooting_MotorOutput();
}
