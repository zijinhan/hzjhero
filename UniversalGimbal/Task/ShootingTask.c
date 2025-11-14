/**
 * @attention   采用UTF-8字符集编码
 * @brief       射击火控任务
 * @authors     北工大PIP战队 樊郡捷(1.0) 李岢锦（2.0）
 * @version     v2.0
 * @date        2025-9-19
 * @details     v1.0：实现了定频射击 卡弹检测
 *              v2.0：使用状态机对状态进行维护 增加致命错误处理 通过daemontask接收底盘错误标志
 */

#include "header.h"

#define SHOOTING_TASK_UPDATE_TICK 2
#define FEEDING_PERIOD_TICK (1000 * 1 / SHOOTING_FREQ)

Shooting_t Shooting;

// 底盘错误标志位，控制是否允许发射
uint8_t isFeederReady;
uint8_t isFatalError = 1;

//static int PrevEnableState = RESET;

void Shooting_FrictionSpeedPID_Calc(int frictionNum);
void Shooting_FrictionSynchronizedPID_Calc(void);
void ChassisShootingErrors(void);
void Shooting_MotorOutput(void);
void Shooting_Disable(void);

//void Shooting_TryFeedingOnce(void)
//{
    // 如果can2负载过大，需要放宽发弹指令的发送间隔
    //static uint32_t PrevFeedingTick = 0;

    //if (HAL_GetTick() - PrevFeedingTick > FEEDING_PERIOD_TICK)
    //{
        //PrevFeedingTick = HAL_GetTick();
        //ChassisBoard_SendShooting(GIMBAL_CMD_SHOOT_ONE);
    //}
//}

void ShootingTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Shooting.Feeding.PrevTick = 0;

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = SHOOTING_TASK_UPDATE_TICK / 1000.f;

    M3508_Init(&Shooting.Friction[SHOOTING_FRI_L].Motor, 1);
    M3508_Init(&Shooting.Friction[SHOOTING_FRI_R].Motor, 2);

    // 摩擦轮采用分段参数 PID参数在计算函数中根据误差大小赋值
    PID_InitParam.kP = 7.2;
    PID_InitParam.kI = 15;
    PID_InitParam.kD = 0.0002;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 10000;
    PID_InitParam.I_Max = 200;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 600;
    PID_Init(&Shooting.Friction[SHOOTING_FRI_L].SpeedPID, &PID_InitParam);
    LPF_1stOrderIIR_Init(&Shooting.Friction[SHOOTING_FRI_L].SpeedFilter, SHOOTING_TASK_UPDATE_TICK / 1000.f, 12);

    PID_InitParam.kP = 7.2;
    PID_InitParam.kI = 10;
    PID_InitParam.kD = 0.00004;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 10000;
    PID_InitParam.I_Max = 200;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 600;
    PID_Init(&Shooting.Friction[SHOOTING_FRI_R].SpeedPID, &PID_InitParam);
    LPF_1stOrderIIR_Init(&Shooting.Friction[SHOOTING_FRI_R].SpeedFilter, SHOOTING_TASK_UPDATE_TICK / 1000.f, 12);

    PID_InitParam.kP = 0;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0.0006;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 10000;
    PID_InitParam.I_Max = 200;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 800;
    PID_Init(&Shooting.Friction_Synchronize.SpeedPID, &PID_InitParam);

    int PrevEnableState = SET;
    uint32_t lastshootcmdtick = 0;

    ChassisBoard_SendShooting(GIMBAL_CMD_ENABLE);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, SHOOTING_TASK_UPDATE_TICK);

        // 检查底盘拨弹盘状态
        ChassisShootingErrors();

        if (Controller.isEnable != PrevEnableState)
        {
            if (Controller.isEnable == RESET)
            {
                ChassisBoard_SendShooting(GIMBAL_CMD_DISABLE);
            }

            if (Controller.isEnable == SET && PrevEnableState == RESET)
            {
                ChassisBoard_SendShooting(GIMBAL_CMD_ENABLE);
            }
                
            PrevEnableState = Controller.isEnable;
        }

        if (Controller.ShootingOn && Controller.FrictionOn)
        {
            if (!Controller.AimingOn || !Vision.isDetected)
            {
                if (!Controller.LastShootingOn && isFeederReady)
                    ChassisBoard_SendShooting(GIMBAL_CMD_SHOOT_ONE);
                    //Shooting_TryFeedingOnce();
            }
            else if (Vision_ShootingControl())
            {
                if (Vision.Yaw.isRotate && isFeederReady)
                {
                    ChassisBoard_SendShooting(GIMBAL_CMD_SHOOT_ONE);
                    //Shooting_TryFeedingOnce();
                }
                else
                {
                    if (!Controller.LastShootingOn && isFeederReady)
                        //Shooting_TryFeedingOnce();
                        ChassisBoard_SendShooting(GIMBAL_CMD_SHOOT_ONE);
                }
            }
        }
        Controller.LastShootingOn = Controller.ShootingOn;

        if (Controller.FrictionOn == SET && isFatalError != 0)
        {
            Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Set = 6000;
            Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Set = -6000;
        }
        else
        {
            Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Set = 0;
            Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Set = 0;
        }
        Shooting_FrictionSpeedPID_Calc(SHOOTING_FRI_L);
        Shooting_FrictionSpeedPID_Calc(SHOOTING_FRI_R);
        Shooting_FrictionSynchronizedPID_Calc();

        Shooting_MotorOutput();
    }
}

/// @brief 接收底盘发来的错误标志 调整错误标志位
/// @param  
void ChassisShootingErrors(void)
{
    uint16_t Chassis_err_flag = (uint16_t)(Daemon.ErrorFlag & 0x0000FFFF);

    if (Chassis_err_flag & ERR_FEEDER_FATAL_FAILURE)
    {
        isFeederReady = 0;
        isFatalError = 0;
        // 应该增加更严格的措施
    }
    else  
    {  
        isFatalError = 1;

        // 在没有致命错误的前提下，再检查是否仍有普通卡弹错误  
        if (Chassis_err_flag & ERR_FEEDER_STUCK)  
        {  
            isFeederReady = 0;  
        }  
        else  
        {  
            isFeederReady = 1;  
        }  
    }  
}

void Shooting_FrictionSpeedPID_Calc(int frictionNum)
{
    PID_Calc(&Shooting.Friction[frictionNum].SpeedPID, Shooting.Friction[frictionNum].Motor.Speed.Real, Shooting.Friction[frictionNum].Motor.Speed.Set);
}

void Shooting_FrictionSynchronizedPID_Calc(void)
{
    PID_Calc(&Shooting.Friction_Synchronize.SpeedPID, Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Real + Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Real, 0);
    Shooting.Friction[SHOOTING_FRI_L].Motor.Current.Set = Shooting.Friction[SHOOTING_FRI_L].SpeedPID.Output + Shooting.Friction_Synchronize.SpeedPID.Output;
    Shooting.Friction[SHOOTING_FRI_R].Motor.Current.Set = Shooting.Friction[SHOOTING_FRI_R].SpeedPID.Output + Shooting.Friction_Synchronize.SpeedPID.Output;
}

void Shooting_MotorOutput(void)
{
    DjiMotor_CanID_0x200_Output();
}

void Shooting_Disable(void)
{
    Shooting.Friction[SHOOTING_FRI_L].Motor.Current.Set = 0;
    Shooting.Friction[SHOOTING_FRI_R].Motor.Current.Set = 0;
    Shooting_MotorOutput();
}
