/**
 * @attention   采用UTF-8字�?�集编码
 * @brief       云台任务
 * @authors     北工�?PIP战队 樊郡�?
 * @version     v1.0
 * @date        2024-10-14
 * @details     云台控制器的更新任务
 */

#include "header.h"

#define GIMBAL_TASK_UPDATE_TICK 2

Gimbal_t Gimbal;

void Gimbal_PitchConstrainPID_Calc(void);
void Gimbal_Disable(void);

void GimbalTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PID_InitStruct_t PID_InitParam = { 0 };
    PID_InitParam.DeltaTime = GIMBAL_TASK_UPDATE_TICK / 1000.f;

    // DM4310_Init(&Gimbal.MotorPitch, 0x000, 0x001, 0, 0);    //��ʹ��DM4310�Դ����ٶȻ�λ�û�PID
    GM6020_Init(&Gimbal.MotorPitch, 1);

    PID_InitParam.kP = 0.364f;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.CircleResolution = 360;
    PID_InitParam.MaxError = 180;
    PID_InitParam.MaxOutput = 180;
    PID_InitParam.I_Max = 180;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&Gimbal.Yaw.PositionPID, &PID_InitParam);

    PID_InitParam.kP = 14000;
    PID_InitParam.kI = 4000;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = 36;
    PID_InitParam.MaxOutput = 30000;
    PID_InitParam.I_Max = 2000;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&Gimbal.Yaw.SpeedPID, &PID_InitParam);

    PID_InitParam.kP = 0.75f;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.CircleResolution = 360;
    PID_InitParam.MaxError = 90;
    PID_InitParam.MaxOutput = 36;
    PID_InitParam.I_Max = 0;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 0;
    PID_Init(&Gimbal.Pitch.PositionPID, &PID_InitParam);

    PID_InitParam.kP = 0.5;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = 10 / 360.f * 16384.f;
    PID_InitParam.MaxOutput = 120;  // deg/s
    PID_InitParam.DeadBand = 0;
    PID_Init(&Gimbal.Pitch.ConstrainPID, &PID_InitParam);    //用于对采用垂直稳定的Pitch轴系统限幅的PID 限制电机的旋�?角度

    PID_InitParam.kP = 100;
    PID_InitParam.kI = 100;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = 36;
    PID_InitParam.MaxOutput = 480;
    PID_InitParam.I_Max = 120;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&Gimbal.Pitch.SpeedPID, &PID_InitParam);

    osDelay(1000);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, GIMBAL_TASK_UPDATE_TICK);

        if (!Controller.isEnable)
        {
            Gimbal_Disable();
            continue;
        }

        PID_AngleCalc(&Gimbal.Yaw.PositionPID, Inertial.Yaw, Controller.View.Yaw);
        PID_Calc(&Gimbal.Yaw.SpeedPID, Inertial.Gyro[AZ], Gimbal.Yaw.PositionPID.Output);

        Gimbal_PitchConstrainPID_Calc();
        Controller.View.Pitch += Gimbal.Pitch.ConstrainPID.Output * (GIMBAL_TASK_UPDATE_TICK / 1000.f);
        PID_AngleCalc(&Gimbal.Pitch.PositionPID, Inertial.Pitch, Controller.View.Pitch);
        PID_Calc(&Gimbal.Pitch.SpeedPID, Inertial.Gyro[AX], Gimbal.Pitch.PositionPID.Output);
        Gimbal.Pitch.Motor.Current.Set = -Gimbal.Pitch.SpeedPID.Output;

        ChassisBoard_SendYawOutput(Gimbal.YawSpeedPID.Output);
        // DM4310_MitOutput(&Gimbal.MotorPitch);
        DjiMotor_CanID_0x1FF_Output();
    }
}

/// @brief 根据Pitch轴电机编码器 计算限幅�?输出 实现超出限幅时产生一�?回转的速度
/// @param  
void Gimbal_PitchConstrainPID_Calc(void)
{
    const int PitchTopEnc = PITCH_MIN_ENCODER;
    const int PitchBottomEnc = PITCH_MAX_ENCODER;   //云台上抬对应编码器数值减�?

    if (Gimbal.Pitch.Motor.Position.Real > PITCH_MAX_ENCODER)
        PID_Calc(&Gimbal.Pitch.ConstrainPID, Gimbal.Pitch.Motor.Position.Real, PITCH_MAX_ENCODER);
    else if (Gimbal.Pitch.Motor.Position.Real < PITCH_MIN_ENCODER)
        PID_Calc(&Gimbal.Pitch.ConstrainPID, Gimbal.Pitch.Motor.Position.Real, PITCH_MIN_ENCODER);
    else
        PID_Clear(&Gimbal.Pitch.ConstrainPID);
    
    if (PitchTopEnc < PitchBottomEnc)
        Gimbal.Pitch.ConstrainPID.Output = -Gimbal.Pitch.ConstrainPID.Output;
}

void Gimbal_Disable(void)
{
    // DM4310_Disable(&Gimbal.MotorPitch);
    ChassisBoard_SendYawOutput(0);

    PID_Clear(&Gimbal.Pitch.PositionPID);
    PID_Clear(&Gimbal.Pitch.SpeedPID);
    PID_Clear(&Gimbal.Yaw.PositionPID);
    PID_Clear(&Gimbal.Yaw.SpeedPID);
}
