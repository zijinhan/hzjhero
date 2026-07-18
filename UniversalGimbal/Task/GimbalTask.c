/**
 * @attention   采用UTF-8字符集编码
 * @brief       云台任务 改进俯仰限幅
 *
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.2
 * @date        2025-02-18
 * @details     云台控制器的更新任务
 */

#include "header.h"
#include "smc.h"

#define GIMBAL_TASK_UPDATE_TICK 2

Gimbal_t Gimbal;
LPF_1stOrderIIR_t YawSpeedFilter;
LPF_1stOrderIIR_t PitchPositionFileter;

//float PitchCompensateFactor = 3000; // 重力补偿系数
float PitchCompensate_A = 1500.0f;
float PitchCompensate_B = -9000.0f;
float PitchCompensate_C = 1000.0f;

float PitchSin, PitchCos;

void Gimbal_YawPID_Calc(void);
void Gimbal_PitchPID_CalcWithConstrain(void);
void Gimbal_Disable(void);

void GimbalTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = GIMBAL_TASK_UPDATE_TICK / 1000.f;

    GM6020_Init(&Gimbal.Pitch.Motor, 2);

    PID_InitParam.kP = 0.25f;//0.6
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.CircleResolution = 360;
    PID_InitParam.MaxError = 180;
    PID_InitParam.MaxOutput = 360;
    PID_InitParam.I_Max = 180;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&Gimbal.Yaw.PositionPID, &PID_InitParam);

    PID_InitParam.kP = 9000;    //10000
    PID_InitParam.kI = 0;// 4000
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = 36;
    PID_InitParam.MaxOutput = 16000;
    PID_InitParam.I_Max = 4000;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&Gimbal.Yaw.SpeedPID, &PID_InitParam);

    PID_InitParam.kP = 0.3f;    //0.6927423f
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.CircleResolution = 360;
    PID_InitParam.MaxError = 90;
    PID_InitParam.MaxOutput = 10;//3
    PID_InitParam.I_Max = 0;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 0;
    PID_Init(&Gimbal.Pitch.PositionPID, &PID_InitParam);

    PID_InitParam.kP = 7500;        //10000
    PID_InitParam.kI = 2000;        //1000
    PID_InitParam.kD = 0;//1
    PID_InitParam.MaxError = 36;
    PID_InitParam.MaxOutput = 16000;
    PID_InitParam.I_Max = 3000; //27000
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;//0.5
    PID_Init(&Gimbal.Pitch.SpeedPID, &PID_InitParam);

    LPF_1stOrderIIR_Init(&YawSpeedFilter, PID_InitParam.DeltaTime, 50.0f);
    LPF_1stOrderIIR_Init(&PitchPositionFileter, PID_InitParam.DeltaTime, 50.0f);

    osDelay(1000);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, GIMBAL_TASK_UPDATE_TICK);

        if (!Controller.isEnable)
        {
            Gimbal_Disable();
            continue;
        }

        Gimbal_YawPID_Calc();
        Gimbal_PitchPID_CalcWithConstrain();

        ChassisBoard_SendYawOutput(Gimbal.Yaw.Motor.Current.Set);
        //DjiMotor_CanID_0x1FF_Output();
        DjiMotor_CanID_0x1FE_Output();
    }
}

/// @brief 计算Yaw轴PID
/// @param
void Gimbal_YawPID_Calc(void)
{
    PID_AngleCalc(&Gimbal.Yaw.PositionPID, Inertial.Yaw, Controller.View.Yaw);

    static float LastViewYaw = 0;
    float DeltaYaw = AngleDiffF(Controller.View.Yaw, Gimbal.Yaw.LastViewYaw, Gimbal.Yaw.PositionPID.CircleResolution);
    float TargetSpeed = DeltaYaw / (GIMBAL_TASK_UPDATE_TICK / 1000.f);
    Gimbal.Yaw.LastViewYaw = Controller.View.Yaw;

    float kFF_Speed = 0.f;
    LPF_1stOrderIIR_Update(&YawSpeedFilter, Gimbal.Yaw.PositionPID.Output + TargetSpeed * kFF_Speed); 
    float SpeedSet = YawSpeedFilter.Output;
    //float SpeedSet = 3.f;
    PID_Calc(&Gimbal.Yaw.SpeedPID, Inertial.GyroLPF[AZ].Output, SpeedSet);

    // float raw_speed = Inertial.Gyro[AZ];
    // LPF_1stOrderIIR_Update(&YawSpeedFilter, raw_speed);
    // float smooth_speed = YawSpeedFilter.Output;

    // PID_Calc(&Gimbal.Yaw.SpeedPID, smooth_speed, Gimbal.Yaw.PositionPID.Output);

    // Gimbal.Yaw.Motor.Current.Set = Gimbal.Yaw.PositionPID.Output;

    //float kDamp_Accel = 0.05f;
    float kDamp_Accel = 100.f;
    //float AccelFeedback = Inertial.dGyroLPF[AZ].Output;
    Gimbal.Yaw.FinalOutput = Gimbal.Yaw.SpeedPID.Output - kDamp_Accel * Inertial.Gyro[AZ];

    if (Gimbal.Yaw.FinalOutput > Gimbal.Yaw.SpeedPID.MaxOut)
    {
        Gimbal.Yaw.FinalOutput = Gimbal.Yaw.SpeedPID.MaxOut;
    }
    else if (Gimbal.Yaw.FinalOutput < -Gimbal.Yaw.SpeedPID.MaxOut)
    {
        Gimbal.Yaw.FinalOutput = -Gimbal.Yaw.SpeedPID.MaxOut;
    }

    Gimbal.Yaw.Motor.Current.Set = Gimbal.Yaw.FinalOutput;
}

/// @brief 计算Pitch轴PID 根据Pitch轴电机编码器 计算超出限幅的角度大小 并检测云台目标角度是否会超出限幅
/// @param
void Gimbal_PitchPID_CalcWithConstrain(void)
{
    // 软限位
    const int PitchTopEnc = PITCH_MAX_ENCODER;
    const int PitchBottomEnc = PITCH_MIN_ENCODER; // 云台上抬对应编码器数值增大

    // 下列定义永远对应上抬增大的结果
    float ErrAngle = AngleDiffF(Controller.View.Pitch, Inertial.Pitch, Gimbal.Pitch.PositionPID.CircleResolution); // 与目标的差

    int TopDeltaEnc, BottomDeltaEnc;                                                       // 与限幅的差
    if (AngleDiffF(PitchTopEnc, PitchBottomEnc, Gimbal.Pitch.Motor.EncoderResolution) > 0) // 云台上抬对应编码器数值增大
    {
        TopDeltaEnc = AngleDiffF(PitchTopEnc, Gimbal.Pitch.Motor.Position.Real, Gimbal.Pitch.Motor.EncoderResolution);
        BottomDeltaEnc = AngleDiffF(PitchBottomEnc, Gimbal.Pitch.Motor.Position.Real, Gimbal.Pitch.Motor.EncoderResolution);
    }
    else // 云台上抬对应编码器数值减小
    {
        TopDeltaEnc = -AngleDiffF(PitchTopEnc, Gimbal.Pitch.Motor.Position.Real, Gimbal.Pitch.Motor.EncoderResolution);
        BottomDeltaEnc = -AngleDiffF(PitchBottomEnc, Gimbal.Pitch.Motor.Position.Real, Gimbal.Pitch.Motor.EncoderResolution);
    }

    float TopDeltaAngle = TopDeltaEnc * 360.f / Gimbal.Pitch.Motor.EncoderResolution;
    float BottomDeltaAngle = BottomDeltaEnc * 360.f / Gimbal.Pitch.Motor.EncoderResolution;
    
    if (ErrAngle > TopDeltaAngle)
        Controller.View.Pitch = Controller.View.Pitch - ErrAngle + TopDeltaAngle;
    else if (ErrAngle < BottomDeltaAngle)
        Controller.View.Pitch = Controller.View.Pitch - ErrAngle + BottomDeltaAngle;
    PID_AngleCalc(&Gimbal.Pitch.PositionPID, Inertial.Pitch, Controller.View.Pitch);
    // PID_AngleCalc(&Gimbal.Pitch.PositionPID, yawdegree, Controller.View.Pitch);
    //LPF_1stOrderIIR_Update(&PitchPositionFileter, Gimbal.Pitch.PositionPID.Output);

    PID_Calc(&Gimbal.Pitch.SpeedPID, Inertial.Gyro[AX], Gimbal.Pitch.PositionPID.Output);
    // PID_Calc(&Gimbal.Pitch.SpeedPID, Gimbal.Pitch.Motor.Speed.Real, Gimbal.Pitch.PositionPID.Output);

    // Gimbal.Pitch.SpeedPID.Output = 0;
    //  重力补偿
    arm_sin_cos_f32(Inertial.Pitch, &PitchSin, &PitchCos);
    //PitchSin = sinf(Inertial.Pitch);
    //PitchSin = sinhf(Inertial.Pitch);
    //PitchCos = cosf(Inertial.Pitch);
    float FeedForward = PitchCompensate_A * PitchCos + PitchCompensate_B * PitchSin + PitchCompensate_C;
    //FeedForward = 0;

    float kDamp_Accel = 1000.f;
    Gimbal.Pitch.FinalOutput = Gimbal.Pitch.SpeedPID.Output + FeedForward - kDamp_Accel * Inertial.Gyro[AX];
    
    if (Gimbal.Pitch.FinalOutput > Gimbal.Pitch.SpeedPID.MaxOut)
    {
        Gimbal.Pitch.FinalOutput = Gimbal.Pitch.SpeedPID.MaxOut;
    }
    else if (Gimbal.Pitch.FinalOutput < -Gimbal.Pitch.SpeedPID.MaxOut)
    {
        Gimbal.Pitch.FinalOutput = -Gimbal.Pitch.SpeedPID.MaxOut;
    }

    Gimbal.Pitch.Motor.Current.Set = Gimbal.Pitch.FinalOutput;

}

void Gimbal_Disable(void)
{
    ChassisBoard_SendYawOutput(0);

    PID_Clear(&Gimbal.Pitch.PositionPID);
    PID_Clear(&Gimbal.Pitch.SpeedPID);
    PID_Clear(&Gimbal.Yaw.PositionPID);
    PID_Clear(&Gimbal.Yaw.SpeedPID);
}
