/**
 * @attention   采用UTF-8字符集编码
 * @brief       云台任务 改进俯仰限幅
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

float PitchSin, PitchCos;

void Gimbal_YawPID_Calc(void);
void Gimbal_PitchPID_CalcWithConstrain(void);
void Gimbal_Pitch_ConstrainTarget(void);
void Gimbal_Disable(void);

void Gimbal_Yaw_AngleCtrl(void);
void Gimbal_Yaw_SpeedCtrl(void);
void Gimbal_Yaw_ForceCtrl(void);
void Gimbal_Pitch_AngleCtrl(void);
void Gimbal_Pitch_SpeedCtrl(void);
void Gimbal_Pitch_ForceCtrl(void);

void Gimbal_Motor_Output(void);

void GimbalTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = GIMBAL_TASK_UPDATE_TICK / 1000.f;

    GM6020_Init(&Gimbal.Pitch.Motor, 2);
    GM6020_Init(&Gimbal.Yaw.Motor, 0);

    Gimbal.Pitch.PitchCompensate[0] = 0.f;
    Gimbal.Pitch.PitchCompensate[1] = 0.f;
    Gimbal.Pitch.PitchCompensate[2] = 0.f;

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

    Gimbal_InertiaInit();

    osDelay(1000);
    PreviousWakeTime = osKernelSysTick();

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, GIMBAL_TASK_UPDATE_TICK);

        // 辨识任务独占目标角、PID和电机输出，普通任务等待其结束
        if (Gimbal_IsInertiaCalibrationActive())
        {
            // 创建任务失败或辨识失败时，持续保持零输出
            if (Gimbal.GimbalInertiaCaliMode == GIMBAL_InertiaCali_MODE_FAILED)
                Gimbal_Disable();
            continue;
        }

        if (!Controller.isMaster)
        {
            Gimbal_Disable();
            continue;
        }

        switch (Controller.GimbalCtrlMode.PitchCtrlMode)
        {
        case ANGLE_CONTROL:
            Gimbal_Pitch_AngleCtrl();
            break;
        case SPEED_CONTROL:
            Gimbal_Pitch_SpeedCtrl();
            break;
        case FORCE_CONTROL:
            Gimbal_Pitch_ForceCtrl();
            break;
        default:
            break;
        }

        switch (Controller.GimbalCtrlMode.YawCtrlMode)
        {
        case ANGLE_CONTROL:
            Gimbal_Yaw_AngleCtrl();
            break;
        case SPEED_CONTROL:
            Gimbal_Yaw_SpeedCtrl();
            break;
        case FORCE_CONTROL:
            Gimbal_Yaw_ForceCtrl();
            break;
        default:
            break;
        }       

        Gimbal_Motor_Output();

    }
}



/// @brief 计算Yaw轴PID
/// @param
void Gimbal_YawPID_Calc(void)
{
    PID_AngleCalc(&Gimbal.Yaw.PositionPID, Inertial.Yaw, Controller.View.Yaw);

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

    Gimbal.Pitch.SpeedPID.Output = 0;
    //  重力补偿
    arm_sin_cos_f32(Inertial.Pitch, &PitchSin, &PitchCos);
    //PitchSin = sinf(Inertial.Pitch);
    //PitchSin = sinhf(Inertial.Pitch);
    //PitchCos = cosf(Inertial.Pitch);
    float FeedForward = Gimbal.Pitch.PitchCompensate[0] * PitchSin + Gimbal.Pitch.PitchCompensate[1] * PitchCos + Gimbal.Pitch.PitchCompensate[2];
    //FeedForward = 0;

    // float kDamp_Accel = 1000.f;
    float kDamp_Accel = 0;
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

/**
 * @brief Yaw轴角度控制模式
 */
void Gimbal_Yaw_AngleCtrl(void)
{
    float kFF_Speed = 0.f;
    float kDamp_Accel = 100.f;

    PID_AngleCalc(&Gimbal.Yaw.PositionPID, Inertial.Yaw, Controller.View.Yaw);

    float DeltaYaw = AngleDiffF(Controller.View.Yaw, Gimbal.Yaw.LastViewYaw, Gimbal.Yaw.PositionPID.CircleResolution);
    float TargetSpeed = DeltaYaw / (GIMBAL_TASK_UPDATE_TICK / 1000.f);
    Gimbal.Yaw.LastViewYaw = Controller.View.Yaw;

    LPF_1stOrderIIR_Update(&YawSpeedFilter, Gimbal.Yaw.PositionPID.Output + TargetSpeed * kFF_Speed); 
    float SpeedSet = YawSpeedFilter.Output;
    
    PID_Calc(&Gimbal.Yaw.SpeedPID, Inertial.GyroLPF[AZ].Output, SpeedSet);

    Gimbal.Yaw.FinalOutput = Gimbal.Yaw.SpeedPID.Output - kDamp_Accel * Inertial.Gyro[AZ];
    Gimbal.Yaw.FinalOutput = ConstrainF(Gimbal.Yaw.FinalOutput, Gimbal.Yaw.SpeedPID.MaxOut, -Gimbal.Yaw.SpeedPID.MaxOut);

    Gimbal.Yaw.Motor.Current.Set = Gimbal.Yaw.FinalOutput;
}

/**
 * @brief Yaw轴角速度控制模式
 */
void Gimbal_Yaw_SpeedCtrl(void)
{
    float kDamp_Accel = 100.f;
    float SpeedSet = NUC.YawDataRecieve;
    PID_Calc(&Gimbal.Yaw.SpeedPID, Inertial.GyroLPF[AZ].Output, SpeedSet);

    Gimbal.Yaw.FinalOutput = Gimbal.Yaw.SpeedPID.Output - kDamp_Accel * Inertial.Gyro[AZ];
    Gimbal.Yaw.FinalOutput = ConstrainF(Gimbal.Yaw.FinalOutput, Gimbal.Yaw.SpeedPID.MaxOut, -Gimbal.Yaw.SpeedPID.MaxOut);

    Gimbal.Yaw.Motor.Current.Set = Gimbal.Yaw.FinalOutput;
}

/**
 * @brief Yaw轴角加速度控制模式
 * 
 */
void Gimbal_Yaw_ForceCtrl(void)
{
    float ForceSet = NUC.YawDataRecieve;
    Gimbal.Yaw.Motor.Torque.Set = Gimbal.Yaw_SMC.rls.theta[0] * ForceSet + Gimbal.Yaw_SMC.rls.theta[1] * Inertial.Gyro[AZ] + Gimbal.Yaw_SMC.rls.theta[2] * tanhf(Inertial.Gyro[AZ] / YAW_COULOMB_SMOOTH_SPEED);
    Gimbal.Yaw.FinalOutput = Gimbal.Yaw.Motor.Torque.Set / Gimbal.Yaw.Motor.Torque.Percount;
    Gimbal.Yaw.FinalOutput = ConstrainF(Gimbal.Yaw.FinalOutput, Gimbal.Yaw.SpeedPID.MaxOut, -Gimbal.Yaw.SpeedPID.MaxOut);

    Gimbal.Yaw.Motor.Current.Set = Gimbal.Yaw.FinalOutput;
}

/**
 * @brief Pitch轴角度控制模式
 */
void Gimbal_Pitch_AngleCtrl(void)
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


    float kDamp_Accel = 0;
    PID_AngleCalc(&Gimbal.Pitch.PositionPID, Inertial.Pitch, Controller.View.Pitch);

    PID_Calc(&Gimbal.Pitch.SpeedPID, Inertial.Gyro[AX], Gimbal.Pitch.PositionPID.Output);

    //  重力补偿
    //PitchSin = sinf(Inertial.Pitch);
    //PitchSin = sinhf(Inertial.Pitch);
    //PitchCos = cosf(Inertial.Pitch);
    arm_sin_cos_f32(Inertial.Pitch, &PitchSin, &PitchCos);
    
    float FeedForward = Gimbal.Pitch.PitchCompensate[0] * PitchSin + Gimbal.Pitch.PitchCompensate[1] * PitchCos + Gimbal.Pitch.PitchCompensate[2];
    Gimbal.Pitch.FinalOutput = Gimbal.Pitch.SpeedPID.Output + FeedForward - kDamp_Accel * Inertial.Gyro[AX];
    
    Gimbal.Pitch.FinalOutput = ConstrainF(Gimbal.Pitch.FinalOutput, Gimbal.Pitch.SpeedPID.MaxOut, -Gimbal.Pitch.SpeedPID.MaxOut);

    Gimbal.Pitch.Motor.Current.Set = Gimbal.Pitch.FinalOutput;
}

/**
 * @brief Pitch轴角速度控制模式
 */
void Gimbal_Pitch_SpeedCtrl(void)
{
    float kDamp_Accel = 0;
    float SpeedSet = NUC.PitchDataRecieve;
    PID_Calc(&Gimbal.Pitch.SpeedPID, Inertial.Gyro[AX], SpeedSet);

    arm_sin_cos_f32(Inertial.Pitch, &PitchSin, &PitchCos);
    float FeedForward = Gimbal.Pitch.PitchCompensate[0] * PitchSin + Gimbal.Pitch.PitchCompensate[1] * PitchCos + Gimbal.Pitch.PitchCompensate[2];

    Gimbal.Pitch.FinalOutput = Gimbal.Pitch.SpeedPID.Output + FeedForward - kDamp_Accel * Inertial.Gyro[AX];
    Gimbal.Pitch.FinalOutput = ConstrainF(Gimbal.Pitch.FinalOutput, Gimbal.Pitch.SpeedPID.MaxOut, -Gimbal.Pitch.SpeedPID.MaxOut);

    Gimbal.Pitch.Motor.Current.Set = Gimbal.Pitch.FinalOutput;
}

/**
 * @brief Pitch轴角加速度控制模式
 * 
 */
void Gimbal_Pitch_ForceCtrl(void)
{
    float ForceSet = NUC.PitchDataRecieve;
    Gimbal.Pitch.Motor.Torque.Set = Gimbal.Pitch_SMC.rls.theta[0] * ForceSet + Gimbal.Yaw_SMC.rls.theta[1] * Inertial.Pitch + Gimbal.Yaw_SMC.rls.theta[2] * Inertial.Pitch;
    Gimbal.Pitch.FinalOutput = Gimbal.Pitch.Motor.Torque.Set / Gimbal.Pitch.Motor.Torque.Percount;
    Gimbal.Pitch.FinalOutput = ConstrainF(Gimbal.Pitch.FinalOutput, Gimbal.Pitch.SpeedPID.MaxOut, -Gimbal.Pitch.SpeedPID.MaxOut);

    Gimbal.Pitch.Motor.Current.Set = Gimbal.Pitch.FinalOutput;
}

/**
 * @brief 根据Pitch电机编码器限制目标角度
 */
void Gimbal_Pitch_ConstrainTarget(void)
{
    switch (Controller.GimbalCtrlMode.PitchCtrlMode)
    {
    case ANGLE_CONTROL:
        const int PitchTopEnc = PITCH_MAX_ENCODER;
        const int PitchBottomEnc = PITCH_MIN_ENCODER;

        float ErrAngle = AngleDiffF(Controller.View.Pitch, Inertial.Pitch, Gimbal.Pitch.PositionPID.CircleResolution);
        int TopDeltaEnc, BottomDeltaEnc;

        // 将编码器差值统一为上抬为正
        if (AngleDiffF(PitchTopEnc, PitchBottomEnc, Gimbal.Pitch.Motor.EncoderResolution) > 0)
        {
            TopDeltaEnc = AngleDiffF(PitchTopEnc, Gimbal.Pitch.Motor.Position.Real, Gimbal.Pitch.Motor.EncoderResolution);
            BottomDeltaEnc = AngleDiffF(PitchBottomEnc, Gimbal.Pitch.Motor.Position.Real, Gimbal.Pitch.Motor.EncoderResolution);
        }
        else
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
        break;
    case SPEED_CONTROL:
        break;
    case FORCE_CONTROL:
        break;
    default:
        break;
    }
    
}

/**
 * @brief 根据剩余行程计算朝该方向允许的最大速度
 * @param Distance 距软件边界的距离 rad，负值表示已经越界
 */
static float Gimbal_Pitch_GetLimitSpeed(float Distance)
{
    float SpeedLimit;
    float DelaySpeed = PITCH_LIMIT_BRAKE_ACCEL * PITCH_LIMIT_DELAY;

    // 越界后给出向内恢复的速度
    if (Distance <= 0)
        return ConstrainF(PITCH_LIMIT_POSITION_KP * Distance, 0, -PITCH_LIMIT_RETURN_SPEED);

    // 同时考虑响应延迟和制动距离
    SpeedLimit = sqrtf(DelaySpeed * DelaySpeed + 2.f * PITCH_LIMIT_BRAKE_ACCEL * Distance) - DelaySpeed;

    // 接近边界时进一步平滑减速
    if (SpeedLimit > PITCH_LIMIT_POSITION_KP * Distance)
        SpeedLimit = PITCH_LIMIT_POSITION_KP * Distance;

    return ConstrainF(SpeedLimit, PITCH_LIMIT_SPEED_MAX, 0);
}

/**
 * @brief 计算Pitch机械相对速度及其允许范围
 * @note 上抬为正，速度单位均为rad/s
 */
static void Gimbal_Pitch_GetMotionLimit(float* Speed, float* SpeedMin, float* SpeedMax)
{
    float Direction = 1.f;
    float TopDistance;
    float BottomDistance;
    float EncoderResolution = Gimbal.Pitch.Motor.EncoderResolution;

    if (AngleDiffF(PITCH_MAX_ENCODER, PITCH_MIN_ENCODER, EncoderResolution) < 0)
        Direction = -1.f;

    // 到上下机械边界的距离，均以处于边界内为正
    TopDistance = Direction * AngleDiffF(PITCH_MAX_ENCODER,
                                        Gimbal.Pitch.Motor.Position.Real,
                                        EncoderResolution);

    BottomDistance = -Direction * AngleDiffF(PITCH_MIN_ENCODER,
                                            Gimbal.Pitch.Motor.Position.Real,
                                            EncoderResolution);

    TopDistance = TopDistance * 2.f * PI / EncoderResolution;
    BottomDistance = BottomDistance * 2.f * PI / EncoderResolution;

    TopDistance -= DEG2RAD(PITCH_LIMIT_MARGIN_DEG);
    BottomDistance -= DEG2RAD(PITCH_LIMIT_MARGIN_DEG);

    *SpeedMax = Gimbal_Pitch_GetLimitSpeed(TopDistance);
    *SpeedMin = -Gimbal_Pitch_GetLimitSpeed(BottomDistance);

    // GM6020转速反馈为rpm，当前GearRatio为1
    *Speed = Direction * Gimbal.Pitch.Motor.Speed.Real * 2.f * PI / 60.f;
}

/**
 * @brief 计算Pitch速度闭环及重力补偿
 * @param SpeedSet 目标角速度 rad/s
 * @param SpeedReal 同一坐标系下的反馈角速度 rad/s
 */
static void Gimbal_Pitch_SpeedPID_Calc(float SpeedSet, float SpeedReal)
{
    float PitchSin, PitchCos;
    float FeedForward;

    PID_Calc(&Gimbal.Pitch.SpeedPID, SpeedReal, SpeedSet);

    arm_sin_cos_f32(Inertial.Pitch, &PitchSin, &PitchCos);

    FeedForward = Gimbal.Pitch.PitchCompensate[0] * PitchSin +
                  Gimbal.Pitch.PitchCompensate[1] * PitchCos +
                  Gimbal.Pitch.PitchCompensate[2];

    Gimbal.Pitch.FinalOutput = Gimbal.Pitch.SpeedPID.Output + FeedForward;
    Gimbal.Pitch.FinalOutput = ConstrainF(Gimbal.Pitch.FinalOutput,
                                         Gimbal.Pitch.SpeedPID.MaxOut,
                                         -Gimbal.Pitch.SpeedPID.MaxOut);

    Gimbal.Pitch.Motor.Current.Set = Gimbal.Pitch.FinalOutput;
}

/**
 * @brief 云台电机打包输出
 */
void Gimbal_Motor_Output(void)
{
    ChassisBoard_SendYawOutput(Gimbal.Yaw.Motor.Current.Set);
    DjiMotor_CanID_0x1FE_Output();
}

void Gimbal_Disable(void)
{
    Gimbal.Pitch.Motor.Current.Set = 0;
    Gimbal.Yaw.Motor.Current.Set = 0;
    ChassisBoard_SendYawOutput(0);
    DjiMotor_CanID_0x1FE_Output();

    PID_Clear(&Gimbal.Pitch.PositionPID);
    PID_Clear(&Gimbal.Pitch.SpeedPID);
    PID_Clear(&Gimbal.Yaw.PositionPID);
    PID_Clear(&Gimbal.Yaw.SpeedPID);
}













