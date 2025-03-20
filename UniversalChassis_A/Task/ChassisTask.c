/**
 * @attention   采用UTF-8字符集编码
 * @brief       底盘任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     底盘控制器的更新任务
 *              实现了麦轮平台运动学和小陀螺
 *              实现了量纲的归一化
 */

#include "header.h"

#define CHASSIS_TASK_UPDATE_TICK 2

Chassis_t Chassis;

void Chassis_FollowPID_Calc(PID_t* pid, float real, float set);
void Chassis_Mecanum(void);
void Chassis_InvMecanumWithMoveConstrain(void);
void Chassis_MotorOutput(void);
void Chassis_Disable(void);
float Chassis_MotorDetect(void);

float Chassis_MotorDetect(void)     // 底盘麦轮脱机检测
{
    float Wheel_Set = 0;
    int Wheel_ErrorID = 0;

    for (Wheel_ErrorID = 0; Wheel_ErrorID < 4; Wheel_ErrorID++)
    {
        DjiMotor_OfflineDetect(DjiMotor_CanID_0x200_List[Wheel_ErrorID]);
        if (DjiMotor_CanID_0x200_List[Wheel_ErrorID]->isOffline == SET)
        {
            break;
        }
    }
    switch (Wheel_ErrorID)
    {
        case WHEEL_FL:
        case WHEEL_RR:
            Wheel_Set = 45.f + (atan2f(-Controller.Move.LR.Set.Limited, Controller.Move.FB.Set.Limited) * 57.f );
            break;
        case WHEEL_FR:
        case WHEEL_RL:	
            Wheel_Set = -45.f + (atan2f(-Controller.Move.LR.Set.Limited, Controller.Move.FB.Set.Limited) * 57.f );
            break; 
        default:
            Wheel_Set = 0;
            break;
    }
    return Wheel_Set;
	    
}
void ChassisTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    float FB, LR, CCW_CW;

    PID_InitStruct_t PID_InitParam = { 0 };
    PID_InitParam.DeltaTime = CHASSIS_TASK_UPDATE_TICK / 1000.f;

    M3508_Init(&Chassis.Wheel[WHEEL_FL].Motor, 1);
    M3508_Init(&Chassis.Wheel[WHEEL_FR].Motor, 2);
    M3508_Init(&Chassis.Wheel[WHEEL_RL].Motor, 3);
    M3508_Init(&Chassis.Wheel[WHEEL_RR].Motor, 4);

    //轮组电机速度环PID
    PID_InitParam.kP = 13;
    PID_InitParam.kI = 0.03;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = CHASSIS_MOTOR_MAX_RPM;
    PID_InitParam.MaxOutput = 14000;
    PID_InitParam.I_Max = 2000;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = CHASSIS_MOTOR_MAX_RPM;
    PID_Init(&Chassis.Wheel[WHEEL_FL].SpeedPID, &PID_InitParam);
    PID_Init(&Chassis.Wheel[WHEEL_FR].SpeedPID, &PID_InitParam);
    PID_Init(&Chassis.Wheel[WHEEL_RL].SpeedPID, &PID_InitParam);
    PID_Init(&Chassis.Wheel[WHEEL_RR].SpeedPID, &PID_InitParam);

    //底盘跟随位置环PID
    //跟随环采用分段参数 PID参数在计算函数中根据误差大小赋值
    PID_InitParam.kP = 0;
    PID_InitParam.kI = 0;
    PID_InitParam.kD = 0;
    PID_InitParam.CircleResolution = 360;
    PID_InitParam.MaxError = 180;
    PID_InitParam.MaxOutput = 360;
    PID_InitParam.DeadBand = 1; //左右各1度的死区
    PID_Init(&Chassis.FollowPID, &PID_InitParam);

    osDelay(1000);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CHASSIS_TASK_UPDATE_TICK);

        //获取底盘和云台间角度差和其正余弦
        float MotorYawPosDegree = Motor_GetPositionDegree(&Gimbal.MotorYaw);
        float YawInitPosDegree = YAW_INIT_ENCODER * 360.f / Gimbal.MotorYaw.EncoderResolution;
        float ChassisGimbalAngle = AngleDiffF(YawInitPosDegree, MotorYawPosDegree, Gimbal.MotorYaw.EncoderResolution);
        float ChassisGimbalAngleSin, ChassisGimbalAngleCos;
        arm_sin_cos_f32(ChassisGimbalAngle, &ChassisGimbalAngleSin, &ChassisGimbalAngleCos);

        //麦伦正运动学 该数据将提供给惯导
        Chassis_Mecanum();
        //底盘坐标系转换为云台坐标系
        FB = Chassis.Move.FB.Real * ChassisGimbalAngleCos + Chassis.Move.LR.Real * -ChassisGimbalAngleSin;
        LR = Chassis.Move.FB.Real * ChassisGimbalAngleSin + Chassis.Move.LR.Real * ChassisGimbalAngleCos;
        //计算在水平面内投影的速度
        Controller.Move.FB.Real = FB / 60.f / Chassis.Wheel->Motor.GearRatio * (2 * PI * WHEEL_RADIUS) * arm_cos_f32(DEG2RAD(Inertial.Pitch));
        Controller.Move.LR.Real = LR / 60.f / Chassis.Wheel->Motor.GearRatio * (2 * PI * WHEEL_RADIUS) * arm_cos_f32(DEG2RAD(Inertial.Roll));
        GimbalBoard_SendSpeed();
        
        //使能控制
        if (Controller.isEnable == RESET)
        {
            Chassis_Disable();
            continue;
        }

        //麦伦逆运动学
        //云台坐标系转换为底盘坐标系
        FB = Controller.Move.FB.Set.Limited * ChassisGimbalAngleCos + Controller.Move.LR.Set.Limited * ChassisGimbalAngleSin;
        LR = Controller.Move.FB.Set.Limited * -ChassisGimbalAngleSin + Controller.Move.LR.Set.Limited * ChassisGimbalAngleCos;
        //底盘跟随环
        if (Controller.isSpinMode == RESET)
        {
            float Wheel_Set = Chassis_MotorDetect();
            Wheel_Set += fabsf(AngleDiffF(YawInitPosDegree + Wheel_Set, MotorYawPosDegree, 360)) > 120 ? 180 : 0;
					
            Chassis.FollowPID.DeadBand = !Gimbal.AimingOn ? 1 : 20;
            Chassis_FollowPID_Calc(&Chassis.FollowPID, MotorYawPosDegree, YawInitPosDegree + Wheel_Set);
            CCW_CW = Chassis.FollowPID.Output;
        }
        else
        {
            CCW_CW = CHASSIS_SPIN_SPEED;
        }
        Chassis.Move.FB.Set = FB / (2 * PI * WHEEL_RADIUS) * Chassis.Wheel->Motor.GearRatio * 60.f;
        Chassis.Move.LR.Set = LR / (2 * PI * WHEEL_RADIUS) * Chassis.Wheel->Motor.GearRatio * 60.f;
        Chassis.Move.CCW_CW.Set = DEG2RAD(CCW_CW) * MECANUM_RADIUS / (2 * PI * WHEEL_RADIUS) * Chassis.Wheel->Motor.GearRatio * 60.f;
        Chassis_InvMecanumWithMoveConstrain();

        // float SpeedError = powf(powf(Controller.Move.FB.Real - FusionINS.Robot.Speed.FB, 2) + powf(Controller.Move.LR.Real - FusionINS.Robot.Speed.LR, 2), 0.5);
        for (int i = 0; i < 4; i++)
        {
            // Chassis.Wheel[i].SpeedPID.MaxOut = 14000 - Constrain(SpeedError * f1, 12800, 0);
            Motor_SpeedPID_Calc(&Chassis.Wheel[i].Motor, &Chassis.Wheel[i].SpeedPID);
        }


        Chassis_MotorOutput();
    }
}

void Chassis_FollowPID_Calc(PID_t* pid, float real, float set)
{
    //过零点时优先转劣弧
    float error = AngleDiffF(set, real, 360);
    float AbsError = fabsf(error);

    if (AbsError > 120)
    {
        pid->kP = 15.f;
        pid->kD_ddt = 0;
    }
    else if (AbsError > 60)
    {
        pid->kP = 13.5f;
        pid->kD_ddt = 0.1f / pid->DeltaTime;
    }
    else if (AbsError > 30)
    {
        pid->kP = 12.f;
        pid->kD_ddt = 0.28f / pid->DeltaTime;
    }
    else
    {
        pid->kP = 12.f;
        pid->kD_ddt = 0.38f / pid->DeltaTime;
    }

    //将误差控制为0 相当于将电机角度控制为YAW_INIT_ENCODER 且error已经为劣弧因此无需调用PID_AngleCalc
    PID_Calc(pid, error, 0);
}

void Chassis_Mecanum(void)
{
    Chassis.Move.FB.Real = (
        Chassis.Wheel[WHEEL_FL].Motor.Speed.Real +
        Chassis.Wheel[WHEEL_RL].Motor.Speed.Real +
        (-Chassis.Wheel[WHEEL_RR].Motor.Speed.Real) +
        (-Chassis.Wheel[WHEEL_FR].Motor.Speed.Real)) / 4;
    Chassis.Move.LR.Real = (
        -Chassis.Wheel[WHEEL_FL].Motor.Speed.Real +
        Chassis.Wheel[WHEEL_RL].Motor.Speed.Real +
        -(-Chassis.Wheel[WHEEL_RR].Motor.Speed.Real) +
        (-Chassis.Wheel[WHEEL_FR].Motor.Speed.Real)) / 4;
    Chassis.Move.CCW_CW.Real = (
        -Chassis.Wheel[WHEEL_FL].Motor.Speed.Real +
        -Chassis.Wheel[WHEEL_RL].Motor.Speed.Real +
        (-Chassis.Wheel[WHEEL_RR].Motor.Speed.Real) +
        (-Chassis.Wheel[WHEEL_FR].Motor.Speed.Real)) / 4;
}

/// @brief 为了保证运动合成后任何轮组都不超速运转 在优先保证小陀螺转速的情况下限制平移速度
/// @param  
void Chassis_InvMecanumWithMoveConstrain(void)
{
    //脉轮运动学的平移分量
    int MoveFbLr[4];
    MoveFbLr[WHEEL_FL] = Chassis.Move.FB.Set - Chassis.Move.LR.Set;
    MoveFbLr[WHEEL_RL] = Chassis.Move.FB.Set + Chassis.Move.LR.Set;
    MoveFbLr[WHEEL_RR] = Chassis.Move.FB.Set - Chassis.Move.LR.Set;
    MoveFbLr[WHEEL_FR] = Chassis.Move.FB.Set + Chassis.Move.LR.Set;

    int MaxRPM = 0;
    do
    {
        Chassis.Wheel[WHEEL_FL].Motor.Speed.Set = (MoveFbLr[WHEEL_FL] - Chassis.Move.CCW_CW.Set);
        Chassis.Wheel[WHEEL_RL].Motor.Speed.Set = (MoveFbLr[WHEEL_RL] - Chassis.Move.CCW_CW.Set);
        Chassis.Wheel[WHEEL_RR].Motor.Speed.Set = -(MoveFbLr[WHEEL_RR] + Chassis.Move.CCW_CW.Set);
        Chassis.Wheel[WHEEL_FR].Motor.Speed.Set = -(MoveFbLr[WHEEL_FR] + Chassis.Move.CCW_CW.Set);

        MaxRPM = 0;
        for (int i = 0; i < 4; i++)
        {
            if (abs(Chassis.Wheel[i].Motor.Speed.Set) > MaxRPM)
                MaxRPM = abs(Chassis.Wheel[i].Motor.Speed.Set);
        }

        if (MaxRPM > CHASSIS_MOTOR_MAX_RPM)
        {
            float RpmZoomFactor = CHASSIS_MOTOR_MAX_RPM / (float)MaxRPM;
            for (int i = 0; i < 4; i++)
                MoveFbLr[i] *= RpmZoomFactor;
        }
    } while (MaxRPM > CHASSIS_MOTOR_MAX_RPM);
}

void Chassis_MotorOutput(void)
{
    DjiMotor_CanID_0x200_Output();
}

void Chassis_Disable(void)
{
    Chassis.Wheel[WHEEL_FL].Motor.Current.Set = 0;
    Chassis.Wheel[WHEEL_FR].Motor.Current.Set = 0;
    Chassis.Wheel[WHEEL_RL].Motor.Current.Set = 0;
    Chassis.Wheel[WHEEL_RR].Motor.Current.Set = 0;
    Chassis_MotorOutput();

    PID_Clear(&Chassis.Wheel[WHEEL_FL].SpeedPID);
    PID_Clear(&Chassis.Wheel[WHEEL_FR].SpeedPID);
    PID_Clear(&Chassis.Wheel[WHEEL_RL].SpeedPID);
    PID_Clear(&Chassis.Wheel[WHEEL_RR].SpeedPID);
    PID_Clear(&Chassis.FollowPID);
}
