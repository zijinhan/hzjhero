/**
 * @attention   采用GB2312字符集编码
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
void Chassis_McknumWithMoveConstrain(void);
void Chassis_MotorOutput(void);
void Chassis_Disable(void);

void ChassisTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    PID_InitStruct_t PID_InitParam = { 0 };
    PID_InitParam.DeltaTime = CHASSIS_TASK_UPDATE_TICK / 1000.f;

    M3508_Init(&Chassis.Motor[CM_FL], 5);
    M3508_Init(&Chassis.Motor[CM_FR], 6);
    M3508_Init(&Chassis.Motor[CM_RL], 7);
    M3508_Init(&Chassis.Motor[CM_RR], 8);

    //轮组电机速度环PID
    PID_InitParam.kP = 13;
    PID_InitParam.kI = 0.03;
    PID_InitParam.kD = 0;
    PID_InitParam.MaxError = CHASSIS_MOTOR_MAX_RPM;
    PID_InitParam.MaxOutput = 14000;
    PID_InitParam.I_Max = 2000;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = CHASSIS_MOTOR_MAX_RPM;
    PID_Init(&Chassis.MotorSpeedPID[CM_FL], &PID_InitParam);
    PID_Init(&Chassis.MotorSpeedPID[CM_FR], &PID_InitParam);
    PID_Init(&Chassis.MotorSpeedPID[CM_RL], &PID_InitParam);
    PID_Init(&Chassis.MotorSpeedPID[CM_RR], &PID_InitParam);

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

        if (Controller.isEnable == RESET)
        {
            Chassis_Disable();
            continue;
        }

        float FB, LR, CCW_CW;

        //获取底盘和云台间角度差和其正余弦
        float MotorYawPosDegree = Motor_GetPositionDegree(&Gimbal.MotorYaw);
        float YawInitPosDegree = YAW_INIT_ENCODER * 360.f / Gimbal.MotorYaw.EncoderResolution;
        float ChassisGimbalAngle = AngleDiffF(YawInitPosDegree, MotorYawPosDegree, Gimbal.MotorYaw.EncoderResolution);
        float ChassisGimbalAngleSin, ChassisGimbalAngleCos;
        arm_sin_cos_f32(ChassisGimbalAngle, &ChassisGimbalAngleSin, &ChassisGimbalAngleCos);

        //云台坐标系转换为底盘坐标系
        FB = Controller.Move.FB * ChassisGimbalAngleCos + Controller.Move.LR * ChassisGimbalAngleSin;
        LR = Controller.Move.FB * -ChassisGimbalAngleSin + Controller.Move.LR * ChassisGimbalAngleCos;

        //底盘跟随环
        if (Controller.isSpinMode == RESET)
        {
            Chassis_FollowPID_Calc(&Chassis.FollowPID, MotorYawPosDegree, YawInitPosDegree);
            CCW_CW = Chassis.FollowPID.Output;
        }
        else
        {
            CCW_CW = CHASSIS_SPIN_SPEED;
        }

        Chassis.Move.FB = FB / (2 * PI * WHEEL_RADIUS) * Chassis.Motor->GearRatio * 60.f;
        Chassis.Move.LR = LR / (2 * PI * WHEEL_RADIUS) * Chassis.Motor->GearRatio * 60.f;
        Chassis.Move.CCW_CW = DEG2RAD(CCW_CW) * MCKNUM_RADIUS / (2 * PI * WHEEL_RADIUS) * Chassis.Motor->GearRatio * 60.f;
        Chassis_McknumWithMoveConstrain();

        Motor_SpeedPID_Calc(&Chassis.Motor[CM_FL], &Chassis.MotorSpeedPID[CM_FL]);
        Motor_SpeedPID_Calc(&Chassis.Motor[CM_FR], &Chassis.MotorSpeedPID[CM_FR]);
        Motor_SpeedPID_Calc(&Chassis.Motor[CM_RL], &Chassis.MotorSpeedPID[CM_RL]);
        Motor_SpeedPID_Calc(&Chassis.Motor[CM_RR], &Chassis.MotorSpeedPID[CM_RR]);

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
        pid->kD_ddt = 0.38f / pid->DeltaTime;
    }
    else
    {
        pid->kP = 12.f;
        pid->kD_ddt = 0.58f / pid->DeltaTime;
    }

    //将误差控制为0 相当于将电机角度控制为YAW_INIT_ENCODER 且error已经为劣弧因此无需调用PID_AngleCalc
    PID_Calc(pid, error, 0);
}

/// @brief 为了保证运动合成后任何轮组都不超速运转 在优先保证小陀螺转速的情况下限制平移速度
/// @param  
void Chassis_McknumWithMoveConstrain(void)
{
    //脉轮运动学的平移分量
    int MoveFbLr[4];
    MoveFbLr[CM_FL] = Chassis.Move.FB - Chassis.Move.LR;
    MoveFbLr[CM_RL] = Chassis.Move.FB + Chassis.Move.LR;
    MoveFbLr[CM_RR] = Chassis.Move.FB - Chassis.Move.LR;
    MoveFbLr[CM_FR] = Chassis.Move.FB + Chassis.Move.LR;

    int MaxRPM = 0;
    do
    {
        Chassis.Motor[CM_FL].Speed.Set = (MoveFbLr[CM_FL] - Chassis.Move.CCW_CW);
        Chassis.Motor[CM_RL].Speed.Set = (MoveFbLr[CM_RL] - Chassis.Move.CCW_CW);
        Chassis.Motor[CM_RR].Speed.Set = -(MoveFbLr[CM_RR] + Chassis.Move.CCW_CW);
        Chassis.Motor[CM_FR].Speed.Set = -(MoveFbLr[CM_FR] + Chassis.Move.CCW_CW);

        MaxRPM = 0;
        for (int i = 0; i < 4; i++)
        {
            if (abs(Chassis.Motor[i].Speed.Set) > MaxRPM)
                MaxRPM = abs(Chassis.Motor[i].Speed.Set);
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
		//DjiMotor_CanID_0x1FF_Output();
		//DjiMotor_CanID_0x1FF_Output();
}

void Chassis_Disable(void)
{
    Chassis.Motor[CM_FL].Current.Set = 0;
    Chassis.Motor[CM_FR].Current.Set = 0;
    Chassis.Motor[CM_RL].Current.Set = 0;
    Chassis.Motor[CM_RR].Current.Set = 0;
    Chassis_MotorOutput();

    PID_Clear(&Chassis.MotorSpeedPID[CM_FL]);
    PID_Clear(&Chassis.MotorSpeedPID[CM_FR]);
    PID_Clear(&Chassis.MotorSpeedPID[CM_RL]);
    PID_Clear(&Chassis.MotorSpeedPID[CM_RR]);
    PID_Clear(&Chassis.FollowPID);
}
