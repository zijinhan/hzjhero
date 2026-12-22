/** 双 DM4310 pitch，2 ms 外部位置/速度双环；yaw 沿用原控制器。 */
#include "header.h"
#include "task.h"

#define GIMBAL_TASK_UPDATE_TICK 2
Gimbal_t Gimbal;
static LPF_1stOrderIIR_t YawSpeedFilter;

int Gimbal_PitchMotorOnline(const DM4310_t *motor)
{
    return motor->LastOnlineTick != 0U &&
           (uint32_t)(HAL_GetTick() - motor->LastOnlineTick) <= PITCH_DM_TIMEOUT_MS;
}

/* CAN2: 与参考工程相同，前四字节 yaw，后四字节 pitch，单位度/度每秒。 */
void Gimbal_ReceivePitchImu(uint32_t id, const uint8_t data[8])
{
    float value;
    memcpy(&value, &data[4], sizeof(value));
    if (!isfinite(value))
        return;
    if (id == BOARD_COMM_SHOOTER_IMU_ATT_CANID)
    {
        Gimbal.PitchImu.AngleRad = DEG2RAD(value);
        Gimbal.PitchImu.AngleTick = HAL_GetTick();
    }
    else if (id == BOARD_COMM_SHOOTER_IMU_RATE_CANID)
    {
        Gimbal.PitchImu.RateRad = DEG2RAD(value);
        Gimbal.PitchImu.RateTick = HAL_GetTick();
    }
}

int Gimbal_ReadPitchImu(PitchImuFeedback_t *feedback)
{
    uint32_t now;
    uint32_t interruptMask = __get_PRIMASK();
    /* CAN 中断优先级高于 FreeRTOS BASEPRI，短快照需屏蔽全部中断。 */
    __disable_irq();
    *feedback = Gimbal.PitchImu;
    now = HAL_GetTick();
    __set_PRIMASK(interruptMask);
    return feedback->AngleTick != 0U && feedback->RateTick != 0U &&
           (uint32_t)(now - feedback->AngleTick) <= PITCH_IMU_TIMEOUT_MS &&
           (uint32_t)(now - feedback->RateTick) <= PITCH_IMU_TIMEOUT_MS;
}

static void Pitch_PID_Init(PitchAxis_t *axis,
                           const PID_InitStruct_t *position,
                           const PID_InitStruct_t *speed)
{
    PID_InitStruct_t p = *position;
    PID_Init(&axis->PositionPID, &p);
    p = *speed;
    PID_Init(&axis->SpeedPID, &p);
}

static void Gimbal_Pitch_Init(void)
{
    PID_InitStruct_t pos = {0}, speed = {0};
    DM4310_Init(&Gimbal.BigPitch.Motor,
                BIG_PITCH_DM4310_RX_ID, BIG_PITCH_DM4310_TX_ID,
                DM4310_MIT_KP, DM4310_MIT_KD);
    DM4310_Init(&Gimbal.SmallPitch.Motor,
                SMALL_PITCH_DM4310_RX_ID, SMALL_PITCH_DM4310_TX_ID,
                DM4310_MIT_KP, DM4310_MIT_KD);

    pos.DeltaTime = speed.DeltaTime = 0.002f;
    pos.DifferentialFreqDiv = speed.DifferentialFreqDiv = 1;
    speed.IntegralBand = FLOAT_MAX_VAL;

    pos.kP = BIG_PITCH_POS_KP;
    pos.kI = BIG_PITCH_POS_KI;
    pos.kD = BIG_PITCH_POS_KD;
    pos.CircleResolution = BIG_PITCH_POS_CIRCLE_RESOLUTION;
    pos.MaxError = BIG_PITCH_POS_MAX_ERROR;
    pos.MaxOutput = BIG_PITCH_POS_MAX_OUT;
    pos.I_Max = BIG_PITCH_POS_I_MAX;
    pos.DeadBand = BIG_PITCH_POS_DEAD_BAND;
    pos.IntegralBand = BIG_PITCH_POS_INTEGRAL_BAND;

    speed.kP = BIG_PITCH_SPEED_KP;
    speed.kI = BIG_PITCH_SPEED_KI;
    speed.kD = BIG_PITCH_SPEED_KD;
    speed.MaxError = BIG_PITCH_SPEED_MAX_ERROR;
    speed.MaxOutput = BIG_PITCH_SPEED_MAX_OUT;
    speed.I_Max = BIG_PITCH_SPEED_I_MAX;
    speed.DeadBand = BIG_PITCH_SPEED_DEAD_BAND;
    Pitch_PID_Init(&Gimbal.BigPitch, &pos, &speed);

    pos.kP = SMALL_PITCH_POS_KP;
    pos.kI = SMALL_PITCH_POS_KI;
    pos.kD = SMALL_PITCH_POS_KD;
    pos.CircleResolution = SMALL_PITCH_POS_CIRCLE_RESOLUTION;
    pos.MaxError = SMALL_PITCH_POS_MAX_ERROR;
    pos.MaxOutput = SMALL_PITCH_POS_MAX_OUT;
    pos.I_Max = SMALL_PITCH_POS_I_MAX;
    pos.DeadBand = SMALL_PITCH_POS_DEAD_BAND;
    pos.IntegralBand = SMALL_PITCH_POS_INTEGRAL_BAND;

    speed.kP = SMALL_PITCH_SPEED_KP;
    speed.kI = SMALL_PITCH_SPEED_KI;
    speed.kD = SMALL_PITCH_SPEED_KD;
    speed.MaxError = SMALL_PITCH_SPEED_MAX_ERROR;
    speed.MaxOutput = SMALL_PITCH_SPEED_MAX_OUT;
    speed.I_Max = SMALL_PITCH_SPEED_I_MAX;
    speed.DeadBand = SMALL_PITCH_SPEED_DEAD_BAND;
    Pitch_PID_Init(&Gimbal.SmallPitch, &pos, &speed);
}

void Gimbal_Pitch_Clear(PitchAxis_t *axis)
{
    PID_Clear(&axis->PositionPID);
    PID_Clear(&axis->SpeedPID);
    axis->FinalOutput = 0.0f;
    axis->Motor.MIT_Data.TorqueFF = 0.0f;
}

static void Gimbal_Pitch_Calc(PitchAxis_t *axis, float angle, float rate,
                              float target, float gravity, float direction)
{
    if (!Gimbal_PitchMotorOnline(&axis->Motor) || !isfinite(angle) ||
        !isfinite(rate) || !isfinite(target) || !isfinite(gravity))
    {
        Gimbal_Pitch_Clear(axis);
        return;
    }
    PID_AngleCalc(&axis->PositionPID, angle, target);
    PID_Calc(&axis->SpeedPID, rate, axis->PositionPID.Output);
    axis->FinalOutput = ConstrainF(axis->SpeedPID.Output + gravity,
                                   DM4310_MIT_MAX_OUTPUT, -DM4310_MIT_MAX_OUTPUT);
    axis->Motor.MIT_Data.kp = axis->Motor.MIT_Data.kd = 0.0f;
    axis->Motor.MIT_Data.TargetPos = axis->Motor.MIT_Data.TargetVel = 0.0f;
    axis->Motor.MIT_Data.TorqueFF = axis->FinalOutput * direction;
}

static void Gimbal_Pitch_Update(void)
{
    PitchImuFeedback_t imu;
    float bigAngle = Gimbal.BigPitch.Motor.MIT_Data.RealPosRad * BIG_PITCH_DM4310_DIR;
    float bigRate = Gimbal.BigPitch.Motor.MIT_Data.RealVelRad * BIG_PITCH_DM4310_DIR;
    float smallAngle = Gimbal.SmallPitch.Motor.MIT_Data.RealPosRad * SMALL_PITCH_DM4310_DIR;
    float smallRate = Gimbal.SmallPitch.Motor.MIT_Data.RealVelRad * SMALL_PITCH_DM4310_DIR;
    /* ControllerTask 10 ms 内发布完整目标，2 ms 控制周期只读快照。 */
    int state, bigReady, smallReady;
    float bigTarget, smallTarget;
    taskENTER_CRITICAL();
    state = Controller.RobotState;
    bigReady = Controller.BigPitchReady;
    smallReady = Controller.SmallPitchReady;
    bigTarget = Controller.View.BigPitch;
    smallTarget = Controller.View.SmallPitch;
    taskEXIT_CRITICAL();

    if (bigReady && (state == ROBOT_STATE_A || state == ROBOT_STATE_B))
        Gimbal_Pitch_Calc(&Gimbal.BigPitch, bigAngle, bigRate, bigTarget,
            BIG_PITCH_GRAVITY_GAIN_NM * cosf(bigAngle - BIG_PITCH_GRAVITY_OFFSET_RAD),
            BIG_PITCH_DM4310_DIR);
    else
        Gimbal_Pitch_Clear(&Gimbal.BigPitch);

    if (smallReady && state == ROBOT_STATE_A &&
        Gimbal_PitchMotorOnline(&Gimbal.BigPitch.Motor))
        Gimbal_Pitch_Calc(&Gimbal.SmallPitch, smallAngle, smallRate,
                          smallTarget, 0.0f, SMALL_PITCH_DM4310_DIR);
    else if (smallReady && state == ROBOT_STATE_B && Gimbal_ReadPitchImu(&imu))
        Gimbal_Pitch_Calc(&Gimbal.SmallPitch, imu.AngleRad, imu.RateRad,
                          smallTarget, 0.0f, SMALL_PITCH_DM4310_DIR);
    else
        Gimbal_Pitch_Clear(&Gimbal.SmallPitch);

    /* A 要求两轴一起运动；任何一个电机反馈失效，两轴均给零力矩。 */
    if (state == ROBOT_STATE_A &&
        (!Gimbal_PitchMotorOnline(&Gimbal.BigPitch.Motor) ||
         !Gimbal_PitchMotorOnline(&Gimbal.SmallPitch.Motor)))
    {
        Gimbal_Pitch_Clear(&Gimbal.BigPitch);
        Gimbal_Pitch_Clear(&Gimbal.SmallPitch);
    }
}

void Gimbal_Motor_Output(void)
{
    ChassisBoard_SendYawOutput(Gimbal.Yaw.Motor.Current.Set);
    DM4310_MitOutput(&Gimbal.BigPitch.Motor);
    DM4310_MitOutput(&Gimbal.SmallPitch.Motor);
}

void Gimbal_Disable(void)
{
    Gimbal_Pitch_Clear(&Gimbal.BigPitch);
    Gimbal_Pitch_Clear(&Gimbal.SmallPitch);
    DM4310_Disable(&Gimbal.BigPitch.Motor);
    DM4310_Disable(&Gimbal.SmallPitch.Motor);
    Gimbal.Yaw.Motor.Current.Set = 0;
    ChassisBoard_SendYawOutput(0);
    PID_Clear(&Gimbal.Yaw.PositionPID);
    PID_Clear(&Gimbal.Yaw.SpeedPID);
}

void GimbalTask(void const *argument)
{
    uint32_t previousWakeTime;
    int lastState = ROBOT_STATE_DISABLE;
    int lastEnabled = 0;
    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = 0.002f;
    Gimbal_Pitch_Init();
    GM6020_Init(&Gimbal.Yaw.Motor, 0); /* yaw 在底盘板，保留反馈对象。 */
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


    LPF_1stOrderIIR_Init(&YawSpeedFilter, 0.002f, 50.0f);
    osDelay(1000);
    previousWakeTime = osKernelSysTick();
    while (1)
    {
        int state, enabled;
        osDelayUntil(&previousWakeTime, GIMBAL_TASK_UPDATE_TICK);
        state = Controller.RobotState;
        enabled = Controller.isMaster;
        if (state != lastState || enabled != lastEnabled)
        {
            Gimbal_Pitch_Clear(&Gimbal.BigPitch);
            Gimbal_Pitch_Clear(&Gimbal.SmallPitch);
            PID_Clear(&Gimbal.Yaw.PositionPID);
            PID_Clear(&Gimbal.Yaw.SpeedPID);
            Gimbal.Yaw.LastViewYaw = Controller.View.Yaw;
            lastState = state;
            lastEnabled = enabled;
        }
        if (!enabled || state == ROBOT_STATE_DISABLE)
        {
            Gimbal_Disable();
            continue;
        }
        Gimbal_Pitch_Update();
        switch (Controller.GimbalCtrlMode.YawCtrlMode)
        {
        case ANGLE_CONTROL:
            Gimbal_Yaw_AngleCtrl();
            break;
        case SPEED_CONTROL:
            Gimbal_Yaw_SpeedCtrl();
            break;
        default: /* 旧 FORCE_CONTROL 依赖已停用的 GM6020 辨识参数。 */
            Gimbal.Yaw.Motor.Current.Set = 0;
            PID_Clear(&Gimbal.Yaw.PositionPID);
            PID_Clear(&Gimbal.Yaw.SpeedPID);
            break;
        }
        Gimbal_Motor_Output();
    }
}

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

