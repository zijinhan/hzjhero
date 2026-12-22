/**
 * @attention   采用UTF-8字符集编码
 * @brief       机器人遥控任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     采用统一的更新频率 统一了不同接收机的不同回传频率
 *              实现了整车使能和失能的归一化
 *              实现了不同控制模式的输出量的统一
 *              实现了控制量单位的统一
 */

#include "header.h"
#include "task.h"

#define CONTROLLER_TASK_UPDATE_TICK 10

Controller_t Controller = {0};
Key_t tempAimon;
Key_t isComputerMode;

static uint32_t LastSbusFrameSequence = 0;

uint8_t Controller_IsNormalControlEnabled(void)
{
    return (uint8_t)(Controller.isMaster == SET);
}

void Controller_Pad_DBUS(void);
void Controller_Pad_SBUS(void);
void Controller_Pad_VTM(void);
void Controller_MouseKeyboard(void);
void ChangeControllerComputerDataSource(void);


/* 保留原接收机优先级和拨杆定义：原 PAD=A，原 COMPUTER=B。 */
static int Controller_ReadPitchState(uint32_t now)
{
    int mode = ROBOT_STATE_DISABLE;
    int stick = 1024;
    if (RC_DBUS.LastOnlineTick != 0U && now - RC_DBUS.LastOnlineTick < 100U)
    {
        if (RC_DBUS.Pad.S2 == RC_DBUS_S2_PAD_CTRL) mode = ROBOT_STATE_A;
        if (RC_DBUS.Pad.S2 == RC_DBUS_S2_COMPUTER_CTRL) mode = ROBOT_STATE_B;
        stick = RC_DBUS.Pad.CH3;
    }
    else if (RC_SBUS.LastOnlineTick != 0U && now - RC_SBUS.LastOnlineTick < 100U)
    {
        if (RC_SBUS.Pad.SC == RC_SBUS_ET08A_SC_PAD_CTRL) mode = ROBOT_STATE_A;
        if (RC_SBUS.Pad.SC == RC_SBUS_ET08A_SC_COMPUTER_CTRL) mode = ROBOT_STATE_B;
        stick = RC_SBUS.Pad.CH1;
    }
    else if (RC_VTM.LastOnlineTick != 0U && now - RC_VTM.LastOnlineTick < 100U)
    {
        if (RC_VTM.Pad.Switch == RC_VTM_Switch_PAD_CTRL) mode = ROBOT_STATE_A;
        if (RC_VTM.Pad.Switch == RC_VTM_Switch_COMPUTER_CTRL) mode = ROBOT_STATE_B;
        stick = RC_VTM.Pad.CH2;
    }
    stick -= 1024;
    Controller.PitchStick = abs(stick) <= 20 ? 0.0f :
        ConstrainF(stick / 660.0f, 1.0f, -1.0f);
    return mode;
}

/* 只由 ControllerTask 写目标；控制任务按 2 ms 周期读取。 */
static void Controller_UpdatePitchTargets(void)
{
    static int lastState = ROBOT_STATE_DISABLE;
#if !DEBUG_STATE_B_MANUAL_CTRL
    static int nucActive = 0;
#endif
    PitchImuFeedback_t imu;
    int state = Controller.isMaster ? Controller.RobotState : ROBOT_STATE_DISABLE;
    int bigOnline = Gimbal_PitchMotorOnline(&Gimbal.BigPitch.Motor);
    int smallOnline = Gimbal_PitchMotorOnline(&Gimbal.SmallPitch.Motor);
    int imuOnline = Gimbal_ReadPitchImu(&imu);
    float big = Gimbal.BigPitch.Motor.MIT_Data.RealPosRad * BIG_PITCH_DM4310_DIR;
    float small = Gimbal.SmallPitch.Motor.MIT_Data.RealPosRad * SMALL_PITCH_DM4310_DIR;

    if (state != lastState)
    {
        if (state == ROBOT_STATE_DISABLE && bigOnline)
        {
            Controller.BigPitchDisableHold = big;
            Controller.BigPitchDisableHoldValid = 1;
        }
        Controller.BigPitchReady = Controller.SmallPitchReady = 0;
        Controller.StateAPitchInitDone = 0;
        Controller.StateAPitchStableMs = 0U;
        Controller.PitchDelta = 0.0f;
#if !DEBUG_STATE_B_MANUAL_CTRL
        nucActive = 0;
#endif
        lastState = state;
    }
    if (state == ROBOT_STATE_DISABLE)
    {
        if (!Controller.BigPitchDisableHoldValid && bigOnline)
        {
            Controller.BigPitchDisableHold = big;
            Controller.BigPitchDisableHoldValid = 1;
        }
        Controller.BigPitchReady = Controller.SmallPitchReady = 0;
        return;
    }
    if (state == ROBOT_STATE_A)
    {
        float bigHome, smallHome;
        if (!bigOnline || !smallOnline || BIG_PITCH_STATE_A_INIT_ENCODER < 0 ||
            SMALL_PITCH_STATE_A_INIT_ENCODER < 0)
        {
            Controller.BigPitchReady = Controller.SmallPitchReady = 0;
            Controller.StateAPitchInitDone = 0;
            Controller.StateAPitchStableMs = 0U;
            return;
        }
        bigHome = uint_to_float(BIG_PITCH_STATE_A_INIT_ENCODER,
                                DM_P_MIN, DM_P_MAX, 16) * BIG_PITCH_DM4310_DIR;
        smallHome = uint_to_float(SMALL_PITCH_STATE_A_INIT_ENCODER,
                                  DM_P_MIN, DM_P_MAX, 16) * SMALL_PITCH_DM4310_DIR;
        if (!Controller.BigPitchReady || !Controller.SmallPitchReady)
        {
            Controller.PitchDelta = 0.0f;
            Controller.View.BigPitch = bigHome;
            Controller.View.SmallPitch = smallHome;
            Controller.BigPitchReady = Controller.SmallPitchReady = 1;
        }
        if (!Controller.StateAPitchInitDone)
        {
            if (fabsf(AngleDiffF(bigHome, big, 2.0f * PI)) <= STATE_A_PITCH_INIT_ANGLE_TOL_RAD &&
                fabsf(AngleDiffF(smallHome, small, 2.0f * PI)) <= STATE_A_PITCH_INIT_ANGLE_TOL_RAD &&
                fabsf(Gimbal.BigPitch.Motor.MIT_Data.RealVelRad) <= STATE_A_PITCH_INIT_SPEED_TOL_RAD &&
                fabsf(Gimbal.SmallPitch.Motor.MIT_Data.RealVelRad) <= STATE_A_PITCH_INIT_SPEED_TOL_RAD)
            {
                Controller.StateAPitchStableMs += CONTROLLER_TASK_UPDATE_TICK;
                if (Controller.StateAPitchStableMs >= STATE_A_PITCH_INIT_STABLE_MS)
                    Controller.StateAPitchInitDone = 1;
            }
            else
                Controller.StateAPitchStableMs = 0U;
            return;
        }
        Controller.PitchDelta += Controller.PitchStick * BIG_PITCH_MANUAL_SPEED_RAD *
                                  (CONTROLLER_TASK_UPDATE_TICK / 1000.0f);
        Controller.PitchDelta = AngleWrapF(Controller.PitchDelta, 2.0f * PI);
        Controller.View.BigPitch = bigHome + Controller.PitchDelta;
        Controller.View.SmallPitch = smallHome + Controller.PitchDelta;
        return;
    }

    /* B：大 pitch 保持进入失能瞬间的位置；小 pitch 使用外部 IMU。 */
    Controller.BigPitchReady = bigOnline;
    if (bigOnline)
    {
        if (!Controller.BigPitchDisableHoldValid)
        {
            Controller.BigPitchDisableHold = big;
            Controller.BigPitchDisableHoldValid = 1;
        }
        Controller.View.BigPitch = Controller.BigPitchDisableHold;
    }
    if (!smallOnline || !imuOnline)
    {
        Controller.SmallPitchReady = 0;
#if !DEBUG_STATE_B_MANUAL_CTRL
        nucActive = 0;
#endif
        return;
    }
    if (!Controller.SmallPitchReady)
    {
        Controller.SmallPitchCenter = imu.AngleRad;
        Controller.View.SmallPitch = imu.AngleRad;
        Controller.SmallPitchReady = 1;
    }
#if DEBUG_STATE_B_MANUAL_CTRL
    Controller.View.SmallPitch = Controller.SmallPitchCenter +
        Controller.PitchStick * SMALL_PITCH_MANUAL_RANGE_RAD;
#else
    {
        uint32_t now = HAL_GetTick();
        int useNuc = Controller.GimbalCtrlMode.isUseNUC;
        int valid = NUC.NUC_State == NUC_STATE_RUNNING && NUC.LastOnlineTick != 0U &&
                    now - NUC.LastOnlineTick < 100U && isfinite(NUC.PitchDataRecieve);
        if (useNuc)
        {
#if PITCH_NUC_INPUT_UNIT == 1 || PITCH_NUC_INPUT_UNIT == 2
            if (valid && (NUC.Pitch_ControlMode == ANGLE_CONTROL || NUC.Pitch_ControlMode == SPEED_CONTROL))
            {
                float command = NUC.PitchDataRecieve;
#if PITCH_NUC_INPUT_UNIT == 1
                command = DEG2RAD(command);
#endif
                if (NUC.Pitch_ControlMode == ANGLE_CONTROL)
                    Controller.View.SmallPitch = command;
                else
                    Controller.View.SmallPitch += command * (CONTROLLER_TASK_UPDATE_TICK / 1000.0f);
                nucActive = 1;
            }
            else
#endif
            {
                Controller.View.SmallPitch = imu.AngleRad;
                nucActive = 0;
            }
        }
        else
        {
            if (nucActive)
                Controller.View.SmallPitch = imu.AngleRad;
            nucActive = 0;
            if (!Controller.isGimbalLockOn)
                Controller.View.SmallPitch += DEG2RAD(-Mouse.Y * PITCH_SENSITY_MOUSE);
        }
    }
#endif
}

void ControllerTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Mouse_Init();
    Keyboard_Init();

    if (huart3.Init.StopBits == UART_STOPBITS_1)
    {
      RC_DBUS_Init();
    }
    else if (huart3.Init.StopBits == UART_STOPBITS_2)
    {
      RC_SBUS_Init();
    } 

    RC_VTM_Init();

    Controller.isEnable = RESET;
    Controller.isMaster = RESET;
    //Shooting.DeployModeOn = RESET;
    Shooting.Sight.SightYawOn = RESET;
    Shooting.Sight.SightPitchOn = RESET;
    Controller.FrictionOn = RESET;
    Controller.ShootingOn = RESET;
    Controller.LastShootingOn = RESET;
    Controller.AimingOn = RESET;
    Controller.VisionMode = VISION_MODE_ARMOR;
    // Controller.AimingInvRotateEnable = SET;
    Controller.isBossMode = RESET;
    Controller.Move.FB.Set = 0;
    Controller.Move.LR.Set = 0;
    Controller.Move.FB.Real = 0;
    Controller.Move.LR.Real = 0;
    Controller.View.Pitch = 0;
    Controller.View.Yaw = 0;
    Controller.View.YawVisionOffset = 0;
    Controller.View.PitchVisionOffset = 0;
    Controller.ComputerDataSource = RC_COMPUTERDATA_FROM_VTM;
    Controller.View.YawVisionOffset_LittlePowerRune = 0.969999552;
    Controller.View.PitchVisionOffset_LittlePowerRune = 1.51999843 - 0.00499986345;
    Controller.GimbalCtrlMode.isUseNUC = RESET;
    Controller.GimbalCtrlMode.YawCtrlMode = ANGLE_CONTROL;
    Controller.GimbalCtrlMode.PitchCtrlMode = ANGLE_CONTROL;

    Key_Init(&Controller.PadS1.Up, 0);
    Key_Init(&Controller.PadS1.Down, 0);
    Key_Init(&tempAimon, 10);
    Key_Init(&isComputerMode, 10);

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CONTROLLER_TASK_UPDATE_TICK);

        uint32_t NowTick = HAL_GetTick();

        Controller.RobotState = Controller_ReadPitchState(NowTick);
        Controller.isEnable = Controller.RobotState != ROBOT_STATE_DISABLE;

        if ((Controller.isEnable) && (!Daemon.ErrorFlag))
            Controller.isMaster = SET;
        else
            Controller.isMaster = RESET;

        if (LastSbusFrameSequence != RC_SBUS_FrameSequence)
        {
            LastSbusFrameSequence = RC_SBUS_FrameSequence;
            ChassisBoard_SendSBUS();
        }

        if (!Controller.isMaster)
        {
            Controller.Move.FB.Set = 0.0f;
            Controller.Move.LR.Set = 0.0f;
            Controller.FrictionOn = RESET;
            Controller.ShootingOn = RESET;
            Controller.AimingOn = RESET;
            taskENTER_CRITICAL();
            Controller_UpdatePitchTargets();
            taskEXIT_CRITICAL();
            continue;
        }

        Controller.GimbalCtrlMode.isUseNUC = Controller.RobotState == ROBOT_STATE_B &&
            !DEBUG_STATE_B_MANUAL_CTRL && (Controller.AimingOn ||
            (isComputerMode.Value && Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_PC));
        Controller.GimbalCtrlMode.YawCtrlMode = ANGLE_CONTROL;
        Controller.GimbalCtrlMode.PitchCtrlMode = ANGLE_CONTROL;
        if (!Controller.GimbalCtrlMode.isUseNUC)
        {
            Controller.GimbalCtrlMode.YawCtrlMode = ANGLE_CONTROL;
            Controller.GimbalCtrlMode.PitchCtrlMode = ANGLE_CONTROL;
        }
        else
        {
            if (NUC.NUC_State == NUC_STATE_RUNNING && (uint32_t)(NowTick - NUC.LastOnlineTick) < 100U && NUC.LastOnlineTick != 0U)
            {
                Controller.GimbalCtrlMode.YawCtrlMode = NUC.Yaw_ControlMode;
                Controller.GimbalCtrlMode.PitchCtrlMode = NUC.Pitch_ControlMode;
            }
        }
        
        if (NowTick - RC_DBUS.LastOnlineTick < 100) // 如果DBUS在线 采用DBUS控制
        {
            switch (RC_DBUS.Pad.S2)
            {
            case RC_DBUS_S2_PAD_CTRL: // 上
                Controller_Pad_DBUS();
                break;
            case RC_DBUS_S2_COMPUTER_CTRL: // 中
#if DEBUG_STATE_B_MANUAL_CTRL
                Controller_Pad_DBUS();
#else
                Controller_MouseKeyboard();
#endif
                break;
            case RC_DBUS_S2_DISABLE_CTRL: // 下
            default:
                isComputerMode.Value = 0;
                Controller.Move.FB.Set = 0;
                Controller.Move.LR.Set = 0;
                Controller.View.Pitch = 0;
                Controller.View.Yaw = Inertial.Yaw;
                Controller.FrictionOn = RESET;
                Controller.ShootingOn = RESET;
                Controller.AimingOn = RESET;
                Controller.isBossMode = RESET;
                break;
            }
        }
        else if (NowTick - RC_SBUS.LastOnlineTick < 100)    // 如果SBUS在线 采用SBUS控制
        {
            switch (RC_SBUS.Pad.SC)
            {
            case RC_SBUS_ET08A_SC_PAD_CTRL:
                Controller_Pad_SBUS();
                break;
            case RC_SBUS_ET08A_SC_COMPUTER_CTRL:
#if DEBUG_STATE_B_MANUAL_CTRL
                Controller_Pad_SBUS();
#else
                Controller_MouseKeyboard();
#endif
                break;
            case RC_SBUS_ET08A_SC_DISABLE_CTRL:
            default:
                isComputerMode.Value = 0;
                Controller.Move.FB.Set = 0;
                Controller.Move.LR.Set = 0;
                Controller.View.Pitch = 0;
                Controller.View.Yaw = Inertial.Yaw;
                Controller.FrictionOn = RESET;
                Controller.ShootingOn = RESET;
                Controller.AimingOn = RESET;
                Controller.isBossMode = RESET;
                break;
            }
        }
        else // 如果DUBS\SBUS掉线 VTM在线 采用VTM控制
        {
            switch (RC_VTM.Pad.Switch)
            {
            case RC_VTM_Switch_PAD_CTRL: // 左
                Controller_Pad_VTM();
                break;
            case RC_VTM_Switch_COMPUTER_CTRL: // 右
#if DEBUG_STATE_B_MANUAL_CTRL
                Controller_Pad_VTM();
#else
                Controller_MouseKeyboard();
#endif
                break;
            case RC_VTM_Switch_DISABLE_CTRL: // 中
            default:
                isComputerMode.Value = 0;
                Controller.Move.FB.Set = 0;
                Controller.Move.LR.Set = 0;
                Controller.View.Pitch = 0;
                Controller.View.Yaw = Inertial.Yaw;
                Controller.FrictionOn = RESET;
                Controller.ShootingOn = RESET;
                Controller.AimingOn = RESET;
                Controller.isBossMode = RESET;
                break;
            }
        }

        taskENTER_CRITICAL();
        Controller_UpdatePitchTargets();
        taskEXIT_CRITICAL();

        if (Key_Update(&isComputerMode) == KEY_LONG_PRESS)
            ChangeControllerComputerDataSource();
    }
}

void Controller_Pad_DBUS(void)
{
    isComputerMode.Value = 0;

    Controller.Move.FB.Set = (RC_DBUS.Pad.CH1 - 1024) / 660.f * CHASSIS_SPEED; // m/s
    Controller.Move.LR.Set = -(RC_DBUS.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    if (!Controller.AimingOn)
    {
        if (abs(RC_DBUS.Pad.CH2 - 1024) > 4)
        {
            Controller.View.Yaw += -(RC_DBUS.Pad.CH2 - 1024) / 660.f * YAW_SENSITY_PAD * (CONTROLLER_TASK_UPDATE_TICK / 1000.f);
        }
        // Controller.View.Pitch = 20.f;
    }

    Controller.AimingOn = ((int)RC_DBUS.Pad.CH4 - 1024) < -500;

    Controller.PadS1.Up.Value = RC_DBUS.Pad.S1 == 1;
    if (Key_Update(&Controller.PadS1.Up) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    Controller.PadS1.Down.Value = RC_DBUS.Pad.S1 == 2;
    if (Key_Update(&Controller.PadS1.Down) == KEY_PRESSED && Controller.FrictionOn == SET)
        Controller.ShootingOn = SET;
    else
        Controller.ShootingOn = RESET;
}

void Controller_Pad_SBUS(void)
{
    isComputerMode.Value = 0;

    Controller.Move.FB.Set = (RC_SBUS.Pad.CH2 - 1024) / 660.f * CHASSIS_SPEED; // m/s
    Controller.Move.LR.Set = -(RC_SBUS.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    if (!Controller.AimingOn)
    {
        // if (abs(RC_SBUS.Pad.CH2 - 1024) > 4)
        // {
            Controller.View.Yaw += -(RC_SBUS.Pad.CH3 - 1024) / 660.f * YAW_SENSITY_PAD * (CONTROLLER_TASK_UPDATE_TICK / 1000.f);
        // }
        // Controller.View.Pitch = 20.f;
    }

    if (RC_SBUS.Pad.SD == 1)
        Controller.AimingOn = SET;
    else
        Controller.AimingOn = RESET;
    
    Controller.PadS1.Up.Value = RC_SBUS.Pad.SB == 1;
    if (Key_Update(&Controller.PadS1.Up) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    Controller.PadS1.Down.Value = RC_SBUS.Pad.SB == 3;
    if (Key_Update(&Controller.PadS1.Down) == KEY_PRESSED && Controller.FrictionOn == SET)
        Controller.ShootingOn = SET;
    else
        Controller.ShootingOn = RESET;
}

//float tempitch = 18.65;
void Controller_Pad_VTM(void)
{
    isComputerMode.Value = 0;

    Controller.Move.FB.Set = (RC_VTM.Pad.CH1 - 1024) / 660.f * CHASSIS_SPEED; // m/s
    Controller.Move.LR.Set = -(RC_VTM.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    if (!Controller.AimingOn)
    {
        Controller.View.Yaw += -(RC_VTM.Pad.CH3 - 1024) / 660.f * YAW_SENSITY_PAD * (CONTROLLER_TASK_UPDATE_TICK / 1000.f);
        // Controller.View.Pitch = 20.f;
    }

    tempAimon.Value = RC_VTM.Pad.S2 == 1;
    if (Key_Update(&tempAimon) == KEY_LONG_PRESS)
        Controller.AimingOn = !Controller.AimingOn;

    Controller.PadS1.Up.Value = RC_VTM.Pad.S1 == 1;
    if (Key_Update(&Controller.PadS1.Up) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    Controller.PadS1.Down.Value = RC_VTM.Pad.Trigger == 1;
    if (Key_Update(&Controller.PadS1.Down) == KEY_PRESSED && Controller.FrictionOn == SET)
        Controller.ShootingOn = SET;
    else
        Controller.ShootingOn = RESET;
}

void Controller_MouseKeyboard(void)
{
    isComputerMode.Value = 1;

    // 鼠标链路，现在的上位机的链路逻辑是，如果没开启自瞄或者没有识别到目标，就在ControlTask里做云台控制，否则在VisionTask里控制云台
    if (Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_VTM)
    {
        if (!Controller.isGimbalLockOn)
        {
            if (!Controller.AimingOn)
            {
                Controller.View.Yaw += -Mouse.X * YAW_SENSITY_MOUSE;
                Controller.View.YawVisionOffset = 0;
                Controller.View.PitchVisionOffset = 0;
            }
        
        }
    }
    else if (Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_PC)
    {
        if (!Controller.AimingOn)
        {
            if (NUC.Yaw_ControlMode == ANGLE_CONTROL)
            {
                Controller.View.Yaw = Vision.NUC->YawDataRecieve;
            }
        }
    }

    float MoveFB = 0, MoveLR = 0;
    if (Key_Update(&Keyboard.W) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveFB += CHASSIS_SPEED * 0.5f;
    else
        MoveFB += CHASSIS_SPEED * 0.1f;
    if (Key_Update(&Keyboard.S) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveFB += -CHASSIS_SPEED * 0.5f;
    else
        MoveFB += -CHASSIS_SPEED * 0.1f;
    if (Key_Update(&Keyboard.A) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveLR += CHASSIS_SPEED * 0.5f;
    else
        MoveLR += CHASSIS_SPEED * 0.1f;
    if (Key_Update(&Keyboard.D) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveLR += -CHASSIS_SPEED * 0.5f;
    else
        MoveLR += -CHASSIS_SPEED * 0.1f;
    if (MoveFB != 0 && MoveLR != 0)
    {
        MoveFB /= SQRT2;
        MoveLR /= SQRT2;
    }
    if (Key_Update(&Keyboard.Shift) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
    {
        MoveFB *= 2;
        MoveLR *= 2;
    }
    Controller.Move.FB.Set = MoveFB;
    Controller.Move.LR.Set = MoveLR;

    // if (Key_Update(&Keyboard.Q) == keylo)
    // {
        
    // }
    
    if (Key_Update(&Mouse.R) == KEY_PRESSED)
    {
        // Shooting.Sight.PreSightYaw = Shooting.Sight.SightYawOn;
        // Shooting.Sight.SightYawOn = !Shooting.Sight.SightYawOn;
        if (!Controller.AimingOn)
        {
            Controller.View.YawVisionOffset = 0;
            Controller.View.PitchVisionOffset = 0;
            
        }
        Controller.AimingOn = SET;
        //Controller.AimingOn = !Controller.AimingOn;
    }
    else
    {
        Controller.AimingOn = RESET;
    }

    if (Key_Update(&Keyboard.F) == KEY_LONG_PRESS)
    {
        // Shooting.DeployModeOn = !Shooting.DeployModeOn;
        // // Shooting.Sight.PreSightPitch = Shooting.Sight.SightPitchOn;
        // Shooting.Sight.SightPitchOn = !Shooting.Sight.SightPitchOn;
    }

    if (Key_Update(&Keyboard.R) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    if (Key_Update(&Mouse.L) == KEY_PRESSED && Controller.FrictionOn == SET)
        Controller.ShootingOn = SET;
    else
        Controller.ShootingOn = RESET;

    if (Key_Update(&Keyboard.V) == KEY_LONG_PRESS)
    {
        if (Controller.VisionMode == VISION_MODE_ARMOR)
            Controller.VisionMode = VISION_MODE_POWER_RUNE_LITTLE;
        else if (Controller.VisionMode == VISION_MODE_POWER_RUNE_LITTLE)
            Controller.VisionMode = VISION_MODE_POWER_RUNE_BIG;
        else
            Controller.VisionMode = VISION_MODE_ARMOR;
    }

    if (Key_Update(&Keyboard.B) == KEY_LONG_PRESS)
        Controller.isBossMode = !Controller.isBossMode;

    if (Key_Update(&Keyboard.G) == KEY_LONG_PRESS)
        Controller.isGimbalLockOn = !Controller.isGimbalLockOn;

    if (Key_Update(&Keyboard.E) == KEY_LONG_PRESS)
        HAL_NVIC_SystemReset();
}

void ChangeControllerComputerDataSource(void)
{
    Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_PC
        ? (Controller.ComputerDataSource = RC_COMPUTERDATA_FROM_VTM)
        : (Controller.ComputerDataSource = RC_COMPUTERDATA_FROM_PC);

    RC_VTM.EnableKeyBoardCtrl = (Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_VTM) ? 1 : 0;
    NUC.EnableKeyBoardCtrl = (Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_PC) ? 1 : 0;
}
