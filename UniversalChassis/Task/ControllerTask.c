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

#define CONTROLLER_TASK_UPDATE_TICK 10

Controller_t Controller = {0};

uint8_t Controller_IsNormalControlEnabled(void)
{
    return (uint8_t)((Controller.isEnable == SET) &&
                     (Daemon.ErrorFlag == 0U));
}

void Controller_Pad_DBUS(void);
void Controller_Pad_SBUS(void);
void Controller_MouseKeyboard(void);
void Controller_Pad_VTM(void);
Key_t tempSpin;
Key_t isComputerMode;

void ChangeControllerComputerDataSource(void);
void ControllerTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Mouse_Init();
    Keyboard_Init();
    RC_DBUS_Init();
    RC_SBUS_Init();
    RC_VTM_Init();
    RC_Vision_Init();

    Controller.isEnable = RESET;
    Controller.isSpinMode = RESET;
    Controller.Move.FB.Set.Raw = 0;
    Controller.Move.LR.Set.Raw = 0;
    Controller.Move.FB.Set.Limited = 0;
    Controller.Move.LR.Set.Limited = 0;
    Controller.Move.FB.Real = 0;
    Controller.Move.LR.Real = 0;
    Controller.isRapid = RESET;
    Controller.isHurtFeedbackOn = SET;
    Key_Init(&isComputerMode, 10);
    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CONTROLLER_TASK_UPDATE_TICK);

        uint32_t NowTick = HAL_GetTick();

        if ( ( (NowTick - RC_DBUS.LastOnlineTick < 100 && (RC_DBUS.Pad.S2 == 1 || RC_DBUS.Pad.S2 == 2)) ||      // 当DBUS在线 并且S2拨杆不在中位
               (NowTick - RC_SBUS.LastOnlineTick < 100 && (RC_SBUS.Pad.SC == 1 || RC_SBUS.Pad.SC == 3)) ||      // 当SBUS在线 并且SC拨杆不在中位
               ((NowTick - RC_DBUS.LastOnlineTick >= 100 && NowTick - RC_SBUS.LastOnlineTick >= 100) &&         // DBUS和SBUS均掉线
                NowTick - RC_VTM.LastOnlineTick < 100 && (RC_VTM.Pad.Switch == 0 || RC_VTM.Pad.Switch == 2))    // VTM在线 并且Switchwitch不在中位
            ))
            Controller.isEnable = SET;
        else
            Controller.isEnable = RESET;


        if (NowTick - RC_DBUS.LastOnlineTick < 100) // DBUS在线 采用DBUS控制
        {
            switch (RC_DBUS.Pad.S2)
            {
            case RC_DBUS_S2_PAD_CTRL: // 上
                Controller_Pad_DBUS();
                break;
            case RC_DBUS_S2_COMPUTER_CTRL: // 中
                Controller_MouseKeyboard();
                break;
            case RC_DBUS_S2_DISABLE_CTRL: // 下
            default:
                isComputerMode.Value = 0;
                Controller.Move.FB.Set.Raw = 0;
                Controller.Move.LR.Set.Raw = 0;
                Controller.Move.FB.Set.Limited = 0;
                Controller.Move.LR.Set.Limited = 0;
                Controller.isSpinMode = RESET;
                break;
            }
        }
        else if (NowTick - RC_SBUS.LastOnlineTick < 100) // SBUS在线 使用SBUS控制
        {
            switch (RC_SBUS.Pad.SC)
            {
            case RC_SBUS_ET08A_SC_PAD_CTRL:
                Controller_Pad_SBUS();
                break;
            case RC_SBUS_ET08A_SC_COMPUTER_CTRL:
                Controller_MouseKeyboard();
                break;
            case RC_SBUS_ET08A_SC_DISABLE_CTRL:
            default:
                isComputerMode.Value = 0;
                Controller.Move.FB.Set.Raw = 0;
                Controller.Move.LR.Set.Raw = 0;
                Controller.Move.FB.Set.Limited = 0;
                Controller.Move.LR.Set.Limited = 0;
                Controller.isSpinMode = RESET;
                break;
            }
        }
        else // 如果DUBS、SBUS均掉线 VTM在线 采用VTM控制
        {
            switch (RC_VTM.Pad.Switch)
            {
            case RC_VTM_Switch_PAD_CTRL: // 左
                Controller_Pad_VTM();
                break;
            case RC_VTM_Switch_COMPUTER_CTRL: // 中
                Controller_MouseKeyboard();
                break;
            case RC_VTM_Switch_DISABLE_CTRL: // 右
            default:
                isComputerMode.Value = 0;
                Controller.Move.FB.Set.Raw = 0;
                Controller.Move.LR.Set.Raw = 0;
                Controller.Move.FB.Set.Limited = 0;
                Controller.Move.LR.Set.Limited = 0;
                Controller.isSpinMode = RESET;
                break;
            }
        }

        if (Key_Update(&isComputerMode) == KEY_LONG_PRESS)
            ChangeControllerComputerDataSource();

        Controller.Move.FB.Set.Limited = ConstrainF(Controller.Move.FB.Set.Raw, FusionINS.Robot.Speed.FB + CHASSIS_SLIDE_CONSTRAIN_INTERVAL, FusionINS.Robot.Speed.FB - CHASSIS_SLIDE_CONSTRAIN_INTERVAL);
        Controller.Move.LR.Set.Limited = ConstrainF(Controller.Move.LR.Set.Raw, FusionINS.Robot.Speed.LR + CHASSIS_SLIDE_CONSTRAIN_INTERVAL, FusionINS.Robot.Speed.LR - CHASSIS_SLIDE_CONSTRAIN_INTERVAL);
        // Controller.Move.FB.Set.Limited = Controller.Move.FB.Set.Raw;
        // Controller.Move.LR.Set.Limited = Controller.Move.LR.Set.Raw;
        RampF(Controller.Move.FB.Set.Limited, &Controller.Move.FB.Set.Ramped, CHASSIS_SPEED_RAMP * (CONTROLLER_TASK_UPDATE_TICK / 1000.f));
        RampF(Controller.Move.LR.Set.Limited, &Controller.Move.LR.Set.Ramped, CHASSIS_SPEED_RAMP * (CONTROLLER_TASK_UPDATE_TICK / 1000.f));
    }
}

void Controller_Pad_DBUS(void)
{
    isComputerMode.Value = 0;
    Controller.Move.FB.Set.Raw = (RC_DBUS.Pad.CH1 - 1024) / 660.f * CHASSIS_SPEED; // m/s
    Controller.Move.LR.Set.Raw = -(RC_DBUS.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    // Controller.isSpinMode = RC_DBUS.Pad.S1 == 2;
    Controller.isSpinMode = (RC_DBUS.Pad.CH4 - 1024) > 600 ? SET : RESET;
}

void Controller_Pad_SBUS(void)
{
    isComputerMode.Value = 0;
    Controller.Move.FB.Set.Raw = (RC_SBUS.Pad.CH2 - 1024) / 660.f * CHASSIS_SPEED; // m/s
    Controller.Move.LR.Set.Raw = -(RC_SBUS.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    if (RC_SBUS.Pad.SA == 1)
        Controller.isSpinMode = SET;
    else
        Controller.isSpinMode = RESET;
}

void Controller_Pad_VTM(void)
{
    isComputerMode.Value = 0;
    Controller.Move.FB.Set.Raw = (RC_VTM.Pad.CH1 - 1024) / 660.f * CHASSIS_SPEED; // m/s
    Controller.Move.LR.Set.Raw = -(RC_VTM.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    tempSpin.Value = RC_VTM.Pad.Stop == 1;
    if (Key_Update(&tempSpin) == KEY_LONG_PRESS)
    {
        Controller.isSpinMode = !Controller.isSpinMode;
    }
    // Controller.isSpinMode = (RC_VTM.Pad.CH4 - 1024) > 600 ? SET : RESET;
}

void Controller_MouseKeyboard(void)
{
    isComputerMode.Value = 1;
    float MoveFB = 0, MoveLR = 0;
    if (Key_Update(&Keyboard.W) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveFB += CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.W) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveFB += CHASSIS_SPEED * 0.25f;
    if (Key_Update(&Keyboard.S) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveFB += -CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.S) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveFB += -CHASSIS_SPEED * 0.25f;
    if (Key_Update(&Keyboard.A) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveLR += CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.A) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveLR += CHASSIS_SPEED * 0.25f;
    if (Key_Update(&Keyboard.D) == KEY_PRESSED && Key_Update(&Keyboard.C) != KEY_PRESSED)
        MoveLR += -CHASSIS_SPEED * 0.5f;
    else if (Key_Update(&Keyboard.D) == KEY_PRESSED && Key_Update(&Keyboard.C) == KEY_PRESSED)
        MoveLR += -CHASSIS_SPEED * 0.25f;

    if (MoveFB != 0 && MoveLR != 0)
    {
        MoveFB /= SQRT2;
        MoveLR /= SQRT2;
    }
    if (Key_Update(&Keyboard.Shift) == KEY_PRESSED && PowerControl.Cap->Rx.capEnergy > 0.3f * 255.0f && Key_Update(&Keyboard.C) != KEY_PRESSED)
    {
        Controller.isRapid = SET;
        MoveFB *= 2;
        MoveLR *= 2;
        Chassis.PowerLimitValue = Referee.RobotStatus.ChassisPowerLimit * 2; // 加速模式下底盘输出功率限制值为裁判系统输出功率限制值乘2
    }
    else
    {
        Controller.isRapid = RESET;
        Chassis.PowerLimitValue = Referee.RobotStatus.ChassisPowerLimit*0.8 - 5; // 普通模式下底盘输出功率限制值为裁判系统输出功率限制值减5。避免普通模式下电容电量流失并在关闭加速模式后进行电容充电，建议根据实际情况调整
    }
    
    Controller.Move.FB.Set.Raw = MoveFB;
    Controller.Move.LR.Set.Raw = MoveLR;

    KeyState_t CtrlState = Key_Update(&Keyboard.Ctrl);
    if (CtrlState == KEY_PRESSED)
        Controller.isSpinMode = SET;
    else if (CtrlState == KEY_LONG_PRESS)
        Controller.isSpinMode = RESET;
    
    if (Key_Update(&Keyboard.G) == KEY_LONG_PRESS)
        Controller.isGimbalLockOn = !Controller.isGimbalLockOn;

    // if (Key_Update(&Keyboard.E) == KEY_SHORT_PRESS)
    //     UiState.isInitialized = RESET;

    if (Key_Update(&Keyboard.Z) == KEY_LONG_PRESS)
        Controller.isHurtFeedbackOn = !Controller.isHurtFeedbackOn;
}

void ChangeControllerComputerDataSource(void)
{
    Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_PC
        ? (Controller.ComputerDataSource = RC_COMPUTERDATA_FROM_VTM)
        : (Controller.ComputerDataSource = RC_COMPUTERDATA_FROM_PC);

    RC_VTM.EnableKeyBoardCtrl = (Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_VTM) ? 1 : 0;
    RC_Vision.EnableKeyBoardCtrl = (Controller.ComputerDataSource == RC_COMPUTERDATA_FROM_PC) ? 1 : 0;
}
