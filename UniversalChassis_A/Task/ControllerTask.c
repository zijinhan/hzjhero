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
Controller_t Controller = { 0 };

void Controller_Pad(void);
void Controller_MouseKeyboard(void);

void ControllerTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    Mouse_Init();
    Keyboard_Init();
    RC_DBUS_Init();
    RC_VTM_Init();
    RC_Vision_Init();

    Controller.isEnable = RESET;
    Daemon.ErrorFlag = 0;
    Controller.isSpinMode = RESET;
    Controller.Move.FB.Set.Raw = 0;
    Controller.Move.LR.Set.Raw = 0;
    Controller.Move.FB.Set.Limited = 0;
    Controller.Move.LR.Set.Limited = 0;
    Controller.Move.FB.Real = 0;
    Controller.Move.LR.Real = 0;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CONTROLLER_TASK_UPDATE_TICK);

        uint32_t NowTick = HAL_GetTick();

        if ((RC_DBUS.Pad.S2 == 1 || RC_DBUS.Pad.S2 == 2) && //S2拨杆不在中位
        (NowTick - RC_DBUS.LastOnlineTick < 100 || (RC_DBUS.Pad.S2 == RC_DBUS_S2_COMPUTER_CTRL && NowTick - RC_VTM.LastOnlineTick < 200)) &&    //DBUS或VTM在线
            !Daemon.ErrorFlag)                          //底盘和云台均无错误标记
            Controller.isEnable = SET;
        else
				{
            Controller.isEnable = RESET;
						
				}
        switch (RC_DBUS.Pad.S2)
        {
        case RC_DBUS_S2_PAD_CTRL:       //上
            Controller_Pad();
            break;
        case RC_DBUS_S2_COMPUTER_CTRL:  //下
            Controller_MouseKeyboard();
            break;
        case RC_DBUS_S2_DISABLE_CTRL:   //中
        default:
            Controller.Move.FB.Set.Raw = 0;
            Controller.Move.LR.Set.Raw = 0;
            Controller.Move.FB.Set.Limited = 0;
            Controller.Move.LR.Set.Limited = 0;
						Controller.FrictionOn = RESET;
            Controller.ShootingOn = RESET;
						Controller.AimingOn = RESET;
            Controller.isSpinMode = RESET;
            break;
        }

        Controller.Move.FB.Set.Limited = ConstrainF(Controller.Move.FB.Set.Raw, FusionINS.Robot.Speed.FB + CHASSIS_SLIDE_CONSTRAIN_INTERVAL, FusionINS.Robot.Speed.FB - CHASSIS_SLIDE_CONSTRAIN_INTERVAL);
        Controller.Move.LR.Set.Limited = ConstrainF(Controller.Move.LR.Set.Raw, FusionINS.Robot.Speed.LR + CHASSIS_SLIDE_CONSTRAIN_INTERVAL, FusionINS.Robot.Speed.LR - CHASSIS_SLIDE_CONSTRAIN_INTERVAL);
        // Controller.Move.FB.Set.Limited = Controller.Move.FB.Set.Raw;
        // Controller.Move.LR.Set.Limited = Controller.Move.LR.Set.Raw;
    }
}

void Controller_Pad(void)
{
    Controller.Move.FB.Set.Raw = (RC_DBUS.Pad.CH1 - 1024) / 660.f * CHASSIS_SPEED;  // m/s
    Controller.Move.LR.Set.Raw = -(RC_DBUS.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    Controller.isSpinMode = (RC_DBUS.Pad.CH4 - 1024) > 600 ? SET : RESET;
	  Controller.isSpinMode = ((int)RC_DBUS.Pad.CH4 - 1024) > 500;
    Controller.AimingOn = ((int)RC_DBUS.Pad.CH4 - 1024) < -500;

    Controller.PadS1.Up.Value = RC_DBUS.Pad.S1 == 1;
    if (Key_Update(&Controller.PadS1.Up) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    Controller.PadS1.Down.Value = RC_DBUS.Pad.S1 == 2;
		

    if (Key_Update(&Controller.PadS1.Down) == KEY_LONG_PRESS && Controller.FrictionOn == SET)
	     	{
				Controller.ShootingOn = SET;
                Controller.ShootingCount = 1;	
			}
    else
        Controller.ShootingOn = RESET;
}

void Controller_MouseKeyboard(void)
{
    float MoveFB = 0, MoveLR = 0;
    if (Key_Update(&Keyboard.W) == KEY_PRESSED)
        MoveFB += CHASSIS_SPEED * 0.5f;
    if (Key_Update(&Keyboard.S) == KEY_PRESSED)
        MoveFB += -CHASSIS_SPEED * 0.5f;
    if (Key_Update(&Keyboard.A) == KEY_PRESSED)
        MoveLR += CHASSIS_SPEED * 0.5f;
    if (Key_Update(&Keyboard.D) == KEY_PRESSED)
        MoveLR += -CHASSIS_SPEED * 0.5f;
    if (MoveFB != 0 && MoveLR != 0)
    {
        MoveFB /= SQRT2;
        MoveLR /= SQRT2;
    }
		
		if (Key_Update(&Keyboard.F) == KEY_LONG_PRESS)
        Controller.FrictionOn = !Controller.FrictionOn;

    if (Key_Update(&Mouse.L) == KEY_LONG_PRESS && Controller.FrictionOn == SET)
		{
            Controller.ShootingOn = SET;
            Controller.ShootingCount = 1;	
		}
    else
        Controller.ShootingOn = RESET;
		
    if (Key_Update(&Keyboard.Shift) == KEY_PRESSED)
    {
        MoveFB *= 2;
        MoveLR *= 2;
    }
    Controller.Move.FB.Set.Raw = MoveFB;
    Controller.Move.LR.Set.Raw = MoveLR;

    if (Key_Update(&Keyboard.G) == KEY_LONG_PRESS)
    {
        Controller.isSpinMode = !Controller.isSpinMode;
    }
    
    if (Key_Update(&Keyboard.E) == KEY_LONG_PRESS)
    UiState.isInitialized = RESET;
}
