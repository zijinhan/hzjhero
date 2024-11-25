/**
 * @attention   采用GB2312字符集编码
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

    Controller.isEnable = RESET;
    Controller.ErrorFlag = 0;
    Controller.isSpinMode = RESET;
    Controller.Move.FB = 0;
    Controller.Move.LR = 0;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, CONTROLLER_TASK_UPDATE_TICK);

        uint32_t NowTick = HAL_GetTick();

        if ((RC_DBUS.Pad.S2 == 1 || RC_DBUS.Pad.S2 == 2) && //S2拨杆不在中位
            (NowTick - RC_DBUS.LastOnlineTick < 100) &&     //DBUS在线
            !Controller.ErrorFlag)                          //底盘和云台均无错误标记
            Controller.isEnable = SET;
        else
            Controller.isEnable = RESET;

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
            Controller.Move.FB = 0;
            Controller.Move.LR = 0;
            Controller.isSpinMode = RESET;
            break;
        }
    }
}

void Controller_Pad(void)
{
    Controller.Move.FB = (RC_DBUS.Pad.CH1 - 1024) / 660.f * CHASSIS_SPEED;  // m/s
    Controller.Move.LR = -(RC_DBUS.Pad.CH0 - 1024) / 660.f * CHASSIS_SPEED;

    Controller.isSpinMode = (RC_DBUS.Pad.CH4 - 1024) > 600 ? SET : RESET;
}

void Controller_MouseKeyboard(void)
{

}
