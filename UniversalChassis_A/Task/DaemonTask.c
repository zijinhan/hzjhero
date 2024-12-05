/**
 * @attention   采用GB2312字符集编码
 * @brief       守护进程任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     以较低频率监控机器人运行状态
 *              出现意料之外的情况时重启机器人
 *              实时更新上下板的ErrorFlag
 */

#include "header.h"

void DaemonTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, 100);

        uint32_t NowTick = HAL_GetTick();
        
        GimbalBoard_SendError();   //将底盘错误标志同步到云台

        //遥控器掉线超过1秒 且未处于电脑控制模式或图传链路也掉线时 重启程序
//        if (NowTick - RC_DBUS.LastOnlineTick > 1000)
//            if (RC_DBUS.Pad.S2 != RC_DBUS_S2_COMPUTER_CTRL || NowTick - RC_VTM.LastOnlineTick > 100)
//                HAL_NVIC_SystemReset();

//        if (RC_DBUS.Pad.CH0 < 364 || RC_DBUS.Pad.CH0 > 1684 || RC_DBUS.Pad.CH1 < 364 || RC_DBUS.Pad.CH1 > 1684)
//            HAL_NVIC_SystemReset();

        //云台掉线超过0.5秒重启程序
//        if (NowTick - Gimbal.LastOnlineTick > 500)
//            HAL_NVIC_SystemReset();
    }
}
