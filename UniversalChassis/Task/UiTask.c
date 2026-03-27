#include "Header.h"

#include "ui.h"

UiState_t UiState = {0};

typedef enum
{
    NO_DETECTED = 0xB4,
    DETECTED_NO_LOCKED = 0xA8,
    DETECTED_AND_LOCKED = 0xB0
} VisonResult_t;

uint32_t PreviousWakeTime;

void UiInit(void)
{
    ui_init_g_Ungroup();
    osDelayUntil(&PreviousWakeTime, 200);
    ui_init_g_dynamic1();
    osDelayUntil(&PreviousWakeTime, 200);
    // ui_init_g_dynamic2();
    // osDelay(100);
    // ui_init_g_text1();
    // osDelayUntil(&PreviousWakeTime, 200);
    ui_init_g_text2();
    osDelay(100);
}

void UiStateUpdate(void)
{
    UiState.LastState.FrictionOn = UiState.State.FrictionOn;
    UiState.LastState.SpinMode = UiState.State.SpinMode;
    UiState.LastState.AimingOn = UiState.State.AimingOn;
    UiState.LastState.ShootingState = UiState.State.ShootingState;
    UiState.LastState.AimingLocked = UiState.State.AimingLocked;

    UiState.State.FrictionOn = Gimbal.FrictionOn;
    UiState.State.SpinMode = Controller.isSpinMode;
    UiState.State.AimingOn = Gimbal.AimingOn;
    UiState.State.ShootingState = ChassisShooting.State;
    UiState.State.AimingLocked = Gimbal.VisonResult;
    ui_g_dynamic1_friction_state->color = UiState.State.FrictionOn ? UI_COLOR_GREEN : UI_COLOR_WHITE;
    ui_g_dynamic1_spin_state->color = UiState.State.SpinMode ? UI_COLOR_GREEN : UI_COLOR_WHITE;
    ui_g_dynamic1_aiming_state->color = UiState.State.AimingOn ? UI_COLOR_GREEN : UI_COLOR_WHITE;
    ui_g_dynamic1_shooting_state->color = UiState.State.ShootingState == FEEDER_STATE_FATAL_ERROR ? UI_COLOR_PURPLISH_RED : UI_COLOR_GREEN;
    ui_g_dynamic1_lock_state->color = UiState.State.AimingLocked == NO_DETECTED ? UI_COLOR_WHITE : UiState.State.AimingLocked == DETECTED_NO_LOCKED ? UI_COLOR_ORANGE
                                                                                                                                                    : UI_COLOR_GREEN;
    UiState.IsStateChanged = (UiState.State.FrictionOn != UiState.LastState.FrictionOn) ||
                             (UiState.State.SpinMode != UiState.LastState.SpinMode) ||
                             (UiState.State.AimingOn != UiState.LastState.AimingOn) ||
                             (UiState.State.ShootingState != UiState.LastState.ShootingState) ||
                             (UiState.State.AimingLocked != UiState.LastState.AimingLocked);
    ui_g_dynamic2_yaw_float->number = (int)(Inertial.Yaw * 1000);
    ui_g_dynamic2_pitch_float->number = (int)(Inertial.Pitch * 1000);
    ui_g_dynamic2_roll_float->number = (int)(Inertial.Roll * 1000);
    ui_g_dynamic2_supercap_float->number = (int)(PowerControl.Cap->Rx.capEnergy * 1000);
}

void UiUpdateAll(void)
{
    // ui_update_g_Ungroup();
    osDelayUntil(&PreviousWakeTime, 200);
    ui_update_g_dynamic1();
    osDelayUntil(&PreviousWakeTime, 200);
    // ui_update_g_dynamic2();
    // osDelay(100);
    // ui_update_g_text1();
    // osDelay(100);
    ui_update_g_text2();
    osDelayUntil(&PreviousWakeTime, 200);
}

/// @brief 动态ui 状态发生变化才更新。防止出现意外，所有ui 5秒强制刷新一次。
/// @param argument
void UiTask(void const *argument)
{
    PreviousWakeTime = osKernelSysTick();

    ui_self_id = Referee.RobotStatus.RobotId;

    UiInit();
    // UiStateUpdate();
    // UiUpdateAll();

    uint32_t LastForceUpdateTick = HAL_GetTick();

    while (1)
    {
        uint32_t NowTick = HAL_GetTick();
        ui_self_id = Referee.RobotStatus.RobotId;

        osDelayUntil(&PreviousWakeTime, 200);
        UiUpdateAll();

        UiStateUpdate();
        //     if (UiState.IsStateChanged)
        //     {
        //         ui_update_g_dynamic1();
        //         osDelay(100);
        //     }

        //     UiState.IsForceUpdate = (NowTick - LastForceUpdateTick >= 5000);
        //     if (UiState.IsForceUpdate)
        //     {
        //         UiUpdateAll();
        //         LastForceUpdateTick = NowTick;
        //     }
        //     ui_update_g_dynamic2();
    }
}
