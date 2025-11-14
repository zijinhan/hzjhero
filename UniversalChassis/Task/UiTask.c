#include "Header.h"

#include "ui.h"

#define UI_UPDATE_LOWFREQ 0
#define UI_UPDATE_HIGHFREQ 1

UiState_t UiState = { 0 };

const int UiUpdateOrder[] = {
    UI_UPDATE_LOWFREQ,
    UI_UPDATE_HIGHFREQ,
    UI_UPDATE_HIGHFREQ,
    UI_UPDATE_HIGHFREQ,
    UI_UPDATE_HIGHFREQ,
    UI_UPDATE_LOWFREQ,
    UI_UPDATE_HIGHFREQ,
    UI_UPDATE_HIGHFREQ,
    UI_UPDATE_HIGHFREQ,
    UI_UPDATE_HIGHFREQ,
};

void UiTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    float PrevRivalHP = 0;
    float PrevRivalID = -1;
    float Persent;

    ui_self_id = Referee.RobotStatus.RobotId;

    while (1)
    {
        uint32_t NowTick;

        osDelayUntil(&PreviousWakeTime, 100);

        ui_self_id = Referee.RobotStatus.RobotId;

        if (!UiState.isInitialized)
        {
            ui_init_Main_Static1();
            osDelayUntil(&PreviousWakeTime, 200);
            ui_init_Main_TextBox();
            osDelayUntil(&PreviousWakeTime, 200);
            ui_init_Main_TextFriction();
            osDelayUntil(&PreviousWakeTime, 200);
            ui_init_Main_TextSpin();
            osDelayUntil(&PreviousWakeTime, 100);
            ui_init_Main_HighFreq();
            osDelayUntil(&PreviousWakeTime, 100);
            ui_init_Main_LowFreq();
            osDelayUntil(&PreviousWakeTime, 100);

            UiState.isInitialized = 1;
        }

        float YawSin, YawCos;
        NowTick = HAL_GetTick();
        switch (UiUpdateOrder[UiState.UpdateCounter])
        {
        case UI_UPDATE_HIGHFREQ:
            arm_sin_cos_f32(-(Gimbal.MotorYaw.Position.Real - YAW_INIT_ENCODER) * 360.f / Gimbal.MotorYaw.EncoderResolution, &YawSin, &YawCos);

            ui_Main_HighFreq_ArmorFront->start_x = 1650 - 70 * YawSin;
            ui_Main_HighFreq_ArmorFront->start_y = 680 + 70 * YawCos;
            ui_Main_HighFreq_ArmorFront->end_x = ui_Main_HighFreq_ArmorFront->start_x + 30;
            ui_Main_HighFreq_ArmorFront->end_y = ui_Main_HighFreq_ArmorFront->start_y + 30;
            ui_Main_HighFreq_ArmorFront->color = (NowTick - Referee.LastHurtTick.Front < 1500) ? UI_COLOR_ORANGE : UI_COLOR_GREEN;

            if (!Gimbal.FrictionOn)
                ui_Main_HighFreq_IndicatorFriction->color = ((NowTick % 400) < 200) ? UI_COLOR_ORANGE : UI_COLOR_CYAN;
            else
                ui_Main_HighFreq_IndicatorFriction->color = Gimbal.FrictionOn ? UI_COLOR_GREEN : UI_COLOR_ORANGE;

            Persent = ConstrainF(PowerControl.Cap->Rx.capEnergy / 255.0f, 1, 0);
            ui_Main_HighFreq_Energy->start_angle = 180 - Persent * 50;
            ui_Main_HighFreq_Energy->end_angle = 180 + Persent * 50 + 1;
            ui_Main_HighFreq_Energy->color = Gimbal.isBossMode ? UI_COLOR_PURPLISH_RED : ((Persent > 0.25f) ? UI_COLOR_WHITE : UI_COLOR_YELLOW);

            Persent = ConstrainF(Referee.ProjectileAllowance.ProjectileAllowance17mm / 100.f, 1, 0);
            ui_Main_HighFreq_Ammo->start_angle = 90 - Persent * 20;
            ui_Main_HighFreq_Ammo->end_angle = 90 + Persent * 20 + 1;
            ui_Main_HighFreq_Ammo->color = Gimbal.isBossMode ? UI_COLOR_PURPLISH_RED : ((Persent > 0.25f) ? UI_COLOR_WHITE : UI_COLOR_YELLOW);

            ui_Main_HighFreq_NumberRivalID->number = Gimbal.VisionTargetID <= 5 ? Gimbal.VisionTargetID : Gimbal.VisionTargetID + 1;
            PrevRivalID = ui_Main_HighFreq_NumberRivalID->number;

            ui_update_Main_HighFreq();
            break;
        case UI_UPDATE_LOWFREQ:
            ui_Main_LowFreq_IndicatorBox->color = Gimbal.isBoxOn ? UI_COLOR_GREEN : UI_COLOR_ORANGE;

            ui_Main_LowFreq_IndicatorSpin->color = Controller.isSpinMode ? UI_COLOR_GREEN : (Controller.isHurtFeedbackOn ? UI_COLOR_ORANGE : UI_COLOR_PURPLISH_RED);


            ui_Main_LowFreq_AimingCenter->color = Gimbal.isNucOnline ? (Gimbal.AimingInvRotateEnable ? UI_COLOR_GREEN : UI_COLOR_CYAN) : UI_COLOR_YELLOW;

            switch (Gimbal.VisionTargetID + (Referee.RobotStatus.RobotId < 100 ? 100 : 0))
            {
            case 1:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Red1RobotHP;
                break;
            case 2:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Red2RobotHP;
                break;
            case 3:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Red3RobotHP;
                break;
            case 4:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Red4RobotHP;
                break;
            case 5:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Red5RobotHP;
                break;
            case 6:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Red7RobotHP;
                break;
            case 7:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.RedOutpostHP;
                break;
            case 8:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.RedBaseHP;
                break;
            case 101:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Blue1RobotHP;
                break;
            case 102:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Blue2RobotHP;
                break;
            case 103:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Blue3RobotHP;
                break;
            case 104:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Blue4RobotHP;
                break;
            case 105:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Blue5RobotHP;
                break;
            case 106:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.Blue7RobotHP;
                break;
            case 107:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.BlueOutpostHP;
                break;
            case 108:
                ui_Main_LowFreq_NumberRivalHP->number = Referee.GameRobotHP.BlueBaseHP;
                break;
            default:
                ui_Main_LowFreq_NumberRivalHP->number = 0;
                break;
            }
            if (ui_Main_LowFreq_NumberRivalHP->number < PrevRivalHP && ui_Main_HighFreq_NumberRivalID->number == PrevRivalID)
                ui_Main_LowFreq_NumberRivalHP->color = UI_COLOR_YELLOW;
            else
                ui_Main_LowFreq_NumberRivalHP->color = UI_COLOR_GREEN;
            PrevRivalHP = ui_Main_LowFreq_NumberRivalHP->number;

            ui_update_Main_LowFreq();
            break;
        default:
            break;
        }

        UiState.UpdateCounter++;
        if (UiState.UpdateCounter >= (sizeof(UiUpdateOrder) / sizeof(int)))
            UiState.UpdateCounter = 0;
    }
}
