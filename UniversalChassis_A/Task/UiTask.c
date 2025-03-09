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
    uint32_t NowTick;
    float persents;

    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();

    while (1)
    {
        osDelayUntil(&xLastWakeTime, 100); // 10HZ

        if (!UiState.isInitialized)
        {
            ui_init_Main_InitText1();
            osDelayUntil(&xLastWakeTime, 200);
            ui_init_Main_InitText2();
            osDelayUntil(&xLastWakeTime, 200);
            // ui_init_Main_InitText3();
            // osDelayUntil(&xLastWakeTime, 250);
            // ui_init_Main_InitText4();
            // osDelayUntil(&xLastWakeTime, 250);
            ui_init_Main_Init();
            osDelayUntil(&xLastWakeTime, 100);
            ui_init_Main_Body();
            osDelayUntil(&xLastWakeTime, 100);

            ui_init_Main_HighFreq();
            osDelayUntil(&xLastWakeTime, 100);
            ui_init_Main_LowFreq();
            osDelayUntil(&xLastWakeTime, 100);

            UiState.isInitialized = 1;
        }

        float YawSin, YawCos;
        NowTick = HAL_GetTick();
        switch (UiUpdateOrder[UiState.UpdateCounter])
        {
        case UI_UPDATE_HIGHFREQ:
            arm_sin_cos_f32(-Motor_GetPositionDegree(&Gimbal.MotorYaw), &YawSin, &YawCos);

            ui_Main_HighFreq_ArmorFront->start_x = 1650 - 70 * YawSin;
            ui_Main_HighFreq_ArmorFront->start_y = 680 + 70 * YawCos;
            ui_Main_HighFreq_ArmorFront->end_x = ui_Main_HighFreq_ArmorFront->start_x + 30;
            ui_Main_HighFreq_ArmorFront->end_y = ui_Main_HighFreq_ArmorFront->start_y + 30;
            ui_Main_HighFreq_ArmorFront->color = (NowTick - Referee.LastHurtTick.Front < 1500) ? UI_COLOR_ORANGE : UI_COLOR_GREEN;

            // ui_Main_HighFreq_ArmorBack->start_x = 1665 + 70 * YawSin;
            // ui_Main_HighFreq_ArmorBack->start_y = 695 - 70 * YawCos;
            // ui_Main_HighFreq_ArmorBack->color = (NowTick - Referee.LastHurtTick.Back < 1500) ? UI_COLOR_ORANGE : UI_COLOR_GREEN;

            ui_Main_HighFreq_ArmorLeft->start_x = 1665 - 70 * YawCos;
            ui_Main_HighFreq_ArmorLeft->start_y = 695 - 70 * YawSin;
            ui_Main_HighFreq_ArmorLeft->color = (NowTick - Referee.LastHurtTick.Left < 1500) ? UI_COLOR_ORANGE : UI_COLOR_GREEN;

            ui_Main_HighFreq_ArmorRight->start_x = 1665 + 70 * YawCos;
            ui_Main_HighFreq_ArmorRight->start_y = 695 + 70 * YawSin;
            ui_Main_HighFreq_ArmorRight->color = (NowTick - Referee.LastHurtTick.Right < 1500) ? UI_COLOR_ORANGE : UI_COLOR_GREEN;

            ui_Main_HighFreq_VisionTarget->start_x = 960 + UiState.VisionX * 620;
            ui_Main_HighFreq_VisionTarget->start_y = 490 - UiState.VisionY * 480;
            if (Gimbal.AimingOn && Gimbal.isNucOnline)
            {
                ui_Main_HighFreq_VisionTarget->color = UI_COLOR_GREEN;
                ui_Main_HighFreq_VisionTarget->width = 4;
                ui_Main_HighFreq_VisionTarget->r = 10;
            }
            else
            {
                ui_Main_HighFreq_VisionTarget->color = UI_COLOR_YELLOW;
                ui_Main_HighFreq_VisionTarget->width = 1;
                ui_Main_HighFreq_VisionTarget->r = 1;
            }

            if (!Gimbal.FrictionOn)
                ui_Main_HighFreq_IndicatorFriction->color = ((NowTick % 400) < 200) ? UI_COLOR_ORANGE : UI_COLOR_CYAN;
            else
                ui_Main_HighFreq_IndicatorFriction->color = Gimbal.FrictionOn ? UI_COLOR_GREEN : UI_COLOR_ORANGE;

            persents = ConstrainF((PowerControl.Cap->OutputVoltage.Real - 18) / (24 - 18), 1, 0);
            ui_Main_HighFreq_Energy->start_angle = 180 - persents * 50;
            ui_Main_HighFreq_Energy->end_angle = 180 + persents * 50 + 1;
            ui_Main_HighFreq_Energy->color = ((persents > 0.25f) ? UI_COLOR_WHITE : UI_COLOR_YELLOW);//Controller.BossMode ? UI_COLOR_PURPLISH_RED : ((persents > 0.25f) ? UI_COLOR_WHITE : UI_COLOR_YELLOW);

            persents = ConstrainF(Referee.ProjectileAllowance.ProjectileAllowance17mm / 100.f, 1, 0);
            ui_Main_HighFreq_Ammo->start_angle = 90 - persents * 20;
            ui_Main_HighFreq_Ammo->end_angle = 90 + persents * 20 + 1;
            ui_Main_HighFreq_Ammo->color = ((persents > 0.25f) ? UI_COLOR_WHITE : UI_COLOR_YELLOW);//Controller.BossMode ? UI_COLOR_PURPLISH_RED : ((persents > 0.25f) ? UI_COLOR_WHITE : UI_COLOR_YELLOW);

            ui_update_Main_HighFreq();
            break;
        case UI_UPDATE_LOWFREQ:
            ui_Main_LowFreq_IndicatorBox->color = Gimbal.isBoxOn ? UI_COLOR_GREEN : (Referee.ShootData.LaunchingFrequency == 0) ? UI_COLOR_PURPLISH_RED : UI_COLOR_ORANGE;

            ui_Main_LowFreq_IndicatorSpin->color = Controller.isSpinMode ? UI_COLOR_GREEN : UI_COLOR_ORANGE;

            ui_Main_LowFreq_IndicatorInjureFeedback->color = UI_COLOR_ORANGE;//Controller.InjureFeedback ? UI_COLOR_GREEN : UI_COLOR_ORANGE;

            ui_Main_LowFreq_AimingCenter->color = Gimbal.AimingInvRotateEnable ? UI_COLOR_GREEN : UI_COLOR_PURPLISH_RED;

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
