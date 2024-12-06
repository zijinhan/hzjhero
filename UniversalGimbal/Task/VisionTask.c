/**
 * @attention   采用UTF-8字符集编码
 * @brief       视觉自瞄任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-18
 * @details     实现了牟昱东25赛季版视觉下位机 实现了自瞄
 */

#include "header.h"

Vision_t Vision;

void VisionTask(void const* argument)
{
    uint32_t PrevWakeTick = HAL_GetTick();

    NUC_Init();
    Vision.NUC = &NUC;

    PID_InitStruct_t PID_InitParam = { 0 };
    PID_InitParam.DeltaTime = 0.006;

    PID_InitParam.kP = 12;
    const float AimingPID_kI = 8;
    const float AimingPID_kD = 0;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 90;
    PID_InitParam.I_Max = 90;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
    PID_Init(&Vision.AimingPID[AXIS_YAW], &PID_InitParam);
    PID_Init(&Vision.AimingPID[AXIS_PITCH], &PID_InitParam);

    while (1)
    {
        osThreadSuspend(osThreadGetId());

		uint32_t NowTick = HAL_GetTick();
        uint32_t DeltaTick = NowTick - PrevWakeTick;
		if (DeltaTick < 2)
			continue;
		PrevWakeTick = NowTick;
		float DeltaTime = DeltaTick / 1000.f;

        if (!Controller.isEnable || !Controller.AimingOn)
        {
            PID_Clear(&Vision.AimingPID[AXIS_YAW]);
            PID_Clear(&Vision.AimingPID[AXIS_PITCH]);
            continue;
        }

        Vision.AimingPID[AXIS_YAW].kI_mdt = AimingPID_kI * DeltaTime;
        Vision.AimingPID[AXIS_YAW].kD_ddt = AimingPID_kD / DeltaTime;
        PID_Calc(&Vision.AimingPID[AXIS_YAW], Vision.NUC->YawAngle, 0);
        Controller.View.Yaw += Vision.AimingPID[AXIS_YAW].Output * DeltaTime;

        Vision.AimingPID[AXIS_PITCH].kI_mdt = AimingPID_kI * DeltaTime;
        Vision.AimingPID[AXIS_PITCH].kD_ddt = AimingPID_kD / DeltaTime;
        PID_Calc(&Vision.AimingPID[AXIS_PITCH], Vision.NUC->PitchAngle, 0);
        if (Gimbal.Pitch.Motor.Position.Real <= PITCH_MAX_ENCODER && Gimbal.Pitch.Motor.Position.Real >= PITCH_MIN_ENCODER)
            Controller.View.Pitch += -Vision.AimingPID[AXIS_PITCH].Output * DeltaTime;
    }
}
