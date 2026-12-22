#ifndef _GIMBAL_TASK_H_
#define _GIMBAL_TASK_H_

#include "stdint.h"
#include "cmsis_os.h"
#include "DjiMotor.h"
#include "DM4310.h"
#include "UniversalPID.h"

typedef struct
{
    DM4310_t Motor;
    PID_t PositionPID;
    PID_t SpeedPID;
    float FinalOutput; /* 控制坐标下的力矩，N*m */
} PitchAxis_t;

typedef struct
{
    float AngleRad;
    float RateRad;
    uint32_t AngleTick;
    uint32_t RateTick;
} PitchImuFeedback_t;

typedef struct
{
    PitchAxis_t BigPitch;
    PitchAxis_t SmallPitch;
    struct
    {
        GM6020_t Motor;
        PID_t PositionPID;
        PID_t SpeedPID;
        float EncoderOffset;
        int UseEncoderFeedback;
        float LastViewYaw;
        float FinalOutput;
    } Yaw;
    volatile PitchImuFeedback_t PitchImu;
} Gimbal_t;

int Gimbal_PitchMotorOnline(const DM4310_t *motor);
int Gimbal_ReadPitchImu(PitchImuFeedback_t *feedback);
void Gimbal_ReceivePitchImu(uint32_t id, const uint8_t data[8]);
void Gimbal_Pitch_Clear(PitchAxis_t *axis);
void Gimbal_Disable(void);
void Gimbal_Motor_Output(void);
void Gimbal_Yaw_AngleCtrl(void);
void Gimbal_Yaw_SpeedCtrl(void);
void GimbalTask(void const *argument);
extern Gimbal_t Gimbal;
#endif
