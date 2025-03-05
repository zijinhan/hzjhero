/**
 * @attention   采用UTF-8字符集编码
 * @brief       视觉自瞄任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.1
 * @date        2025-02-27
 * @details     实现了牟昱东25赛季版视觉下位机 实现了自瞄 实现了基于FFT频域分析的反小陀螺
 */

#include "header.h"

#define VISION_DAEMON_TASK_UPDATE_TICK 100
#define VISION_FFT_TASK_UPDATE_TICK 20
#define VISION_FFT_TASK_STACK_SIZE_WORD 2048

osThreadId VisionDaemonHandle;
osThreadId VisionFftHandle;
uint32_t VisionFftBuffer[VISION_FFT_TASK_STACK_SIZE_WORD];
osStaticThreadDef_t VisionFftControlBlock;

float temp_picth = 3;
float temp_yaw = 0.8;

Vision_t Vision;

float Vision_YawPathPreview(void);
float Vision_PitchTrajectory(void);

float tempf = 1.05f;

void VisionDaemonTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    float PrevYawAngle = 0;
    int PrevDetectState = RESET;
    while (1)
    {
        osDelayUntil(&PreviousWakeTime, VISION_DAEMON_TASK_UPDATE_TICK);
        uint32_t NowTick = HAL_GetTick();

        NUC_SendConfig();

        //目标角速度更新
        if (!PrevDetectState && Vision.isDetected)
            PrevYawAngle = Vision.Yaw.Angle.Unwraped;
        PrevDetectState = Vision.isDetected;
        if (NowTick - Vision.Yaw.LastTargetChangeTick > VISION_DAEMON_TASK_UPDATE_TICK) //上次更新期间没有发生装甲板切换
        {
            float DeltaYawAngle = Vision.Yaw.Angle.Unwraped - PrevYawAngle;
            Vision.Yaw.AngularSpeed = KalmanFilter1st_Update(
                &Vision.Yaw.AngularSpeedFilter,
                DEG2RAD(DeltaYawAngle / (VISION_DAEMON_TASK_UPDATE_TICK / 1000.f)));
            PrevYawAngle = Vision.Yaw.Angle.Unwraped;
        }

        //目标高度差更新
        LPF_1stOrderIIR_Update(&Vision.Pitch.HeightErrFilter, Vision.NUC->Distance * sinf(DEG2RAD(Vision.NUC->PitchAngle + (Inertial.Pitch))));
        Vision.Pitch.HeightErr = Vision.Pitch.HeightErrFilter.Output;

        if (!Vision.isDetected)
            PID_Clear(&Vision.Yaw.CompensatePID);
    }
}

#if DEBUG_MODE == DEBUG_MODE_FFT
extern osThreadId DebugHandle;
#endif
/// @brief 整体思路是: 将目标方位乘以目标距离得到的弧长近似为目标所在的纵向平面内目标方位的投影位置 以实现归一化的频谱分析
///                   在此基础上去除其直流分量以避免直流分量频谱混叠; 序列加窗补零以提高频率分辨率
/// @param argument 
void VisionFftTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    float PrevArcLen = Vision.Yaw.ArcQueue.Data[0];
    float FftBuf[VISION_FFT_POINT], Spectrum[VISION_FFT_POINT];
    float PrevAngle = 0;
    float PrevHeightErr = 0;
    while (1)
    {
        osDelayUntil(&PreviousWakeTime, VISION_FFT_TASK_UPDATE_TICK);
        uint32_t NowTick = HAL_GetTick();

        if (!Controller.isEnable || Vision.NUC->Distance == 0 || Controller.VisionMode != VISION_MODE_ARMOR)
        {
            Vision.Yaw.isRotate = RESET;
            continue;
        }

        //目标切换更新 目标旋转方向更新 目标中心点更新
        float DeltaArcLen = Vision.Yaw.ArcQueue.Data[0] - PrevArcLen;
        if (fabsf(DeltaArcLen) > 0.25f && (NowTick - Vision.Yaw.LastTargetChangeTick) > 150) //移动超过0.2m则认为是一次切换
        {
            Vision.Yaw.LastTargetChangeTick = NowTick;
            Vision.Yaw.PeakFreqPhase = 0;   //锯齿波零相位处为阶跃点

            Vision.Yaw.RotateDir = DeltaArcLen > 0 ? 1 : -1;

            float AngleErr = AngleDiffF(Vision.Yaw.Angle.Value, PrevAngle, 360);
            if (AngleErr > 0)
                Vision.Yaw.TargetCenterAngle = PrevAngle + AngleErr / 2;
            else
                Vision.Yaw.TargetCenterAngle = Vision.Yaw.Angle.Value + -AngleErr / 2;

            Vision.Pitch.PrevHeightErr = PrevHeightErr;
        }
        PrevArcLen = Vision.Yaw.ArcQueue.Data[0];
        PrevAngle = Vision.Yaw.Angle.Value;
        PrevHeightErr = Vision.Pitch.HeightErr;

        for (int i = 0; i < VISION_FFT_LEN; i++)
            FftBuf[i] = (Vision.Yaw.ArcQueue.Data[i] - Vision.Yaw.ArcQueue.Mean) * Vision.Yaw.HanningWindow[i];
        for (int i = VISION_FFT_LEN; i < VISION_FFT_POINT; i++)   //补零 提高频率分辨率
            FftBuf[i] = 0;
        arm_rfft_fast_f32(&Vision.Yaw.FFT, FftBuf, Spectrum, 0);
        arm_cmplx_mag_f32(Spectrum, Vision.Yaw.FreqMag, 32);  //只分析前32个频点

        float MaxFreqMag;
        uint32_t MaxMagFreqIndex;
        arm_max_f32(Vision.Yaw.FreqMag, 32, &MaxFreqMag, &MaxMagFreqIndex);
        Vision.Yaw.PeakFreq = KalmanFilter1st_Update(&Vision.Yaw.PeakFreqFilter, MaxMagFreqIndex * ((float)Vision.NUC->Freq / VISION_FFT_POINT));
        Vision.Yaw.PeakFreqPhase += 2 * PI * Vision.Yaw.PeakFreq * (VISION_FFT_TASK_UPDATE_TICK / 1000.f);

        Vision.Yaw.isRotate = (MaxFreqMag > 2.f && Vision.Yaw.PeakFreq > 1.25f && (NowTick - Vision.Yaw.LastTargetChangeTick) < 750) ? SET : RESET;

#if DEBUG_MODE == DEBUG_MODE_FFT
        if (DebugHandle)
            osThreadResume(DebugHandle);
#endif
    }
}

//  float Yaw_CompensatePID_kI = 3;
//  float Yaw_CompensatePID_kD = 0;
extern osThreadId DebugHandle;
void VisionTask(void const* argument)
{
    uint32_t PrevWakeTick = HAL_GetTick();

    NUC_Init();
    Vision.NUC = &NUC;

    PID_InitStruct_t PID_InitParam = { 0 };
    PID_InitParam.DeltaTime = 0.006;

    PID_InitParam.kP = 0;
    const float Yaw_CompensatePID_kI = 1.5f;
    const float Yaw_CompensatePID_kD = 0;
    PID_InitParam.MaxError = FLOAT_MAX_VAL;
    PID_InitParam.MaxOutput = 90;
    PID_InitParam.I_Max = 90;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = 5;
    PID_Init(&Vision.Yaw.CompensatePID, &PID_InitParam);

    Vision.isDetected = RESET;
    Vision.Yaw.RotateDir = 1;
    Vision.Yaw.LastTargetChangeTick = 0;
    Vision.AmmoSpeed = 12;
    Vision.Pitch.HeightErr = 0;
    LPF_1stOrderIIR_Init(&Vision.Pitch.HeightErrFilter, VISION_DAEMON_TASK_UPDATE_TICK / 1000.f, 1);
    Vision.Pitch.PrevHeightErr = 0;
    arm_rfft_fast_init_f32(&Vision.Yaw.FFT, VISION_FFT_POINT);
    HanningWindow_Init(Vision.Yaw.HanningWindow, VISION_FFT_LEN);
    AngleUnwrap_Init(&Vision.Yaw.Angle, Inertial.Yaw, 360);
    Vision.Yaw.AngularSpeed = 0;
    KalmanFilter1st_Init(&Vision.Yaw.AngularSpeedFilter, 10, 100);
    MeanQueue_Init(&Vision.Yaw.ArcQueue, VISION_FFT_LEN, 1);  //用目标在极坐标系下的弧长对FFT输入量进行归一化 弧长计算注意解卷绕
    for (int i = 0; i < 32; i++)
        Vision.Yaw.FreqMag[i] = 0;
    KalmanFilter1st_Init(&Vision.Yaw.PeakFreqFilter, 10, 100);

    osThreadDef(VisionDaemon, VisionDaemonTask, osPriorityAboveNormal, 0, 128);
    VisionDaemonHandle = osThreadCreate(osThread(VisionDaemon), NULL);

    osThreadStaticDef(VisionFFT, VisionFftTask, osPriorityBelowNormal, 0, VISION_FFT_TASK_STACK_SIZE_WORD, VisionFftBuffer, &VisionFftControlBlock);
    VisionFftHandle = osThreadCreate(osThread(VisionFFT), NULL);

    while (1)
    {
        osThreadSuspend(osThreadGetId());

        uint32_t NowTick = HAL_GetTick();
        float DeltaTime = 1.f / Vision.NUC->Freq;

        if (Controller.isEnable && Vision.NUC->Distance != 0)
            AngleUnwrap_Update(&Vision.Yaw.Angle, Inertial.Yaw + -Vision.NUC->YawAngle * tempf);  //更新目标方位角 1.2修正量纲误差

        if (!Controller.isEnable || Vision.NUC->Distance == 0)	//Distance几乎只有无目标时=0
        {
            Vision.isDetected = RESET;
            continue;
        }

        if (Vision.isDetected == RESET)
        {
            Vision.isDetected = SET;
            MeanQueue_Clear(&Vision.Yaw.ArcQueue, DEG2RAD(Vision.Yaw.Angle.Unwraped) * Vision.NUC->Distance);
        }

        MeanQueue_Enter(&Vision.Yaw.ArcQueue, DEG2RAD(Vision.Yaw.Angle.Unwraped) * Vision.NUC->Distance);

        if (!Controller.AimingOn)
            continue;

        Vision.Yaw.CompensatePID.kI_mdt = Yaw_CompensatePID_kI * DeltaTime;
        Vision.Yaw.CompensatePID.kD_ddt = Yaw_CompensatePID_kD / DeltaTime;
        PID_Calc(&Vision.Yaw.CompensatePID, -Gimbal.Yaw.PositionPID.Error[0], 0);
        if (!Vision.Yaw.isRotate)
          Vision.Yaw.Target = Inertial.Yaw + (-Vision.NUC->YawAngle + Controller.View.YawVisionOffset) + Vision_YawPathPreview();
//			Vision.Yaw.Target = Inertial.Yaw + (-Vision.NUC->YawAngle + Controller.View.YawVisionOffset) ;
        else
            Vision.Yaw.Target = Vision.Yaw.TargetCenterAngle + Controller.View.YawVisionOffset;
        Controller.View.Yaw = Vision.Yaw.Target +  temp_yaw;
				
        // Vision.Pitch.Target = Inertial.Pitch + (Vision.NUC->PitchAngle + Controller.View.PitchVisionOffset);
        Vision.Pitch.Target = Vision_PitchTrajectory() + Controller.View.PitchVisionOffset;
//        Controller.View.Pitch = Vision.Pitch.Target;
          Controller.View.Pitch = Inertial.Pitch + Vision.NUC->PitchAngle + temp_picth;
     }
}

/// @brief 计算弹丸飞行时间内目标转过的相位
/// @param  
/// @return 
float Vision_ShootingPhaseErr_Calc(void)
{
    return 2 * PI * Vision.Yaw.PeakFreq * Vision.NUC->Distance / Vision.AmmoSpeed;
}

int Vision_ShootingControl(void)
{
    if (fabsf(DEG2RAD(AngleDiffF(Vision.Yaw.Target, Inertial.Yaw, 360)) * Vision.NUC->Distance) > 0.05f)    //瞄准位置不超出装甲板范围
        return RESET;
    if (Vision.Yaw.isRotate)
    {
        if (fabsf(AngleDiffF(PI - Vision_ShootingPhaseErr_Calc(), Vision.Yaw.PeakFreqPhase, 2 * PI)) > (2 * PI * 0.3f / 2))   //目的是在相位180°处命中目标 假设装甲板占侧面面积的25%
            return RESET;
    }
    return SET;
}

/// @brief 水平预瞄
/// @return 预瞄量的角度值
float ICR_R;    //全局旋转中心
float Vision_YawPathPreview(void)
{
    if (Controller.VisionMode != VISION_MODE_ARMOR || Vision.Yaw.isRotate)
        return 0;
    ICR_R = -FusionINS.Robot.Speed.LR * VISION_CHASSIS_SPEED_SCALE / Vision.Yaw.AngularSpeed;  //在以瞄准目标位圆心旋转时，此值应于distance相等，通过此前提，调整速度缩放系数
    return RAD2DEG(asinf((Vision.Yaw.AngularSpeed * Vision.NUC->Distance - -FusionINS.Robot.Speed.LR * VISION_CHASSIS_SPEED_SCALE) / Vision.AmmoSpeed));
}

/// @brief 垂直弹道修正
/// @return 角度值
float Vision_PitchTrajectory(void)
{
    float HeightErr = (Vision.Yaw.isRotate && Vision_ShootingPhaseErr_Calc() > PI) ? Vision.Pitch.PrevHeightErr : Vision.Pitch.HeightErr;   //如果当前瞄准目标是下一个装甲板 则用上次测得的值作为观测

    float MagicValue = 0;//(4.f - distance) * 0.05f / 4;
    float tau = 44.5e-3f / (0.25f * (41.e-3f * 41.e-3f)) / Vision.AmmoSpeed;
    float T = tau * (expf(Vision.NUC->Distance / (Vision.AmmoSpeed * tau)) - 1.f);
    float SinTheta = 1.f / (Vision.AmmoSpeed * T) * ((HeightErr + MagicValue) + 0.5f * 9.8f * T * T);
    float Theta = asinf(SinTheta);
    return RAD2DEG(Theta);
}
