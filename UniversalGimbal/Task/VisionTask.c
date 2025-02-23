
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
 
 float Vision_YawPathPreview(void);
 float Vision_PitchTrajectory(void);
 
 float temp1 = 1.5, temp11 = 5, temp2 = 0, temp3 = 0;
     float AimingPID_kI = 0;//4;
     float AimingPID_kD = 0;//0.1;
     float TargetAngle;
     float temp2323 = 0.7;
     int temp1231231 = 200;
 void VisionTask(void const* argument)
 {
     uint32_t PrevWakeTick = HAL_GetTick();
 
     uint32_t YawAS_PrevUpdateTick = 0;
     float YawAS_PrevAngle = 0;
 
     NUC_Init();
     Vision.NUC = &NUC;
 
     PID_InitStruct_t PID_InitParam = { 0 };
     PID_InitParam.DeltaTime = 0.006;
 
     PID_InitParam.kP = 12;
     // const float AimingPID_kI = 4;
     // const float AimingPID_kD = 0.1;
     PID_InitParam.MaxError = FLOAT_MAX_VAL;
     PID_InitParam.MaxOutput = 90;
     PID_InitParam.I_Max = 50;
     PID_InitParam.DeadBand = 0;
     PID_InitParam.IntegralBand = FLOAT_MAX_VAL;
     PID_Init(&Vision.AimingPID[AXIS_YAW], &PID_InitParam);
     PID_Init(&Vision.AimingPID[AXIS_PITCH], &PID_InitParam);
 
     Vision.YawAngularSpeed = 0;
     Vision.AmmoSpeed = 12;
     Vision.HeightErr = 0;
 
     while (1)
     {
         osThreadSuspend(osThreadGetId());
 
         uint32_t NowTick = HAL_GetTick();
         uint32_t DeltaTick = NowTick - PrevWakeTick;
         if (DeltaTick < 2)
         {
             PID_Clear(&Vision.AimingPID[AXIS_YAW]);
             PID_Clear(&Vision.AimingPID[AXIS_PITCH]);
             continue;
         }
         PrevWakeTick = NowTick;
         float DeltaTime = DeltaTick / 1000.f;
 
         temp3 = DEG2RAD(Vision.NUC->PitchAngle + (Inertial.Pitch + temp1));
         temp2 = Vision.NUC->Distance * sinf(DEG2RAD(Vision.NUC->PitchAngle + (Inertial.Pitch + temp1)));
 
         if (!Controller.isEnable || !Controller.AimingOn || Vision.NUC->Distance == 0)	//Distance几乎只有无目标时=0
         {
             continue;
         }
 
         //短时间内连续瞄准 以大于200ms周期更新其云台系下的角速度以及目标相对高度差
         if (NowTick - YawAS_PrevUpdateTick > temp1231231 && DeltaTick < 100)
         {
              TargetAngle = Inertial.Yaw + -Vision.NUC->YawAngle * temp2323;   //目标方位角 1.3修正量纲误差
             float deltaYawAngle = TargetAngle - YawAS_PrevAngle;
             Vision.YawAngularSpeed = DEG2RAD(deltaYawAngle / ((NowTick - YawAS_PrevUpdateTick) / 1000.f));
             YawAS_PrevAngle = TargetAngle;
             YawAS_PrevUpdateTick = NowTick;
 
             Vision.HeightErr = Vision.NUC->Distance * sinf(DEG2RAD(Vision.NUC->PitchAngle + (Inertial.Pitch + temp1)));
         }
 
         Vision.AimingPID[AXIS_YAW].kI_mdt = AimingPID_kI * DeltaTime;
         Vision.AimingPID[AXIS_YAW].kD_ddt = AimingPID_kD / DeltaTime;
         
         // PID_Calc(&Vision.AimingPID[AXIS_YAW], Vision.NUC->YawAngle, Vision_YawPathPreview() + Controller.View.YawVisionOffset + temp11);
         PID_Calc(&Vision.AimingPID[AXIS_YAW], Vision.NUC->YawAngle, Controller.View.YawVisionOffset + temp11);
         Controller.View.Yaw += Vision.AimingPID[AXIS_YAW].Output * DeltaTime;
 
         // Vision.AimingPID[AXIS_PITCH].kI_mdt = AimingPID_kI * DeltaTime;
         // Vision.AimingPID[AXIS_PITCH].kD_ddt = AimingPID_kD / DeltaTime;
         // PID_Calc(&Vision.AimingPID[AXIS_PITCH], Vision.NUC->PitchAngle, 0);
         // if (Gimbal.Pitch.Motor.Position.Real <= PITCH_MAX_ENCODER && Gimbal.Pitch.Motor.Position.Real >= PITCH_MIN_ENCODER)
         //     Controller.View.Pitch += -Vision.AimingPID[AXIS_PITCH].Output * DeltaTime;
         Controller.AimingPID_AXIS_YAW_Error = Vision.AimingPID[AXIS_YAW].Error[0];
         Controller.View.Pitch = Vision_PitchTrajectory() + Controller.View.PitchVisionOffset;
     }
 }
 
 /// @brief 水平预瞄
 /// @return 预瞄量的角度值
 float ICR_R;    //全局旋转中心
 float Vision_YawPathPreview(void)
 {
     ICR_R = FusionINS.Robot.Speed.LR * VISION_CHASSIS_SPEED_SCALE / Vision.YawAngularSpeed;  //在以瞄准目标位圆心旋转时，此值应于distance相等，通过此前提，调整速度缩放系数
     return RAD2DEG(asinf((Vision.YawAngularSpeed * Vision.NUC->Distance - FusionINS.Robot.Speed.LR * VISION_CHASSIS_SPEED_SCALE) / Vision.AmmoSpeed));
 }
 
 /// @brief 垂直弹道修正
 /// @return 角度值
 float Vision_PitchTrajectory(void)
 {
     // float 
     float magic_value = 0;//(4.f - distance) * 0.05f / 4;
     float tau = 44.5e-3f / (0.25f * (41.e-3f * 41.e-3f)) / Vision.AmmoSpeed;
     float t = tau * (expf(Vision.NUC->Distance / (Vision.AmmoSpeed * tau)) - 1.f);
     float sin_theta = 1.f / (Vision.AmmoSpeed * t) * ((Vision.HeightErr + magic_value) + 0.5f * 9.8f * t * t);
     float theta = asinf(sin_theta);
     return RAD2DEG(theta);
 }
 