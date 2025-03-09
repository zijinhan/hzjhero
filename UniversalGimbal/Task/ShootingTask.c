/**
 * @attention   采用UTF-8字符集编码
 * @brief       射击火控任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-17
 * @details     实现了定频射击 卡弹检测
 */

 #include "header.h"

 #define SHOOTING_TASK_UPDATE_TICK 2
 #define FEEDING_PERIOD_TICK (1000 * 1 / SHOOTING_FREQ)
 
 Shooting_t Shooting;
 
 void Shooting_FrictionSpeedPID_Calc(int frictionNum);
 void Shooting_FrictionSynchronizedPID_Calc(void);
 void Shooting_MotorOutput(void);
 void Shooting_Disable(void);

 void Feeding_Enable(void)
{
    if (Shooting.Feeding.isEnable == RESET)
    {
        Shooting.Feeding.isEnable = SET;
        ChassisBoard_SendShooting();
    }
}

void Feeding_Disable(void)
{
    if (Shooting.Feeding.isEnable == SET)
    {
        Shooting.Feeding.isEnable = RESET;
        ChassisBoard_SendShooting();
    }
}

 void ShootingTask(void const* argument)
 {
     uint32_t PreviousWakeTime = osKernelSysTick();
		 
	//Controller.LastShootingOn = RESET;
	 
     PID_InitStruct_t PID_InitParam = { 0 };
     PID_InitParam.DeltaTime = SHOOTING_TASK_UPDATE_TICK / 1000.f;
    
	 M3508_Init(&Shooting.Friction[SHOOTING_FRI_L].Motor, 1);
     M3508_Init(&Shooting.Friction[SHOOTING_FRI_R].Motor, 2);
 
     //摩擦轮采用分段参数 PID参数在计算函数中根据误差大小赋值
     PID_InitParam.kP = 7.2;
     PID_InitParam.kI = 15;
     PID_InitParam.kD = 0.0002;
     PID_InitParam.MaxError = FLOAT_MAX_VAL;
     PID_InitParam.MaxOutput = 10000;
     PID_InitParam.I_Max = 200;
     PID_InitParam.DeadBand = 0;
     PID_InitParam.IntegralBand = 600;
     PID_Init(&Shooting.Friction[SHOOTING_FRI_L].SpeedPID, &PID_InitParam);
     LPF_1stOrderIIR_Init(&Shooting.Friction[SHOOTING_FRI_L].SpeedFilter, SHOOTING_TASK_UPDATE_TICK / 1000.f, 12);

     PID_InitParam.kP = 7.2;
     PID_InitParam.kI = 10;
     PID_InitParam.kD = 0.00004;
     PID_InitParam.MaxError = FLOAT_MAX_VAL;
     PID_InitParam.MaxOutput = 10000;
     PID_InitParam.I_Max = 200;
     PID_InitParam.DeadBand = 0;
     PID_InitParam.IntegralBand = 600;
     PID_Init(&Shooting.Friction[SHOOTING_FRI_R].SpeedPID, &PID_InitParam);
     LPF_1stOrderIIR_Init(&Shooting.Friction[SHOOTING_FRI_R].SpeedFilter, SHOOTING_TASK_UPDATE_TICK / 1000.f, 12);

     PID_InitParam.kP = 0;
     PID_InitParam.kI = 0;
     PID_InitParam.kD = 0.0006;
     PID_InitParam.MaxError = FLOAT_MAX_VAL;
     PID_InitParam.MaxOutput = 10000;
     PID_InitParam.I_Max = 200;
     PID_InitParam.DeadBand = 0;
     PID_InitParam.IntegralBand = 800;
     PID_Init(&Shooting.Friction_Synchronize.SpeedPID, &PID_InitParam);
 

     while (1)
     {
         osDelayUntil(&PreviousWakeTime, SHOOTING_TASK_UPDATE_TICK);
 
         if (Controller.isEnable == RESET)
         {
             Shooting_Disable();
             continue;
         }
 
        if (Controller.FrictionOn) 
        {
           if(!Controller.AimingOn || Vision_ShootingControl())
           {
              if (Controller.ShootingOn && !Controller.LastShootingOn)
              {
                Feeding_Enable();
              }
           }
           Controller.LastShootingOn = Controller.ShootingOn;
        }
         else
         {
             Controller.LastShootingOn = RESET;
             Feeding_Disable();
         }

				
         if (Controller.FrictionOn == SET)
         {
             Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Set = 6000;
             Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Set = -6000;
         }
         else
         {
             Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Set = 0;
             Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Set = 0;
         }
         Shooting_FrictionSpeedPID_Calc(SHOOTING_FRI_L);
         Shooting_FrictionSpeedPID_Calc(SHOOTING_FRI_R);
         Shooting_FrictionSynchronizedPID_Calc();
     
 
         Shooting_MotorOutput();
     }
 }
 
 void Shooting_FrictionSpeedPID_Calc(int frictionNum)
 {
//     LPF_1stOrderIIR_Update(&Shooting.Friction[frictionNum].SpeedFilter, Shooting.Friction[frictionNum].Motor.Speed.Real);
//     if (Shooting.Friction[frictionNum].Motor.Speed.Set == 0 && fabsf(Shooting.Friction[frictionNum].SpeedPID.Error[0]) < 100)
//         Shooting.Friction[frictionNum].SpeedPID.I = 0;
//     PID_Calc(&Shooting.Friction[frictionNum].SpeedPID, Shooting.Friction[frictionNum].SpeedFilter.Output, Shooting.Friction[frictionNum].Motor.Speed.Set);
     PID_Calc(&Shooting.Friction[frictionNum].SpeedPID, Shooting.Friction[frictionNum].Motor.Speed.Real, Shooting.Friction[frictionNum].Motor.Speed.Set);
//     Shooting.Friction[frictionNum].Motor.Current.Set = Shooting.Friction[frictionNum].SpeedPID.Output;
 }

 void Shooting_FrictionSynchronizedPID_Calc(void)
 {
    PID_Calc(&Shooting.Friction_Synchronize.SpeedPID,Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Real+Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Set,0);
    Shooting.Friction[SHOOTING_FRI_L].Motor.Current.Set=Shooting.Friction[SHOOTING_FRI_L].SpeedPID.Output+Shooting.Friction_Synchronize.SpeedPID.Output;
    Shooting.Friction[SHOOTING_FRI_R].Motor.Current.Set=Shooting.Friction[SHOOTING_FRI_R].SpeedPID.Output+Shooting.Friction_Synchronize.SpeedPID.Output;

 }
 
 
 void Shooting_MotorOutput(void)
 {
     
    // DjiMotor_CanID_0x1FF_Output(); 
       DjiMotor_CanID_0x200_Output();
     
      
 }
 
 void Shooting_Disable(void)
 {
     Shooting.Friction[SHOOTING_FRI_L].Motor.Current.Set = 0;
     Shooting.Friction[SHOOTING_FRI_R].Motor.Current.Set = 0;
     Shooting_MotorOutput();
 }
 