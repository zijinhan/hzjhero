/**
 * @attention   采用UTF-8字符集编码
 * @brief       功率控制任务
 * @authors     北工大PIP战队 严博凯
 * @version     v1.0
 * @date        2024-10-23
 * @details
 */

 #include "header.h"

 #define POWER_CONTROL_TASK_UPDATE_TICK 20
 
 PowerControl_t PowerControl = {0};
 
 void PowerControlTask(void const *argument)
 {
     uint32_t PreviousWakeTime = osKernelSysTick();
 
     PowerControl.Cap = &SuperCap;
 
     PowerControl.Cap->InputPower.Set = 80;
     SuperCap_SendInputPower();
     PowerControl.Cap->OutputVoltage.Set = 24;
     SuperCap_SendOutputVoltage();
 
     PowerControl.TotalEnergy = 0;
     PowerControl.Plimit = 1;
 
     SuperCap_SendRemote();
 
     while (1)
     {
         osDelayUntil(&PreviousWakeTime, POWER_CONTROL_TASK_UPDATE_TICK);
 
         PowerControl.TotalEnergy += PowerControl.Cap->InputPower.Real * (POWER_CONTROL_TASK_UPDATE_TICK / 1000.f);
 
         /// 功率限制的
         get_chassis_power_and_buffer(&PowerControl.ChassisPower, &PowerControl.BufferEnergy, &PowerControl.ChassisPowerLimit);
 
 if (PowerControl.BufferEnergy == 60)  
     PowerControl.Plimit = 1.f;  
 //else if (PowerControl.BufferEnergy < 60 && PowerControl.BufferEnergy >= 55)  
 //    PowerControl.Plimit = 0.95;  
 //else if (PowerControl.BufferEnergy < 55 && PowerControl.BufferEnergy >= 50)  
 //    PowerControl.Plimit = 0.9;  
 //else if (PowerControl.BufferEnergy < 50 && PowerControl.BufferEnergy >= 45)  
 //    PowerControl.Plimit = 0.85;  
 //else if (PowerControl.BufferEnergy < 45 && PowerControl.BufferEnergy >= 40)  
 //    PowerControl.Plimit = 0.8;  
 //else if (PowerControl.BufferEnergy < 40 && PowerControl.BufferEnergy >= 35)  
 //    PowerControl.Plimit = 0.7;  
 //else if (PowerControl.BufferEnergy < 35 && PowerControl.BufferEnergy >= 30)  
 //    PowerControl.Plimit = 0.6;  
 //else if (PowerControl.BufferEnergy < 30 && PowerControl.BufferEnergy >= 25)  
 //    PowerControl.Plimit = 0.5;  
 //else if (PowerControl.BufferEnergy < 25 && PowerControl.BufferEnergy >= 20)  
 //    PowerControl.Plimit = 0.4;  
 //else if (PowerControl.BufferEnergy < 20 && PowerControl.BufferEnergy >= 15)  
 //    PowerControl.Plimit = 0.3;  
 //else if (PowerControl.BufferEnergy < 15 && PowerControl.BufferEnergy >= 10)  
 //    PowerControl.Plimit = 0.2;  
 //else if (PowerControl.BufferEnergy < 10 && PowerControl.BufferEnergy >= 5)  
 //    PowerControl.Plimit = 0.1;  
 //else if (PowerControl.BufferEnergy < 5 && PowerControl.BufferEnergy >= 0)  
 //    PowerControl.Plimit = 0.05;
 
         /// 动能回收
         float RobotKineticEnergy = 0.5f * ROBOT_WEIGHT * (powf(FusionINS.Robot.Speed.FB, 2) + powf(FusionINS.Robot.Speed.LR, 2));
         PowerControl.Cap->OutputVoltage.Set = sqrtf(24 * 24 - 2 * RobotKineticEnergy / 5.f);
         SuperCap_SendOutputVoltage();
 
         SuperCap_SendRemote();
     }
 }
 
 void get_chassis_power_and_buffer(float *power, float *buffer, float *powmax)
 {
     *power = Referee.PowerHeatData.ChassisPower;
     *buffer = (float)Referee.PowerHeatData.BufferEnergy;
     *powmax = (float)Referee.RobotStatus.ChassisPowerLimit;
 }

 