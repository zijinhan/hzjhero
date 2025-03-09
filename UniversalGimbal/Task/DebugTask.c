/**
 * @attention   采用UTF-8字符集编码
 * @brief       调试任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     发送数据供上位机绘制曲线
 */

#include "header.h"

#define DEBUG_TASK_UPDATE_TICK 10

struct
{
    uint32_t Head;
    float Value[6];
    uint32_t Tail;
} DebugData = { 0 };

uint8_t Tx_Buffer[24]={0};

void Uart_Transmit(void)
{
	float tmp_data=0.0f;
	uint8_t i=0,j=0;
	// tmp_data=(float)Controller.View.Pitch;
	tmp_data = Shooting.Friction[SHOOTING_FRI_L].Motor.Speed.Real;
	for(i=0,j=0;i<4;i++,j++)
	{
		Tx_Buffer[i]=*((char *)(&tmp_data) + i);
	}
	tmp_data = Shooting.Friction[SHOOTING_FRI_R].Motor.Speed.Real;
	for(i=4,j=0;i<8;i++,j++)
	{
		Tx_Buffer[i]=*((char *)(&tmp_data) + j);
	}
//   tmp_data=Gimbal.Pitch.PositionPID.Output;
	for(i=8,j=0;i<12;i++,j++)
	{
		Tx_Buffer[i]=*((char *)(&tmp_data) + j);
	}
    // tmp_data= PitchSpeedSet.Output;
    	for(j=0;j<4;i++,j++)
	{
		Tx_Buffer[i]=*((char *)(&tmp_data) + j);
	}
	tmp_data=0;
    	for(j=0;j<4;i++,j++)
	{
		Tx_Buffer[i]=*((char *)(&tmp_data) + j);
	}
	Tx_Buffer[i++]=0x00;
	Tx_Buffer[i++]=0x00;
	Tx_Buffer[i++]=0x80;
	Tx_Buffer[i++]=0x7f;
	HAL_Delay(0);
	HAL_UART_Transmit(&huart1,Tx_Buffer,24,2);
//	HAL_UART_Transmit_DMA(&huart1, Tx_Buffer, 8);
}

void DebugTask(void const* argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    DebugData.Head = 0x55AA55AA;
    DebugData.Tail = 0xAA55AA55;

    while (1)
    {
        osDelayUntil(&PreviousWakeTime, DEBUG_TASK_UPDATE_TICK);

        // DebugData.Value[0] = Controller.Move.FB.Real;
        // DebugData.Value[1] = Controller.Move.LR.Real;
        // DebugData.Value[2] = FusionINS.Robot.Speed.FB;
        // DebugData.Value[3] = FusionINS.Robot.Speed.LR;
        // DebugData.Value[4] = -Inertial.GyroLPF[AZ].Output * Controller.Move.FB.Real;
        // DebugData.Value[5] = powf(Inertial.GyroLPF[AZ].Output, 2) * GIMBAL_BOARD_OFFSET_X;
        // DebugData.Value[0] = Inertial.Pitch;
        // DebugData.Value[1] = Controller.View.Pitch;
        // DebugData.Value[2] = Inertial.Gyro[AX];
        // DebugData.Value[3] = Gimbal.Pitch.PositionPID.Output;
        // DebugData.Value[4] = Gimbal.Pitch.Motor.Position.Real;
        // DebugData.Value[5] = Gimbal.Pitch.Motor.Speed.Real;

        Uart_Transmit();

        

        //HAL_UART_Transmit_DMA(&huart1, (uint8_t*)&DebugData, sizeof(DebugData));
        // CDC_Transmit_FS((uint8_t*)&DebugData, sizeof(DebugData));
    }
}
