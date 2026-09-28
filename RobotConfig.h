#ifndef _ROBOT_CONFIG_H_
#define _ROBOT_CONFIG_H_

#include "stdint.h"

// 以下参数未注明单位者 均采用国际单位制

#define ROBOT_NAME "hero"
enum RobotNumber
{
    ROBOT_NUMBER_HERO = 1,
    ROBOT_NUMBER_ENGINEER = 2,
    ROBOT_NUMBER_INFANTRY3 = 3,
    ROBOT_NUMBER_INFANTRY4 = 4,
    ROBOT_NUMBER_INFANTRY5 = 5,
    ROBOT_NUMBER_DRONE = 6,
    ROBOT_NUMBER_SENTRY = 7,
};
#define ROBOT_NUMBER ROBOT_NUMBER_HERO

#define WHEEL_RADIUS (0.075f)
#define MECANUM_RADIUS (0.275f) // 麦轮轮组外接圆半径
#define ROBOT_WEIGHT (30)       // 机器人重量 用于动能回收时计算动能

#define GIMBAL_BOARD_OFFSET_X (0.06f)  // 云台C板到云台轴心的*水平前后向*距离 靠前为正值
#define GIMBAL_BOARD_OFFSET_Y (0)      // 云台C板到云台轴心的*水平左右向*距离 靠左为正值
#define GIMBAL_BOARD_OFFSET_Z (0.055f) // 云台C板到云台轴心的*垂直*距离 靠上为正值

#define CHASSIS_SPEED (2.5f)
#define CHASSIS_MOTOR_MAX_RPM (6500)           // rpm
#define CHASSIS_SPIN_SPEED (360.f)             // deg/s
#define CHASSIS_SLIDE_CONSTRAIN_INTERVAL (1.f) // 打滑抑制速度区间 轮速设定值不会超过观测值±此值
#define CHASSIS_SPEED_RAMP (3.f)               // 加速度

#define RC_VTM_Switch_PAD_CTRL 0
#define RC_VTM_Switch_COMPUTER_CTRL 2
#define RC_VTM_Switch_DISABLE_CTRL 1

#define RC_DBUS_S2_PAD_CTRL 1
#define RC_DBUS_S2_COMPUTER_CTRL 2
#define RC_DBUS_S2_DISABLE_CTRL 3

#define PITCH_INIT_ENCODER (6860)
#define PITCH_MAX_ENCODER (PITCH_INIT_ENCODER + 780)
#define PITCH_MIN_ENCODER (PITCH_INIT_ENCODER - 530)

#define PITCH_DEGREE_TO_ENCODER(enc) ((float)enc / 360.f * 8192.f + PITCH_INIT_ENCODER)
#define PITCH_ENCODER_TO_DEGREE(enc) (((float)enc - PITCH_INIT_ENCODER) / 8192.f * 360.f)
#define PITCH_INIT_DEGREE PITCH_ENCODER_TO_DEGREE(PITCH_INIT_ENCODER)
#define PITCH_MAX_DEGREE PITCH_ENCODER_TO_DEGREE(PITCH_MAX_ENCODER)
#define PITCH_MIN_DEGREE PITCH_ENCODER_TO_DEGREE(PITCH_MIN_ENCODER)

#define YAW_INIT_ENCODER (2124) // 对应Yaw轴电机编码器数值

#define PITCH_SENSITY_MOUSE (0.05f)
#define YAW_SENSITY_MOUSE (0.05f)
#define YAW_SENSITY_PAD (120.f)     // deg/s

#define FEEDING_AMMO_PER_TURN 6 // 拨弹盘每圈弹量
#define SHOOTING_FREQ 1         // 射击频率

#define VISION_CHASSIS_SPEED_SCALE 0.8f // 视觉预瞄的速度补偿系数 具体见Vision_PathPreview

// 0x1:
// DBUS链路
#define BOARD_COMM_DBUS_PAD_CANID   0x010
#define BOARD_COMM_DBUS_MOUSE_CANID 0x011
#define BOARD_COMM_DBUS_KEY_CANID   0x012
// 图传链路
#define BOARD_COMM_VTM_MOUSE_CANID  0x013
#define BOARD_COMM_VTM_KEY_CANID    0x014
#define BOARD_COMM_VTM_Pad_CANID    0x015
// 视觉自瞄链路
#define BOARD_COMM_RC_VISION_MOUSE_CANID 0x016
#define BOARD_COMM_RC_VISION_KEY_CANID   0x017
// SBUS链路
#define BOARD_COMM_SBUS_RAW1_CANID 0x018
#define BOARD_COMM_SBUS_RAW2_CANID 0x019
#define BOARD_COMM_SBUS_RAW3_CANID 0x01A

// 0x2:
// YAW电流转发
#define BOARD_COMM_GIMBAL_YAW_OUTPUT_CANID 0x020
#define BOARD_COMM_CHASSIS_YAWDATA_CANID 0X021
// 0x3:
// 状态机、错误标志
#define BOARD_COMM_CHASSIS_ERROR_CANID      0x030
#define BOARD_COMM_CHASSIS_STATE_CANID      0x031
#define BOARD_COMM_GIMBAL_ERROR_CANID       0x032
#define BOARD_COMM_GIMBAL_STATE_CANID       0x033
#define BOARD_COMM_GIMBAL_SHOOTING_CANID    0x034
#define BOARD_COMM_CHASSIS_SHOOTING_CANID   0x035
// 0x4:
// 反馈、UI
#define BOARD_COMM_CHASSIS_ODOMETER_SPEED_CANID     0x40
#define BOARD_COMM_GIMBAL_FUSION_INS_SPEED_CANID    0x41
#define BOARD_COMM_GIMBAL_DEBUGDATA_CANID           0x43

#define BOARF_COMM_GIMBAL_UIDATA_CANID              0X45

#define REFEREE_CAN_MAX_LEN 192
#define REFEREE_CAN_MAX_PACKET (REFEREE_CAN_MAX_LEN / 8)                             // 假设最多分24包(8字节×24=192)
#define REFEREE_CAN_BUF1_BASE_ID 0x300                                               // 发送端起始ID，与发送端约定
#define REFEREE_CAN_BUF2_BASE_ID (REFEREE_CAN_BUF1_BASE_ID + REFEREE_CAN_MAX_PACKET) // 发送端起始ID，与发送端约定

#define ERR_CHASSIS_INERTIAL_INIT (1 << 0)
#define ERR_CHASSIS_OTHER (1 << 15)
#define ERR_GIMBAL_INERTIAL_INIT (1 << 0 << 16)
#define ERR_GIMBAL_INERTIACALI_INIT (1 << 1 << 16)  //云台惯量初始化
#define ERR_GIMBAL_OTHER (1 << 15 << 16)

// 新增错误标志 与Daemon.Errorflag传的不一样
#define ERR_FEEDER_STUCK (1 << 1)         // 第1位：拨盘卡弹
#define ERR_FEEDER_FATAL_FAILURE (1 << 2) // 第2位：拨盘反转失败
#define CLEAR_FATAL_ERROR (1 << 3)        // 第3位：反转成功 清除严重错误

#endif
