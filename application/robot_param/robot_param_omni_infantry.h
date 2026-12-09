/**
  * @file       robot_param_omni_infantry.h
  * @brief      这里是全向轮步兵机器人参数配置文件，包括物理参数、PID参数等
  * @history
  *  Version    Date            Author          Modification
  *  V1.1.0     2024-11-3     Harry_Wong        1. 完成云台所有基本控制
  *  V1.1.1     2025-1-15     CJH               1. 完成射击基本功能
  *  V1.1.2     2025-11-05    CJH               1. 完成底盘基本功能
  *                                             2. 完善参数   
  */

#ifndef INCLUDED_ROBOT_PARAM_H
#define INCLUDED_ROBOT_PARAM_H
#include "robot_typedef.h"

#define CHASSIS_TYPE CHASSIS_OMNI_WHEEL         // 选择底盘类型
#define GIMBAL_TYPE GIMBAL_YAW_PITCH_DIRECT      // 选择云台类型
#define SHOOT_TYPE SHOOT_FRIC_TRIGGER            // 选择发射机构类型
#define CONTROL_TYPE CHASSIS_AND_GIMBAL          // 选择控制类型
#define MECHANICAL_ARM_TYPE MECHANICAL_ARM_NONE  //选择机械臂类型

/*-------------------- Chassis --------------------*/
//physical parameters ---------------------
#define WHEEL_RADIUS (0.079f)            //(m)轮子半径
#define WHEEL_CENTER_DISTANCE (0.235f)  //(m)轮子到车的距离         

//motor parameters ---------------------
//底盘电流发送参数
#define CHASSIS_CAN (2)
#define CHASSIS_STDID (0x200)

//电机ID ---------------------
#define WHEEL_1_ID (2)
#define WHEEL_2_ID (3)
#define WHEEL_3_ID (4)
#define WHEEL_4_ID (1)

//电机CAN ---------------------
#define WHEEL_1_CAN (2)
#define WHEEL_2_CAN (2)
#define WHEEL_3_CAN (2)
#define WHEEL_4_CAN (2)

//电机种类
#define WHEEL_1_MOTOR_TYPE ((MotorType_e)DJI_M3508)
#define WHEEL_2_MOTOR_TYPE ((MotorType_e)DJI_M3508)
#define WHEEL_3_MOTOR_TYPE ((MotorType_e)DJI_M3508)
#define WHEEL_4_MOTOR_TYPE ((MotorType_e)DJI_M3508)

//电机方向
#define WHEEL_1_DIRECTION (1)
#define WHEEL_2_DIRECTION (1)
#define WHEEL_3_DIRECTION (-1)
#define WHEEL_4_DIRECTION (-1)

//电机减速比
#define WHEEL_1_RATIO (268/17)
#define WHEEL_2_RATIO (268/17)
#define WHEEL_3_RATIO (268/17)
#define WHEEL_4_RATIO (268/17)

//电机模式
#define WHEEL_1_MODE (0)
#define WHEEL_2_MODE (0)
#define WHEEL_3_MODE (0)
#define WHEEL_4_MODE (0)

//PID parameters ---------------------
//驱动轮速度环PID参数
#define KP_OMNI_VEL (320.0f)//45
#define KI_OMNI_VEL (0.0f)//0.08
#define KD_OMNI_VEL (0.0f)//0/8
#define MAX_IOUT_OMNI_VEL (1000.0f)
#define MAX_OUT_OMNI_VEL (16000.0f)

//云台跟随角度环PID参数
#define KP_CHASSIS_FOLLOW_GIMBAL (9.0f)//9
#define KI_CHASSIS_FOLLOW_GIMBAL (0.0f)//0
#define KD_CHASSIS_FOLLOW_GIMBAL (0.5f)//0.3
#define MAX_IOUT_CHASSIS_FOLLOW_GIMBAL (0.0f)//0
#define MAX_OUT_CHASSIS_FOLLOW_GIMBAL (5.0f)//9

//RC parametes ---------------------
//遥控器相关参数
#define CHASSIS_RC_DEADLINE (5.0f)      // 摇杆死区
#define CHASSIS_RC_MAX_RANGE (660.0f)   //遥控器最大量程
// #define CHASSIS_RC_MAX_SPEED (2.5f)     //最大速度(m/s)
// #define CHASSIS_RC_MAX_VELOCITY (2.0f)  //最大角速度(rad/s) 仅用于无云台模式
#define CHASSIS_SPIN_SPEED (2.0f)       //小陀螺角速度(rad/s)
#define CHASSIS_MAX_SPEED (2.5f)           // 最大平移速度(m/s) 
#define CHASSIS_MAX_VELOCITY (10.0f)        // 最大旋转角速度(rad/s)



/*ECD parameters------------*/
//电机反馈码盘值范围
#define HALF_ECD_RANGE              4096
#define ECD_RANGE                   8191

//电机rpm 变化成 旋转速度的比例
#define MOTOR_RPM_TO_SPEED          0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE          0.000021305288720633905968306772076277f
#define FULL_COUNT                  18

/*BLOCK&REVERSE parameters------------*/

//初版   看门狗防堵转
#define BLOCK_TRIGGER_SPEED         5.0f
#define BLOCK_TIME                  1000
#define REVERSE_TIME                1250
#define REVERSE_SPEED               (-20.0f)


#endif /* INCLUDED_ROBOT_PARAM_H */
