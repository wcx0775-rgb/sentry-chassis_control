#include "robot_param.h"
#if(CHASSIS_TYPE == CHASSIS_OMNI_WHEEL)
#include "chassis_omni.h"
#include "CAN_receive.h"
//#include "chassis.h"
#include "math.h"
#include "motor.h" 
#include "detect_task.h"
#include "user_lib.h"
#include "CAN_communication.h"
#include "VOFA.h"
#include "signal_generator.h"
#include "chassis_power_control.h"

Chassis_s chassis;
PID_t chassis_pid;

float chassis_wz_actual = 0.0f;
//static inline float wrap_to_pi(float angle)
//{
//    while (angle > M_PI)  angle -= 2.0f * M_PI;
//    while (angle < -M_PI) angle += 2.0f * M_PI;
//    return angle;
//} 
/* ============ 测试模式参数（正弦电流辨识用，按需改）============ */
// #define TEST_CURRENT_AMPLITUDE   300.0f   // 正弦电流振幅(单位)，
// #define TEST_CURRENT_OFFSET      0.0f      // 直流偏置(单位)，默认0
// #define TEST_CURRENT_PERIOD      10.0f      // 正弦周期(s) 

// #define TEST_SPEED_LIST   {0.0f, 50.0f, 100.0f, 150.0f, 200.0f, 250.0f, 300.0f,250.0f, 200.0f, 150.0f, 100.0f, 50.0f, 0.0f}
// #define TEST_SPEED_HOLD_MS  3000   // 每个速度保持 3 秒

#define TEST_CURRENT_LIST    {0.0f ,500.0f, 1000.0f,1500.0f, 1000.0f,500.0f, 0.0f}
#define TEST_CURRENT_HOLD_MS  5000   // 每个电流保持 5 秒

inline bool GetChassisSpinState(void)
{
    return chassis.spin_flag;
}

Chassis_s* GetChassisDataPointer(void)
{
    return &chassis;
}

/**
 * @brief          解析遥控器输入
 */
static void ParseRCInput(fp32 *vx, fp32 *vy)
{
    //摇杆输入
    *vx = fp32_deadline(chassis.rc->rc.ch[3], -CHASSIS_RC_DEADLINE, CHASSIS_RC_DEADLINE) / CHASSIS_RC_MAX_RANGE * chassis.max_speed;
    *vy = fp32_deadline(chassis.rc->rc.ch[2], -CHASSIS_RC_DEADLINE, CHASSIS_RC_DEADLINE) / CHASSIS_RC_MAX_RANGE * chassis.max_speed;

}

/**
 * @brief          坐标系转换：云台坐标系 -> 底盘坐标系
 */
static void CoordinateTransform(fp32 vx_gimbal, fp32 vy_gimbal, fp32 *vx_chassis, fp32 *vy_chassis)
{
    fp32 cos_yaw = cosf(chassis.yaw_delta);
    fp32 sin_yaw = sinf(chassis.yaw_delta);

    *vx_chassis = vx_gimbal * cos_yaw - vy_gimbal * sin_yaw;
    *vy_chassis = vx_gimbal * sin_yaw + vy_gimbal * cos_yaw;
}


/*-------------------- Init --------------------*/

/**
 * @brief          初始化
 * @param[in]      none
 * @retval         none
 */
void ChassisInit(void)
{
	//step1 获取所有所需变量指针
	chassis.rc = get_remote_control_point();
	
	//step2 PID数据清零，设置PID参数
	const static fp32 wheel_vel[3] = {KP_OMNI_VEL ,KI_OMNI_VEL ,KD_OMNI_VEL};
	for(int i = 0;i < 4; ++i)
	{
		// 速度环：I-PD + 梯形积分 + 积分分离 + 抗饱和
        PID_init_ex(&chassis_pid.wheel_velocity[i], PID_POSITION, wheel_vel, MAX_OUT_OMNI_VEL, MAX_IOUT_OMNI_VEL,
                    DERIVATIVE_ON_MEASUREMENT, INTEGRAL_TRAPEZOIDAL,  PID_FEATURE_INTEGRAL_SEPARATION | PID_FEATURE_ANTI_WINDUP);
        //设置高级参数
        PID_set_derivative_filter(&chassis_pid.wheel_velocity[i], 0.8f);    //设置微分滤波系数
        PID_set_integral_separation(&chassis_pid.wheel_velocity[i], 500.0f); //设置积分分离阈值
        PID_set_anti_windup(&chassis_pid.wheel_velocity[i], 0.5f);      //设置抗饱和系数
	}
	
	const static fp32 gimbal_follow[3]={KP_CHASSIS_FOLLOW_GIMBAL,KI_CHASSIS_FOLLOW_GIMBAL,KD_CHASSIS_FOLLOW_GIMBAL};
    PID_init_ex(&chassis_pid.follow, PID_POSITION, gimbal_follow, MAX_OUT_CHASSIS_FOLLOW_GIMBAL, MAX_IOUT_CHASSIS_FOLLOW_GIMBAL,
                DERIVATIVE_ON_MEASUREMENT, INTEGRAL_RECTANGULAR, PID_FEATURE_2DOF);

    PID_set_2dof(&chassis_pid.follow, 0.7f, 0.0f);          //设置二自由度PID参数
    PID_set_derivative_filter(&chassis_pid.follow, 0.7f);   //设置微分滤波系数

	
	//step3 初始化电机
	MotorInit(&chassis.wheel[0],WHEEL_1_ID ,WHEEL_1_CAN ,WHEEL_1_MOTOR_TYPE ,WHEEL_1_DIRECTION ,WHEEL_1_RATIO ,WHEEL_1_MODE);
	MotorInit(&chassis.wheel[1],WHEEL_2_ID ,WHEEL_2_CAN ,WHEEL_2_MOTOR_TYPE ,WHEEL_2_DIRECTION ,WHEEL_2_RATIO ,WHEEL_2_MODE);
	MotorInit(&chassis.wheel[2],WHEEL_3_ID ,WHEEL_3_CAN ,WHEEL_3_MOTOR_TYPE ,WHEEL_3_DIRECTION ,WHEEL_3_RATIO ,WHEEL_3_MODE);
	MotorInit(&chassis.wheel[3],WHEEL_4_ID ,WHEEL_4_CAN ,WHEEL_4_MOTOR_TYPE ,WHEEL_4_DIRECTION ,WHEEL_4_RATIO ,WHEEL_4_MODE);
	
	//step4 初始模式设置
	chassis.mode = CHASSIS_LOCK;
    chassis.last_mode = CHASSIS_LOCK;
	//step5 小陀螺模式初始值设置  汪辰旭2026.1.22
    chassis.shift_flag=false;
    chassis.shift_last_flag = false;
    chassis.spin_flag=false;
    //新增做系统辨识的标志位 2026.10.5 wcx
    chassis.test_flag = false;
	
    // 使用宏定义的速度限制
    chassis.max_speed = CHASSIS_MAX_SPEED;
    chassis.max_velocity = CHASSIS_MAX_VELOCITY;
    
	ChassisPowerCtrlInit();  // 功率控制初始化
}

/**
 * @brief          底盘异常处理
 * @param[in]      none
 * @retval         none
 */
void ChassisHandleException(void)
{
    // 1. 检测板间通信是否离线
    if (GetBoardCanOffline() && chassis.mode != CHASSIS_TEST)
    {
        chassis.mode = CHASSIS_LOCK;
        chassis.reference.vx = 0.0f;
        chassis.reference.vy = 0.0f;
        chassis.reference.wz = 0.0f;
        
        for(int i = 0; i < 4; ++i)
        {
            PID_clear(&chassis_pid.wheel_velocity[i]);
        }
        PID_clear(&chassis_pid.follow);
    }
    
    // 2. 检测底盘电机是否离线
    for(int i = 0; i < 4; ++i)
    {
        if (chassis.wheel[i].offline)
        {
            chassis.mode = CHASSIS_LOCK;
            chassis.reference.vx = 0.0f;
            chassis.reference.vy = 0.0f;
            chassis.reference.wz = 0.0f;
            
            for(int j = 0; j < 4; ++j)
            {
                chassis.wheel[j].set.curr = 0;
                PID_clear(&chassis_pid.wheel_velocity[j]);
            }
            break;
        }
    }
    
    // 3. 锁定或安全模式时清空跟随PID
    if ((chassis.mode == CHASSIS_LOCK || chassis.mode == CHASSIS_SINGLE) && 
        fabsf(chassis_pid.follow.out) != 0.0f)
    {
        PID_clear(&chassis_pid.follow);
    }

}


/**
 * @brief          底盘数据发布（重写weak函数）
 * @param[in]      none
 * @retval         none
 */
void ChassisPublish(void)
{
    static uint32_t last_send_tick = 0;
    if(HAL_GetTick() - last_send_tick < 100)
    {
        return;
    }
    last_send_tick = HAL_GetTick();
    //发送裁判系统数据
	CanSendRefereeDataToBoard(1,BoardC2,0);
	//发送底盘速度
	CanSendChassisFdbToBoard(1,BoardC2 ,0);
	//发送哨兵血量
	CanSendRefereeDataToBoard(1,BoardC2 ,1);
    //发送遥控器数据
	CanSendRcDataToBoard(1,BoardC2 ,0);
	//发送键鼠数据
	CanSendRcDataToBoard(1,BoardC2 ,1);
}



/*-------------------- Set mode --------------------*/

/**
 * @brief          设置模式
 * @param[in]      none
 * @retval         none
 */
void ChassisSetMode(void)
{
  
    if(switch_is_down(chassis.rc->rc.s[0]))
    {
        chassis.mode = CHASSIS_LOCK;
    }
    else if(switch_is_mid(chassis.rc->rc.s[0]))
    {
        // if(chassis.rc->rc.ch[4] > 300)
        // {
        //     chassis.mode = CHASSIS_SPIN;
        // }
        // else if(GetCanGimbalInitJudge())
        // {
        //     chassis.mode = CHASSIS_FOLLOW;
        // }
        // else
        // {
        //     chassis.mode = CHASSIS_SINGLE;
        // }    
        chassis.mode = CHASSIS_SINGLE;
        // chassis.mode = CHASSIS_TEST;
    }
    else if (switch_is_up(chassis.rc->rc.s[0]))
    {
        chassis.mode = CHASSIS_NAVI;
    }

}

/*-------------------- Observe --------------------*/

/**
 * @brief          更新状态量
 * @param[in]      none
 * @retval         none
 */
void ChassisObserver(void)
{
	for(int i = 0;i < 4;++i)
	{
		GetMotorMeasure(&chassis.wheel[i]);
        chassis.feedback[i] = chassis.wheel[i].fdb.vel;
	}
    chassis_wz_actual = -(chassis.feedback[0] + chassis.feedback[1] +
                        chassis.feedback[2] + chassis.feedback[3])
                      * WHEEL_RADIUS
                      / (4.0f * WHEEL_CENTER_DISTANCE * chassis.wheel[0].reduction_ratio);

	float yaw_total_angle = GetCanGimbalYawMotorPos();
    chassis.yaw_delta = atan2f(sinf(yaw_total_angle), cosf(yaw_total_angle));
	
	chassis.shift_last_flag = chassis.shift_flag;
    chassis.shift_flag  = chassis.rc->key.v & KEY_PRESSED_OFFSET_SHIFT;
    
    if (chassis.shift_flag == true && chassis.shift_last_flag == false)
    {
        chassis.spin_flag = !chassis.spin_flag;
    }
    
	
	chassis.last_mode = chassis.mode;
}
/*-------------------- Reference --------------------*/

/**
 * @brief          更新目标量
 * @param[in]      none
 * @retval         none
 */
void ChassisReference(void)
{
	
	if(chassis.mode == CHASSIS_LOCK)
	{
		chassis.reference.vx = 0;
		chassis.reference.vy = 0;
		chassis.reference.wz = 0;
	}
	else if(chassis.mode == CHASSIS_SINGLE)
	{
		ParseRCInput(&chassis.reference.vx, &chassis.reference.vy);
        chassis.reference.wz = fp32_deadline(chassis.rc->rc.ch[0], -CHASSIS_RC_DEADLINE, CHASSIS_RC_DEADLINE) / CHASSIS_RC_MAX_RANGE * chassis.max_velocity;
	
	}
	else if(chassis.mode == CHASSIS_FOLLOW)
	{
		ParseRCInput(&chassis.reference_rc.vx, &chassis.reference_rc.vy);
        CoordinateTransform(chassis.reference_rc.vx, chassis.reference_rc.vy,
                            &chassis.reference.vx, &chassis.reference.vy);
        //跟随pid 
        fp32 wz_pid = PID_calc(&chassis_pid.follow, 0.0f, chassis.yaw_delta);
        if (wz_pid > chassis.max_velocity) wz_pid = chassis.max_velocity;
        if (wz_pid < -chassis.max_velocity) wz_pid = -chassis.max_velocity;
        chassis.reference.wz = wz_pid;
	}
	else if (chassis.mode == CHASSIS_SPIN)
	{  

        ParseRCInput(&chassis.reference_rc.vx, &chassis.reference_rc.vy);
        CoordinateTransform(chassis.reference_rc.vx, chassis.reference_rc.vy,
                            &chassis.reference.vx, &chassis.reference.vy);
            
         // 小陀螺：恒定旋转速度 + 一阶滤波
         fp32 target_wz = CHASSIS_SPIN_SPEED;
         chassis.reference.wz = 0.98f * chassis.reference.wz + 0.02f * target_wz;

	}
	else if(chassis.mode == CHASSIS_NAVI)
	{
		// 1. 获取上位机算好的绝对速度指令
        float navi_vx = GetCanNaviVx();
        float navi_vy = GetCanNaviVy();
        float navi_wz = GetCanNaviVz();
		
		// 2. 坐标系旋转投影运算 (将云台坐标系速度映射到底盘麦轮坐标系)
        CoordinateTransform(navi_vx, navi_vy, 
                                   &chassis.reference.vx, &chassis.reference.vy);
        chassis.reference.wz = navi_wz;
	}
	else if(chassis.mode == CHASSIS_GIMBAL_FRONT)
	{
		ParseRCInput(&chassis.reference_rc.vx, &chassis.reference_rc.vy);
        CoordinateTransform(chassis.reference_rc.vx, chassis.reference_rc.vy,
                               &chassis.reference.vx, &chassis.reference.vy);
        chassis.reference.wz = 0.0f;
	}
    
}
/*-------------------- Console --------------------*/

/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
void ChassisConsole(void)
{
    static uint32_t debug_send_tick = 0;
    if(HAL_GetTick() - debug_send_tick >= 10)
    {
        debug_send_tick = HAL_GetTick();
        Chassis_s *p_chassis = GetChassisDataPointer();
        first_order_filter_cali(&chassis_power_ctrl.curr_filter[0], chassis.wheel[0].fdb.curr);
        JustFloat(chassis.wheel[0].fdb.vel, chassis_power_ctrl.curr_filter[0].out, chassis.wheel[0].set.curr, (float)power_meter.current_ma);
    }
    if (chassis.mode == CHASSIS_TEST)
    {
        //  fp32 test_speed = GenerateSinWave(TEST_CURRENT_AMPLITUDE, TEST_CURRENT_OFFSET, TEST_CURRENT_PERIOD);

        // static const float speed_list[] = TEST_SPEED_LIST;
        // static const int   speed_num = sizeof(speed_list) / sizeof(speed_list[0]);
        // static int         step_index = 0;
        // static uint32_t    step_tick = 0;

        // // 每 3 秒切换到下一个速度
        // if (HAL_GetTick() - step_tick >= TEST_SPEED_HOLD_MS)
        // {
        //     step_tick = HAL_GetTick();
        //     step_index = (step_index + 1) % speed_num;
        // }

        // float target_speed = speed_list[step_index];

        // for (int i = 0; i < 4; ++i)
        // {
        //     chassis.set[i] = target_speed;   // 目标速度（rad/s）
        //     // 速度环 PID 闭环算出电流
        //     chassis.wheel[i].set.curr = PID_calc(&chassis_pid.wheel_velocity[i],
        //                                         chassis.feedback[i],
        //                                         chassis.set[i]);
        // }
        // return;
        static const float current_list[] = TEST_CURRENT_LIST;
        static const int   current_num = sizeof(current_list) / sizeof(current_list[0]);
        static int         step_index = 0;
        static uint32_t    step_tick = 0;

        if (HAL_GetTick() - step_tick >= TEST_CURRENT_HOLD_MS)
        {
            step_tick = HAL_GetTick();
            step_index = (step_index + 1) % current_num;
        }

        float target_current = current_list[step_index];

        for (int i = 0; i < 4; ++i)
        {
            chassis.wheel[i].set.curr = target_current;   // 开环恒定电流，不做速度环
        }
        return;
    }

	chassis.set[0] = ((1.0 / sqrt(2))*(  chassis.reference.vx - chassis.reference.vy ) - WHEEL_CENTER_DISTANCE * chassis.reference.wz) / WHEEL_RADIUS * chassis.wheel[0].reduction_ratio;
    chassis.set[1] = ((1.0 / sqrt(2))*(  chassis.reference.vx + chassis.reference.vy ) - WHEEL_CENTER_DISTANCE * chassis.reference.wz) / WHEEL_RADIUS * chassis.wheel[1].reduction_ratio;
    chassis.set[2] = ((1.0 / sqrt(2))*( -chassis.reference.vx + chassis.reference.vy ) - WHEEL_CENTER_DISTANCE * chassis.reference.wz) / WHEEL_RADIUS * chassis.wheel[2].reduction_ratio;
    chassis.set[3] = ((1.0 / sqrt(2))*( -chassis.reference.vx - chassis.reference.vy ) - WHEEL_CENTER_DISTANCE * chassis.reference.wz) / WHEEL_RADIUS * chassis.wheel[3].reduction_ratio; 

	for(int i = 0;i < 4;++i)
	{
		chassis.wheel[i].set.curr = PID_calc(&chassis_pid.wheel_velocity[i],chassis.feedback[i],chassis.set[i]);
	}
	
    ChassisPowerLimitApply();  // 功率限制控制
//	if(chassis.rc->key.v & KEY_PRESSED_OFFSET_F && !chassis.f_flag)
//	{
//		if(chassis.sc_flag)
//		{
//			chassis.sc_flag = 0;
//		}
//		else
//		{
//			chassis.sc_flag = 1;
//		}
//	}
//	chassis.f_flag = chassis.rc->key.v & KEY_PRESSED_OFFSET_F;
	//VOFA调试
//	JustFloat(chassis.set[1],chassis.feedback[1],0,0);
    // 打印 wheel[0]：电流指令(u) + 速度反馈(y)，给 MATLAB 辨识传递函数用
    
    
}

/*-------------------- Cmd --------------------*/

/**
 * @brief          发送控制量
 * @param[in]      none
 * @retval         none
 */
void ChassisSendCmd(void)
{
	CanCmdDjiMotor(CHASSIS_CAN,CHASSIS_STDID,chassis.wheel[3].set.curr,chassis.wheel[0].set.curr,chassis.wheel[1].set.curr,chassis.wheel[2].set.curr);
}

#endif

