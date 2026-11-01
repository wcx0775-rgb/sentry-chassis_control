#include "CAN_communication.h"

#include "bsp_can.h"
#include "can_typedef.h"
#include "string.h"
#include "user_lib.h"
#include "referee.h"
#include "chassis_omni.h"

static CanCtrlData_s CAN_CTRL_DATA = {
	.tx_header.IDE = CAN_ID_STD,
	.tx_header.RTR = CAN_RTR_DATA,
	.tx_header.DLC = 8,
};

static CanBoardCommunicate_t SEND_CBC;

/*-------------------- Private functions --------------------*/
// 板间通信

/**
 * @brief          发送数据
 * @param[in]      hcan CAN句柄
 * @param[in]      std_id 数据包ID
 * @param[in]      data 包含8个字节的数据的指针
 * @retval         none
 */
static void SendData(uint8_t can, uint16_t std_id, uint8_t * data)
{
	if(can == 1)
		CAN_CTRL_DATA.hcan = &hcan1;
	else if(can == 2)
		CAN_CTRL_DATA.hcan = &hcan2;
	else 
		return;
	
	CAN_CTRL_DATA.tx_header.StdId = std_id;
	
	memcpy(CAN_CTRL_DATA.tx_data, data, 8);
	
	CAN_SendTxMessage(&CAN_CTRL_DATA);
}

/*-------------------- Public functions --------------------*/

void CanSendRcDataToBoard(uint8_t can, uint16_t target_id,uint16_t index)
{
	uint16_t std_id = CAN_STD_ID_PACK_BASE | CAN_STD_ID_Rc << TYPE_ID_OFFSET |
					  (target_id << TARGET_ID_OFFSET) | index;
	
	const RC_ctrl_t * rc_ctrl = get_remote_control_point();
	
	if(index == 0)
	{
		// 发送遥控器数据
		bool offline = GetRcOffline();
		uint16_t ch[5];
        ch[0] = rc_ctrl->rc.ch[0] + RC_CH_VALUE_OFFSET;
        ch[1] = rc_ctrl->rc.ch[1] + RC_CH_VALUE_OFFSET;
        ch[2] = rc_ctrl->rc.ch[2] + RC_CH_VALUE_OFFSET;
        ch[3] = rc_ctrl->rc.ch[3] + RC_CH_VALUE_OFFSET;
        ch[4] = rc_ctrl->rc.ch[4] + RC_CH_VALUE_OFFSET;
		
		SEND_CBC.rc_data.rc.packed.ch0 = ch[0];
        SEND_CBC.rc_data.rc.packed.ch1 = ch[1];
        SEND_CBC.rc_data.rc.packed.ch2 = ch[2];
        SEND_CBC.rc_data.rc.packed.ch3 = ch[3];
        SEND_CBC.rc_data.rc.packed.ch4 = ch[4];
        SEND_CBC.rc_data.rc.packed.s0 = rc_ctrl->rc.s[0];
        SEND_CBC.rc_data.rc.packed.s1 = rc_ctrl->rc.s[1];
        SEND_CBC.rc_data.rc.packed.offline = offline;
		
		SendData(can, std_id, SEND_CBC.rc_data.rc.raw.data);
	}
	else if(index == 1)
	{
		// 键鼠数据（经过压缩）
		SEND_CBC.rc_data.km.packed.mouse_x = rc_ctrl->mouse.x >> 1;
        SEND_CBC.rc_data.km.packed.mouse_y = rc_ctrl->mouse.y >> 1;
        SEND_CBC.rc_data.km.packed.mouse_z = rc_ctrl->mouse.z;
        SEND_CBC.rc_data.km.packed.mouse_press_l = rc_ctrl->mouse.press_l;
        SEND_CBC.rc_data.km.packed.mouse_press_r = rc_ctrl->mouse.press_r;
        SEND_CBC.rc_data.km.packed.key = rc_ctrl->key.v;
		
		SendData(can, std_id, SEND_CBC.rc_data.km.raw.data);
	}
}

void CanSendGimbalDataToBoard(uint8_t can, uint16_t target_id, uint16_t index)
{
//	uint16_t std_id = CAN_STD_ID_PACK_BASE | CAN_STD_ID_Gimbal << TYPE_ID_OFFSET |
//					  (target_id << TARGET_ID_OFFSET) | index;
	
//	float delta_yaw_mid = GetGimbalDeltaYawMid();

}

void CanSendRefereeDataToBoard(uint8_t can, uint16_t target_id, uint16_t index)
{
    // 根据你的通信协议打包标准帧ID
    uint16_t std_id = CAN_STD_ID_PACK_BASE | CAN_STD_ID_Referee << TYPE_ID_OFFSET |
                      (target_id << TARGET_ID_OFFSET) | (index & 0x07);

    uint16_t heat_limit = 0;
    uint16_t heat = 0;

    switch(index) 
    {
		case 0:
		{
			// 调取裁判系统解析好的热量接口
			get_shoot_heat0_limit_and_heat0(&heat_limit, &heat);
			
			// 装填数据(比赛状态)
			SEND_CBC.referee_data.frame0.packed.heat_limit = heat_limit;
			SEND_CBC.referee_data.frame0.packed.heat = heat;
			SEND_CBC.referee_data.frame0.packed.robot_id = robot_status.robot_id;
            SEND_CBC.referee_data.frame0.packed.game_progress = game_status.game_progress;
            SEND_CBC.referee_data.frame0.packed.stage_remain_time = game_status.stage_remain_time;
			// 发送CAN包
			SendData(can, std_id, SEND_CBC.referee_data.frame0.data);
		}break;
        case 1:
		{
			SEND_CBC.referee_data.frame1.packed.current_HP = robot_status.current_HP;
            SEND_CBC.referee_data.frame1.packed.maximum_HP = robot_status.maximum_HP;
            SEND_CBC.referee_data.frame1.packed.chassis_power_limit = robot_status.chassis_power_limit;
            SEND_CBC.referee_data.frame1.packed.power_shooter_out = robot_status.power_management_shooter_output;
            SEND_CBC.referee_data.frame1.packed.winner = game_result.winner;
            SendData(can, std_id, SEND_CBC.referee_data.frame1.data);
		}break;
		case 2:
		{
			SEND_CBC.referee_data.frame2.packed.x = game_robot_pos_t.x;
            SEND_CBC.referee_data.frame2.packed.y = game_robot_pos_t.y;
            SendData(can, std_id, SEND_CBC.referee_data.frame2.data);
		}break;
		case 3: 
		{
            SEND_CBC.referee_data.frame3.packed.angle = game_robot_pos_t.angle;
            SEND_CBC.referee_data.frame3.packed.recovery_buff = buff_musk_t.recovery_buff;
            SEND_CBC.referee_data.frame3.packed.cooling_buff = buff_musk_t.cooling_buff;
            SEND_CBC.referee_data.frame3.packed.attack_buff = buff_musk_t.attack_buff;
            SendData(can, std_id, SEND_CBC.referee_data.frame3.data);
        } break;
		 case 4: {
            SEND_CBC.referee_data.frame4.packed.r1 = game_robot_HP.red_1_robot_HP;
            SEND_CBC.referee_data.frame4.packed.r2 = game_robot_HP.red_2_robot_HP;
            SEND_CBC.referee_data.frame4.packed.r3 = game_robot_HP.red_3_robot_HP;
            SEND_CBC.referee_data.frame4.packed.r4 = game_robot_HP.red_4_robot_HP;
            SendData(can, std_id, SEND_CBC.referee_data.frame4.data);
        } break;

        case 5: {
            SEND_CBC.referee_data.frame5.packed.r5 = game_robot_HP.red_5_robot_HP;
            SEND_CBC.referee_data.frame5.packed.r7 = game_robot_HP.red_7_robot_HP;
            SEND_CBC.referee_data.frame5.packed.out = game_robot_HP.red_outpost_HP;
            SEND_CBC.referee_data.frame5.packed.base = game_robot_HP.red_base_HP;
            SendData(can, std_id, SEND_CBC.referee_data.frame5.data);
        } break;

        case 6: {
            SEND_CBC.referee_data.frame6.packed.b1 = game_robot_HP.blue_1_robot_HP;
            SEND_CBC.referee_data.frame6.packed.b2 = game_robot_HP.blue_2_robot_HP;
            SEND_CBC.referee_data.frame6.packed.b3 = game_robot_HP.blue_3_robot_HP;
            SEND_CBC.referee_data.frame6.packed.b4 = game_robot_HP.blue_4_robot_HP;
            SendData(can, std_id, SEND_CBC.referee_data.frame6.data);
        } break;

        case 7: {
            SEND_CBC.referee_data.frame7.packed.b5 = game_robot_HP.blue_5_robot_HP;
            SEND_CBC.referee_data.frame7.packed.b7 = game_robot_HP.blue_7_robot_HP;
            SEND_CBC.referee_data.frame7.packed.out = game_robot_HP.blue_outpost_HP;
            SEND_CBC.referee_data.frame7.packed.base = game_robot_HP.blue_base_HP;
            SendData(can, std_id, SEND_CBC.referee_data.frame7.data);
        } break;
    }
}
/**
 * @brief 将底盘最终算好的参考速度回传给上板
 */
void CanSendChassisFdbToBoard(uint8_t can, uint16_t target_id,uint16_t index)
{
    uint16_t std_id = CAN_STD_ID_PACK_BASE | (CAN_STD_ID_Chassis_Fdb << TYPE_ID_OFFSET) |
                      (target_id << TARGET_ID_OFFSET) | index;

    // 获取底盘数据指针
    Chassis_s* p_chassis = GetChassisDataPointer();

    // 依然是乘 1000 变 int16_t 压缩
    SEND_CBC.chassis_fdb_data.speed.packed.vx = (int16_t)(p_chassis->reference.vx * 1000.0f);
    SEND_CBC.chassis_fdb_data.speed.packed.vy = (int16_t)(p_chassis->reference.vy * 1000.0f);
    SEND_CBC.chassis_fdb_data.speed.packed.wz = (int16_t)(p_chassis->reference.wz * 1000.0f);

    SendData(can, std_id, SEND_CBC.chassis_fdb_data.speed.raw.data);
}


