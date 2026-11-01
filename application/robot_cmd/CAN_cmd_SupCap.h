/**
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  * @file       CAN_cmd_SupCap.h
  * @brief      通过 CAN 控制溪地超级电容（恒功率控制板）
  * @note       协议（低位在前，小端）：
  *             设置功率 ID=0x210，数据[低8位, 高8位]，范围 3000~13000（对应 30W~130W）
  *             反馈功率 ID=0x211（低位在前，已在 CAN_receive.c 中解析）
  ******************************************************************************
  */
#ifndef CAN_CMD_SUPCAP_H
#define CAN_CMD_SUPCAP_H

#include "bsp_can.h"
#include "struct_typedef.h"
#include "SupCap.h"

/**
 * @brief  通过 CAN 发送超电功率控制指令
 * @param  can   CAN 口（溪地超电使用 CAN1）
 * @param  power 功率（单位 0.01W，范围 3000~13000）
 */
void CanCmdSupCap(uint8_t can, int16_t power);

/**
 * @brief  设置超电功率（单位：瓦）
 * @param  can        CAN 口（溪地超电使用 CAN1）
 * @param  power_watt 功率（单位 W，范围 30~130）
 */
void CanCmdSupCapSetPower(uint8_t can, float power_watt);

#endif


