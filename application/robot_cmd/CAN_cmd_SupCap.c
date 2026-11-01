/**
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  * @file       CAN_cmd_SupCap.c
  * @brief      通过 CAN 控制溪地超级电容（恒功率控制板）
  * @note       设置功率报文（低位在前，小端）：
  *             ID   = 0x210
  *             数据 = [功率低8位, 功率高8位]
  *             范围 = 3000~13000（对应 30W~130W），步进 0.01W
  ******************************************************************************
  */
#include "CAN_cmd_SupCap.h"

#include "stm32f4xx_hal.h"

#define SUP_CAP_POWER_STDID         0x210
#define SUP_CAP_POWER_RAW_MIN       3000
#define SUP_CAP_POWER_RAW_MAX       13000

static CanCtrlData_s SUP_CAP_CAN_CTRL = {
    .tx_header.IDE = CAN_ID_STD,
    .tx_header.RTR = CAN_RTR_DATA,
    .tx_header.DLC = 2,
};


/**
 * @brief  通过 CAN 发送超电功率控制指令
 * @param  can   CAN 口（溪地超电使用 CAN1）
 * @param  power 功率（单位 0.01W，范围 3000~13000）
 */
void CanCmdSupCap(uint8_t can, int16_t power)
{
    hcan_t *hcan = NULL;

    if(can == 1)
    {
        hcan = &hcan1;
    }
    else if(can == 2)
    {
        hcan = &hcan2;
    }
    else
    {
        return;
    }

    if(power < SUP_CAP_POWER_RAW_MIN)
    {
        power = SUP_CAP_POWER_RAW_MIN;
    }
    else if(power > SUP_CAP_POWER_RAW_MAX)
    {
        power = SUP_CAP_POWER_RAW_MAX;
    }

    SUP_CAP_CAN_CTRL.hcan = hcan;
    SUP_CAP_CAN_CTRL.tx_header.StdId = SUP_CAP_POWER_STDID;

    SUP_CAP_CAN_CTRL.tx_data[0] = (uint8_t)(power & 0xFF);
    SUP_CAP_CAN_CTRL.tx_data[1] = (uint8_t)((power >> 8) & 0xFF);

    CAN_SendTxMessage(&SUP_CAP_CAN_CTRL);
}

/**
 * @brief  设置超电功率（单位：瓦）
 * @param  can        CAN 口（溪地超电使用 CAN1）
 * @param  power_watt 功率（单位 W，范围 30~130）
 */
void CanCmdSupCapSetPower(uint8_t can, float power_watt)
{
    CanCmdSupCap(can, (int16_t)(power_watt * 100.0f));
}

