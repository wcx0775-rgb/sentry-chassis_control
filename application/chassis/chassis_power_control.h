/**
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  * @file       chassis_power_control.h
  * @brief      底盘功率控制：电机建模恒功率限幅 + 超电缓冲能量管理
  * @note       结合两份参考：
  *             1. Motor-modeling-and-power-control-master（电机功率建模 + 恒功率电流限幅）
  *             2. beijixiong__shaobin_chassis（溪地超电 0x210/0x211 协议 + 缓冲能量管理）
  *             分工清晰，每个模块可单独开关、单独调试。
  *
  *             接入方式（见 chassis_omni.c）：
  *             - ChassisInit()          里调用 ChassisPowerCtrlInit();
  *             - ChassisConsole()       PID 算完后调用 ChassisPowerLimitApply();
  *             - ChassisPowerCtrlTask   周期调用 ChassisPowerCtrlUpdate();
  ******************************************************************************
  */
#ifndef CHASSIS_POWER_CONTROL_H
#define CHASSIS_POWER_CONTROL_H

#include "main.h"
#include "struct_typedef.h"
#include "referee.h"
#include "remote_control.h"
#include "user_lib.h"

/* ============================================================================
 * 总开关
 * ==========================================================================*/
#define POWER_CTRL_ENABLE               1   // 功率控制总开关
#define MOTOR_POWER_LIMIT_ENABLE        1   // 电机恒功率限幅
#define SUPERCAP_ENABLE                 0   // 超级电容使能
#define REFEREE_POWER_ENABLE            0   // 裁判系统功率使能
#define POWER_DEBUG_ENABLE              0   // VOFA 调试输出 

/* ============================================================================
 * 分工 1：功率预算
 * ==========================================================================*/
#define NO_REFEREE_MAX_POWER                100.0f    // 无裁判系统功率预算
#define REFEREE_FALLBACK_POWER              100.0f   // 裁判系统在线但数据异常时的兜底功率

/* ============================================================================
 * 分工 3：电机功率模型（系数来自参考 1 广工标定值，【必须按车重新标定】）
 *   模型：P_i = TORQUE_COEFFICIENT*I_i*rpm_i
 *             + POWER_COEF_SPEED_SQ*rpm_i^2
 *             + POWER_COEF_CURRENT_SQ*I_i^2
 *             + POWER_CONSTANT
 *   I_i  : 电机电流指令（DJI 单位，本车 PID 输出，范围 ±16000）
 *   rpm_i: 电机转子转速（rpm），由 fdb.vel(rad/s) 换算得到
 * ==========================================================================*/
#define TORQUE_COEFFICIENT              1.99688994e-6f 
#define POWER_COEF_SPEED_SQ             1.701e-07f
#define POWER_COEF_CURRENT_SQ           1.004e-06f
#define POWER_CONSTANT                  1.58f
#define MAX_MOTOR_CURRENT               16000.0f

/* ============================================================================
 * 分工 2：缓冲能量管理（裁判系统缓冲能量，目标 30J）
 * ==========================================================================*/
// #define BUFFER_ENERGY_TARGET                30.0f   // 缓冲能量目标值（J）
#define SUP_CAP_CHARGE_POWER                60.0f   // 超电固定充电功率 (W)
#define BUFFER_BURST_ON_ENERGY              60.0f   // 缓冲能量突发模式开关
#define BUFFER_BURST_OFF_ENERGY             30.0f   // 缓冲能量突发模式关开关
#define BURST_POWER                         30.0f   // 允许超出功率的大小

/* ============================================================================
 * 分工 2：超电参数（溪地恒功率控制板，CAN 0x210 设置功率 / 0x211 反馈）
 * ==========================================================================*/
#define SUP_CAP_CAN_PORT                     (1)     // 超电 CAN 端口
#define SUP_CAP_POWER_MIN                    (30.0f)   // 超电最小功率（W）              
#define SUP_CAP_POWER_MAX                    (120.0f) // 超电最大功率（W）
#define SUPERCAP_ASSIST_POWER                (80.0f)  // 超电给底盘的额外助力功率 (W)
#define CAP_VOLTAGE_MIN                      (10.0f)  // 超电压下限（V）
#define SUP_CAP_SEND_PERIOD_MS               (100)     // 超电功率发送周期（ms）

#define POWER_DEBUG_PERIOD_MS                10      // VOFA 调试输出周期 (ms)

/* 供电方式 */
typedef enum {
    POWER_SOURCE_BATTERY = 0,   // 纯电池供电（没接/禁用超电）
    POWER_SOURCE_SUPERCAP,      // 电池 + 超电
} PowerSource_e;

typedef struct{
    float max_power;
    float referee_power_limit;
    float buffer_energy;
    uint8_t burst_enabled;

    PowerSource_e power_source;
    float cap_voltage;
    float cap_input_power;

    float est_total_power;
    float power_scale;

    first_order_filter_type_t curr_filter[4];

    uint32_t sup_cap_send_tick; // 超电发送节流时间戳
    uint32_t debug_tick;        // 调试输出节流时间戳

} ChassisPowerCtrl_t;

extern ChassisPowerCtrl_t chassis_power_ctrl;

void ChassisPowerCtrlInit(void);

void ChassisPowerCtrlUpdate(void);

void ChassisPowerLimitApply(void);

#endif

