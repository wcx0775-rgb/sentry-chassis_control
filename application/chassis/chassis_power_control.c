/**
  ****************************(C) COPYRIGHT 2026 Polarbear****************************
  * @file       chassis_power_control.c
  * @brief      底盘功率控制实现（电机建模恒功率限幅 + 超电缓冲能量管理）
  * @note       分工：
  *             分工 1  PowerBudgetUpdate()    —— 功率预算（裁判系统/无裁判系统）
  *             分工 2  SuperCapUpdate()       —— 超电缓冲能量管理
  *             分工 3  EstimateMotorPower()   —— 电机功率建模
  *             分工 4  LimitMotorCurrent()    —— 恒功率电流限幅（二次方程）
  *             分工 5  PowerDebugOutput()     —— VOFA 调试输出
  *             快路径 ChassisPowerLimitApply() 在底盘控制循环内同步调用（分工 3/4），
  *             慢路径 ChassisPowerCtrlUpdate() 在独立任务内周期调用（分工 1/2/5）。
  ******************************************************************************
  */
#include "chassis_power_control.h"
#include "chassis_omni.h"
#include "VOFA.h"
#include "CAN_cmd_SupCap.h"
#include "CAN_receive.h"

ChassisPowerCtrl_t chassis_power_ctrl;

static SupCap_s sup_cap;

#define POWER_CTRL_PERIOD_S   (0.002f)
#define CURRENT_FILTER_TC     (0.010f)

static void PowerBudgetUpdate(void);
static void SuperCapUpdate(void);
static float EstimateMotorPower(void);
static void LimitMotorCurrent(float budget, float total_power);
static void PowerDebugOutput(void);

/**
 * @brief 底盘功率控制初始化（在 ChassisInit 里调用一次）
 */
void ChassisPowerCtrlInit(void)
{
    chassis_power_ctrl.max_power = NO_REFEREE_MAX_POWER;
    chassis_power_ctrl.referee_power_limit = REFEREE_FALLBACK_POWER;
    chassis_power_ctrl.buffer_energy = BUFFER_BURST_ON_ENERGY;
    chassis_power_ctrl.burst_enabled = 0;
    chassis_power_ctrl.power_source = SUPERCAP_ENABLE ? POWER_SOURCE_SUPERCAP : POWER_SOURCE_BATTERY;

    chassis_power_ctrl.cap_voltage = 0.0f;
    chassis_power_ctrl.cap_input_power = 0.0f;
    chassis_power_ctrl.est_total_power = 0.0f;
    chassis_power_ctrl.power_scale = 1.0f;
    chassis_power_ctrl.sup_cap_send_tick = 0;
    chassis_power_ctrl.debug_tick = 0;

    const static fp32 curr_filter_param[1] = {CURRENT_FILTER_TC};
    for(int i = 0; i < 4; i ++)
    {
        first_order_filter_init(&chassis_power_ctrl.curr_filter[i], POWER_CTRL_PERIOD_S, curr_filter_param);
    }
}

/**
 * @brief 功率控制慢速更新（ChassisPowerCtrlTask 里周期调用）
 * @note  负责：功率预算、超电管理、调试输出（分工 1/2/5）
 */
void ChassisPowerCtrlUpdate(void)
{
    if(!POWER_CTRL_ENABLE)
    {
        return;
    }

    PowerBudgetUpdate();
    SuperCapUpdate();
    PowerDebugOutput();
}

/**
 * @brief 功率控制快速限幅（ChassisConsole 里 PID 算完后同步调用）
 * @note  负责：电机功率估算 + 恒功率电流限幅（分工 3/4）
 */
void ChassisPowerLimitApply(void)
{
    if(!POWER_CTRL_ENABLE || !MOTOR_POWER_LIMIT_ENABLE)
    {
        return;
    }
    if(chassis_power_ctrl.max_power <= 0.0f)
    {
        return;
    }

    float total_power = EstimateMotorPower();
    chassis_power_ctrl.est_total_power = total_power;

    float budget = chassis_power_ctrl.max_power;
    if(SUPERCAP_ENABLE && chassis_power_ctrl.cap_voltage > CAP_VOLTAGE_MIN)
    {
        budget += SUPERCAP_ASSIST_POWER;
    }

    if(total_power > budget)
    {
        LimitMotorCurrent(budget, total_power);
    }
    else
    {
        chassis_power_ctrl.power_scale = 1.0f;
    }
}

/* ============================ 分工 1：功率预算 ============================ */
static void PowerBudgetUpdate(void)
{
    if(REFEREE_POWER_ENABLE && !GetRefereeOffline() && robot_status.chassis_power_limit > 0)
    {
        chassis_power_ctrl.referee_power_limit = (float)robot_status.chassis_power_limit;
        float power_unused;
        get_chassis_power_and_buffer(&power_unused, &chassis_power_ctrl.buffer_energy);

        float e = chassis_power_ctrl.buffer_energy;
        if(chassis_power_ctrl.burst_enabled)
        {
            if(e < BUFFER_BURST_OFF_ENERGY)
            {
                chassis_power_ctrl.burst_enabled = 0;
            }
        }
        else
        {
            if(e > BUFFER_BURST_ON_ENERGY)
            {
                chassis_power_ctrl.burst_enabled = 1;
            }
        }

        chassis_power_ctrl.max_power = chassis_power_ctrl.referee_power_limit;
        if(chassis_power_ctrl.burst_enabled)
        {
            chassis_power_ctrl.max_power += BURST_POWER;
        }
    }
    else
    {
        chassis_power_ctrl.referee_power_limit = NO_REFEREE_MAX_POWER;
        chassis_power_ctrl.buffer_energy = BUFFER_BURST_ON_ENERGY;
        chassis_power_ctrl.burst_enabled = 0;
        chassis_power_ctrl.max_power = chassis_power_ctrl.referee_power_limit;
    }

    chassis_power_ctrl.max_power = chassis_power_ctrl.referee_power_limit;
}


/* ============================ 分工 2：超电管理 ============================ */
static void SuperCapUpdate(void)
{
    if(!SUPERCAP_ENABLE)
    {
        chassis_power_ctrl.cap_voltage = 0.0f;
        chassis_power_ctrl.cap_input_power = 0.0f;
        return;
    }

    GetSupCapMeasure(&sup_cap);
    chassis_power_ctrl.cap_voltage = sup_cap.fdb.voltage_cap;

    chassis_power_ctrl.cap_input_power = SUP_CAP_CHARGE_POWER; // 固定充电功率

    if(HAL_GetTick() - chassis_power_ctrl.sup_cap_send_tick >= SUP_CAP_SEND_PERIOD_MS)
    {
        CanCmdSupCapSetPower(SUP_CAP_CAN_PORT, chassis_power_ctrl.cap_input_power);
        chassis_power_ctrl.sup_cap_send_tick = HAL_GetTick();
    }
}

/* ============================ 分工 3：电机功率估算 ============================ */
static float EstimateMotorPower(void)
{
    Chassis_s *p_chassis = GetChassisDataPointer();
    float total = 0.0f;

    for(int i = 0; i < 4; i++)
    {
        float rpm = p_chassis->wheel[i].fdb.vel / RPM_TO_OMEGA;
        first_order_filter_cali(&chassis_power_ctrl.curr_filter[i], p_chassis->wheel[i].fdb.curr);
        float i_cmd = chassis_power_ctrl.curr_filter[i].out;

        float p = TORQUE_COEFFICIENT * i_cmd * rpm
                  + POWER_COEF_SPEED_SQ * rpm * rpm
                  + POWER_COEF_CURRENT_SQ * i_cmd * i_cmd
                  + POWER_CONSTANT;

        if(p < 0.0f) p = 0.0f;
        total += p;     // 带符号求和：负功作为负项计入，让正功电机吸收减速反电动势
    }
    return total;
}

/* ============================ 分工 4：恒功率电流限幅 ============================ */
static void LimitMotorCurrent(float budget, float total_power)
{
    Chassis_s *p_chassis = GetChassisDataPointer();
    float scale = budget / total_power;
    chassis_power_ctrl.power_scale = scale;

    for(int i = 0; i < 4; i++)
    {
        float rpm = p_chassis->wheel[i].fdb.vel / RPM_TO_OMEGA;
        float i_orig = p_chassis->wheel[i].fdb.curr;

        float p_orig = TORQUE_COEFFICIENT * i_orig * rpm
                       + POWER_COEF_SPEED_SQ * rpm * rpm
                       + POWER_COEF_CURRENT_SQ * i_orig * i_orig
                       + POWER_CONSTANT;
        if(p_orig <= 0.0f)
        {
            continue;   // 负功率不限制
        }

        float p_target = p_orig * scale;

        float a = POWER_COEF_CURRENT_SQ;
        float b = TORQUE_COEFFICIENT * rpm;
        float c = POWER_COEF_SPEED_SQ * rpm * rpm + POWER_CONSTANT - p_target;
        float inside = b * b - 4.0f * a * c;
        if(inside < 0.0f)
        {
            continue;   // 无解，说明原功率已经小于目标功率，不限制
        }

        float sqrt_inside = sqrtf(inside);
        float i_new;
        if(i_orig > 0.0f)
        {
            i_new = (-b + sqrt_inside) / (2.0f * a);
        }
        else
        {
            i_new = (-b - sqrt_inside) / (2.0f * a);
        }

        if(i_new > MAX_MOTOR_CURRENT)
        {
            i_new = MAX_MOTOR_CURRENT;
        }
        else if(i_new < -MAX_MOTOR_CURRENT)
        {
            i_new = -MAX_MOTOR_CURRENT;
        }

        p_chassis->wheel[i].set.curr = i_new;
    }
}

/* ============================ 分工 5：调试输出 ============================ */
static void PowerDebugOutput(void)
{
    if(!POWER_DEBUG_ENABLE)
    {
        return;
    }

    if(HAL_GetTick() - chassis_power_ctrl.debug_tick < POWER_DEBUG_PERIOD_MS)
    {
        return;
    }
    chassis_power_ctrl.debug_tick = HAL_GetTick();

    /* VOFA 4 通道：
     *   通道1 功率预算 max_power
     *   通道2 估算功率 est_total_power
     *   通道3 缩放系数 power_scale
     *   通道4 超电电压 cap_voltage
     */
    JustFloat(chassis_power_ctrl.max_power, chassis_power_ctrl.est_total_power, chassis_power_ctrl.power_scale, chassis_power_ctrl.cap_voltage);
}

