/**
 * @file app.c
 * @brief 双轴 FOC 状态机调度、20 kHz 快环保护与无驱动板级调试支持。
 */
#include "app.h"
#include "foc_board_config.h"
#include "can_if.h"
#include "foc.h"
#include "motor_calibration.h"
#include "enc_as5600_i2c.h"
#include "adc_monitor.h"
#include "adc_current.h"
#include "usb_hostif.h"
#include "config_store.h"
#include "board_critical.h"
#include "main.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define APP_BUS_STABLE_MS         1000U
#define APP_CURRENT_RETRY_MS      2000U
#define APP_CURRENT_ZERO_A        0.15f

typedef struct
{
    volatile AxisState state;
    volatile uint32_t fault_reason;
    volatile uint32_t fault_ms;
    uint32_t recover_healthy_ms;
    bool recover_pending;
    bool recover_healthy;
    bool current_retried;
    float joint_target;
} AxisCtx;

static AxisCtx axes[MOTOR_AXIS_COUNT];
typedef struct
{
    bool active;
    uint8_t master;
    uint8_t slave;
    float ratio;
    int64_t master_origin;
    int64_t slave_origin;
    float pos_kp;
    float max_vel_m;
    float vel_ff_gain;
} FollowCtx;

static FollowCtx follow;
static uint32_t startup_healthy_ms;
static bool startup_healthy;
static bool hw_ready_attempted;

static uint8_t App_AvailableMask(void)
{
    uint8_t mask = 0U;
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if (axes[i].state != AXIS_OFF) { mask |= (uint8_t)(1U << i); }
    }
    return mask;
}

static uint32_t App_CheckSampleFaults(unsigned int axis, const MotorHwSample *s, bool cal_zero)
{
    uint32_t faults = s->faults;
    if (!s->feedback_complete || (!s->position_valid && Foc_GetMode(axis) == FOC_MODE_POSITION))
    {
        faults |= MOTOR_FAULT_ENCODER;
    }
    if (faults != 0U) { return faults; }

    if (s->vbus_v < APP_BUS_MIN_V || s->vbus_v > APP_BUS_MAX_V)
    {
        faults |= MOTOR_FAULT_BUS_VOLTAGE;
    }
    float cfg_lim = Foc_GetConfig(axis)->current_limit_a;
    float limit = cal_zero ? fminf(cfg_lim, FOC_CAL_CURRENT_LIMIT_A)
                           : (cfg_lim * FOC_CURRENT_TRIP_RATIO + FOC_CURRENT_TRIP_MARGIN_A);
    if (fabsf(s->ia_a) >= limit || fabsf(s->ib_a) >= limit || fabsf(s->ia_a + s->ib_a) >= limit)
    {
        faults |= MOTOR_FAULT_OVERCURRENT;
    }
    return faults;
}

static void App_FaultAxis(unsigned int axis, uint32_t reason)
{
    AxisCtx *ax = &axes[axis];
    uint32_t saved = Board_EnterCritical();
    if (ax->state != AXIS_RUNNING)
    {
        Board_ExitCritical(saved);
        return;
    }
    ax->state = AXIS_FAULT;
    ax->fault_reason = reason;
    ax->fault_ms = HAL_GetTick();
    ax->recover_healthy = false;
    ax->recover_pending = (reason == MOTOR_FAULT_BUS_VOLTAGE) ||
                          (reason == MOTOR_FAULT_OVERCURRENT && !ax->current_retried);
    if (follow.active && (axis == follow.slave || axis == follow.master))
    {
        follow.active = false;
    }
    (void)MotorHw_SetOutputEnabled(axis, false);
    Foc_Reset(axis);
    Board_ExitCritical(saved);
}

static void App_ServiceFeedback(void)
{
    Encoder_Service();
    AdcMonitor_Service();
}

static void App_ServiceStartup(void)
{
    if (App_AvailableMask() != 0U || MotorCalibration_ActiveAxis() >= 0) { return; }

    float vbus;
    if (!AdcMonitor_ReadBusVoltage(&vbus) ||
        vbus < FOC_BUS_RECOVER_MIN_V || vbus > FOC_BUS_RECOVER_MAX_V)
    {
        startup_healthy = false;
        hw_ready_attempted = false;
        return;
    }
    if (hw_ready_attempted) { return; }

    uint32_t now = HAL_GetTick();
    if (!startup_healthy)
    {
        startup_healthy_ms = now;
        startup_healthy = true;
    }
    if ((uint32_t)(now - startup_healthy_ms) < APP_BUS_STABLE_MS) { return; }

    startup_healthy = false;
    hw_ready_attempted = true;
    uint8_t ready = MotorHw_Init();
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if ((ready & (1U << i)) != 0U) { axes[i].state = AXIS_IDLE; }
    }
}

static uint8_t App_StartAxes(uint8_t mask, bool for_calibration)
{
    uint8_t req = mask & ((1U << MOTOR_AXIS_COUNT) - 1U);
    uint8_t pending = 0U;
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if ((req & (1U << i)) == 0U) { continue; }
        const ConfigState *cfg = ConfigStore_Get(i);
        if (!cfg->saved || cfg->dirty || (!for_calibration && !cfg->params.calibrated)) { continue; }
        if (axes[i].state == AXIS_IDLE || axes[i].state == AXIS_FAULT)
        {
            MotorHw_WriteDuty(i, 0.5f, 0.5f, 0.5f);
            pending |= (uint8_t)(1U << i);
        }
    }

    uint32_t t0 = HAL_GetTick();
    while (pending != 0U && (uint32_t)(HAL_GetTick() - t0) < 15U)
    {
        App_ServiceFeedback();
        for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
        {
            if ((pending & (1U << i)) == 0U) { continue; }
            MotorHwSample s;
            if (!MotorHw_ReadSample(i, &s) || App_CheckSampleFaults(i, &s, false) != 0U) { continue; }

            uint32_t saved = Board_EnterCritical();
            if (MotorHw_SetOutputEnabled(i, true))
            {
                axes[i].fault_reason = 0U;
                axes[i].recover_pending = false;
                axes[i].state = AXIS_RUNNING;
                pending &= (uint8_t)~(1U << i);
            }
            Board_ExitCritical(saved);
        }
    }
    return App_RunningAxes() & req;
}

static void App_ServiceRecovery(void)
{
    uint32_t now = HAL_GetTick();
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        AxisCtx *ax = &axes[i];
        if (ax->state != AXIS_FAULT || !ax->recover_pending) { continue; }

        MotorHwSample s;
        bool ready = MotorHw_ReadSample(i, &s) && App_CheckSampleFaults(i, &s, false) == 0U;
        if (ax->fault_reason == MOTOR_FAULT_BUS_VOLTAGE)
        {
            ready = ready && s.vbus_v >= FOC_BUS_RECOVER_MIN_V && s.vbus_v <= FOC_BUS_RECOVER_MAX_V;
            if (!ready) { ax->recover_healthy = false; }
            else if (!ax->recover_healthy)
            {
                ax->recover_healthy_ms = now;
                ax->recover_healthy = true;
            }
            ready = ready && (uint32_t)(now - ax->recover_healthy_ms) >= APP_BUS_STABLE_MS;
        }
        else
        {
            ready = ready && (uint32_t)(now - ax->fault_ms) >= APP_CURRENT_RETRY_MS &&
                    fabsf(s.ia_a) < APP_CURRENT_ZERO_A &&
                    fabsf(s.ib_a) < APP_CURRENT_ZERO_A &&
                    fabsf(s.ia_a + s.ib_a) < APP_CURRENT_ZERO_A;
        }

        if (ready)
        {
            ax->recover_pending = false;
            if (ax->fault_reason == MOTOR_FAULT_OVERCURRENT) { ax->current_retried = true; }
            Foc_Reset(i);
            (void)App_StartAxes((uint8_t)(1U << i), false);
        }
    }
}

uint8_t App_EnableOutputs(uint8_t mask)
{
    uint32_t saved = Board_EnterCritical();
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if ((mask & (1U << i)) != 0U)
        {
            axes[i].recover_pending = false;
            axes[i].current_retried = false;
        }
    }
    Board_ExitCritical(saved);
    return App_StartAxes(mask, false);
}

uint8_t App_EnableCalibration(unsigned int axis)
{
    return (axis < MOTOR_AXIS_COUNT) ? App_StartAxes((uint8_t)(1U << axis), true) : 0U;
}

void App_DisableOutputs(uint8_t mask)
{
    uint32_t saved = Board_EnterCritical();
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if ((mask & (1U << i)) == 0U) { continue; }
        if (follow.active && i == follow.slave) { follow.active = false; }
        axes[i].recover_pending = false;
        if (axes[i].state == AXIS_RUNNING || axes[i].state == AXIS_CAL_ZERO)
        {
            axes[i].state = AXIS_IDLE;
        }
        (void)MotorHw_SetOutputEnabled(i, false);
        Foc_Reset(i);
    }
    Board_ExitCritical(saved);
}

bool App_BeginZeroCalibration(unsigned int axis)
{
    if (axis >= MOTOR_AXIS_COUNT ||
        (axes[axis].state != AXIS_IDLE && axes[axis].state != AXIS_FAULT))
    {
        return false;
    }
    MotorHw_WriteDuty(axis, 0.5f, 0.5f, 0.5f);
    uint32_t t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < 15U)
    {
        App_ServiceFeedback();
        MotorHwSample s;
        if (!MotorHw_ReadSample(axis, &s) || App_CheckSampleFaults(axis, &s, true) != 0U) { continue; }
        uint32_t saved = Board_EnterCritical();
        Foc_Reset(axis);
        bool ok = MotorHw_SetOutputEnabled(axis, true);
        if (ok)
        {
            axes[axis].fault_reason = 0U;
            axes[axis].recover_pending = false;
            axes[axis].state = AXIS_CAL_ZERO;
        }
        Board_ExitCritical(saved);
        if (ok) { return true; }
    }
    return false;
}

void App_EndZeroCalibration(unsigned int axis, uint32_t faults)
{
    uint32_t saved = Board_EnterCritical();
    (void)MotorHw_SetOutputEnabled(axis, false);
    if (axes[axis].state == AXIS_CAL_ZERO)
    {
        axes[axis].state = faults ? AXIS_FAULT : AXIS_IDLE;
        if (faults)
        {
            axes[axis].fault_reason = faults;
            axes[axis].fault_ms = HAL_GetTick();
            axes[axis].recover_pending = false;
        }
    }
    Board_ExitCritical(saved);
}

AxisState App_AxisState(unsigned int axis) { return axes[axis].state; }

uint8_t App_RunningAxes(void)
{
    uint8_t mask = 0U;
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if (axes[i].state == AXIS_RUNNING) { mask |= (uint8_t)(1U << i); }
    }
    return mask;
}

uint8_t App_FaultAxes(void)
{
    uint8_t mask = 0U;
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        if (axes[i].state == AXIS_FAULT) { mask |= (uint8_t)(1U << i); }
    }
    return mask;
}

uint32_t App_FaultReason(unsigned int axis) { return axes[axis].fault_reason; }

void App_Init(void)
{
    SET_BIT(FLASH->ACR, FLASH_ACR_PRFTEN);
    memset(axes, 0, sizeof(axes));
    memset(&follow, 0, sizeof(follow));
    startup_healthy = false;
    hw_ready_attempted = false;

    AdcCurrent_CalibrateHardware();
    Foc_Init();
    ConfigStore_Init();
    AdcMonitor_Init();
    /* 早期启动 TIM5 + I2C1/I2C3 AS5600 + ADC1/ADC2 采样，未焊 DRV8313 也能测全部逻辑与编码器 */
    MotorHw_EarlyBenchInit();
    CanIf_Init();
}

void AdcCurrent_OnAxisSample(unsigned int axis)
{
    AxisState st = axes[axis].state;
    if (st != AXIS_RUNNING && st != AXIS_CAL_ZERO) { return; }

    MotorHwSample s;
    uint32_t faults = MotorHw_ReadSample(axis, &s)
                          ? App_CheckSampleFaults(axis, &s, st == AXIS_CAL_ZERO)
                          : MOTOR_FAULT_MEASUREMENT;
    if (faults != 0U)
    {
        if (st == AXIS_CAL_ZERO) { MotorCalibration_OnFault(axis, faults); }
        else                     { App_FaultAxis(axis, faults); }
        return;
    }
    if (st == AXIS_RUNNING)
    {
        if (follow.active && axis == follow.slave)
        {
            MotorHwSample sm;
            if (MotorHw_ReadSample(follow.master, &sm) && sm.position_valid)
            {
                int64_t dm = sm.position_counts - follow.master_origin;
                int64_t tgt_counts;
                if (follow.ratio == 1.0f)       { tgt_counts = follow.slave_origin + dm; }
                else if (follow.ratio == -1.0f) { tgt_counts = follow.slave_origin - dm; }
                else { tgt_counts = follow.slave_origin + (int64_t)llroundf((float)dm * follow.ratio); }
                float m_vel = sm.mechanical_speed_rad_s * (float)Foc_GetConfig(follow.master)->encoder_direction;
                if (fabsf(m_vel) < 0.08f) { m_vel = 0.0f; } /* 静止死区，避免弱磁噪声微振 */
                float vel_ff = m_vel * follow.ratio * follow.vel_ff_gain;
                float gr = ConfigStore_Get(axis)->joint.gear_ratio;
                axes[axis].joint_target = ((float)tgt_counts * MOTOR_RAD_PER_COUNT) / gr;
                Foc_SetPositionDirect(axis, tgt_counts, follow.pos_kp, follow.max_vel_m, vel_ff);
            }
            else
            {
                follow.active = false;
                Foc_SetSpeedTargetImmediate(axis, 0.0f);
            }
        }
        FocDuty out;
        Foc_Step(axis, &s, &out);
        MotorHw_WriteDuty(axis, out.duty_a, out.duty_b, out.duty_c);
    }
}

static void App_UpdateLeds(void)
{
    float vbus = 0.0f;
    bool bus_ready = AdcMonitor_ReadBusVoltage(&vbus);
    bool bus_ok = bus_ready && vbus >= APP_BUS_MIN_V && vbus <= APP_BUS_MAX_V;
    bool fault = (App_FaultAxes() != 0U) || (bus_ready && !bus_ok);

    /* LED_1 (PB0 蓝灯): 心跳/运行指示；LED_2 (PB1 红灯): 故障/母线异常指示 */
    bool blue_on = (App_RunningAxes() != 0U)
                       ? true
                       : ((HAL_GetTick() / (bus_ok ? 500U : 150U)) % 2U == 0U);
    if (MotorCalibration_ActiveAxis() >= 0)
    {
        blue_on = ((HAL_GetTick() / 120U) % 2U) == 0U;
    }
    MotorHw_SetLed(0U, blue_on);
    MotorHw_SetLed(1U, fault);
}

static float MotorVelocity(unsigned int axis, const MotorHwSample *s)
{
    return s->mechanical_speed_rad_s * (float)Foc_GetConfig(axis)->encoder_direction;
}

float App_JointVelocity(unsigned int axis, const MotorHwSample *s)
{
    return MotorVelocity(axis, s) / ConfigStore_Get(axis)->joint.gear_ratio;
}

float App_MotorSpeedRpm(unsigned int axis, const MotorHwSample *s)
{
    return MotorVelocity(axis, s) * 9.54929658551372f;
}

const char *App_SetSpeedTarget(unsigned int axis, float rpm)
{
    if (axis >= MOTOR_AXIS_COUNT || !isfinite(rpm)) { return "ERR VALUE"; }
    if (axes[axis].state != AXIS_RUNNING) { return "ERR STOPPED"; }
    uint32_t saved = Board_EnterCritical();
    bool running = axes[axis].state == AXIS_RUNNING;
    if (running)
    {
        if (follow.active && axis == follow.slave) { follow.active = false; }
        Foc_SetSpeedTarget(axis, rpm);
    }
    Board_ExitCritical(saved);
    return running ? "OK" : "ERR STOPPED";
}

float App_JointPosition(unsigned int axis, const MotorHwSample *s)
{
    return ((float)s->position_counts * MOTOR_RAD_PER_COUNT + s->position_extrap_rad) /
           ConfigStore_Get(axis)->joint.gear_ratio;
}

float App_PositionTarget(unsigned int axis) { return axes[axis].joint_target; }

const char *App_SetPositionTarget(unsigned int axis, float p_rad)
{
    if (axes[axis].state != AXIS_RUNNING) { return "ERR STOPPED"; }
    MotorHwSample s;
    if (!MotorHw_ReadSample(axis, &s) || !s.position_valid) { return "ERR POSITION_LOST"; }
    const JointSettings *j = &ConfigStore_Get(axis)->joint;
    float max_vel_m = j->max_vel_rad_s * fabsf(j->gear_ratio);
    float counts_f = p_rad * j->gear_ratio * (32768.0f / 6.2831853071795865f);
    if (!isfinite(max_vel_m) || max_vel_m <= 0.0f || !isfinite(counts_f) || fabsf(counts_f) >= 1.0e15f)
    {
        return "ERR VALUE";
    }
    volatile int64_t target_counts = (int64_t)(counts_f + (counts_f < 0.0f ? -0.5f : 0.5f));
    uint32_t saved = Board_EnterCritical();
    if (axes[axis].state != AXIS_RUNNING)
    {
        Board_ExitCritical(saved);
        return "ERR STOPPED";
    }
    axes[axis].joint_target = p_rad;
    if (follow.active && axis == follow.slave) { follow.active = false; }
    Foc_SetPositionTarget(axis, target_counts, j->pos_kp, max_vel_m);
    Board_ExitCritical(saved);
    return "OK";
}

const char *App_SetFollow(unsigned int master, unsigned int slave, float ratio,
                          float pos_kp, float max_vel_m, float vel_ff_gain)
{
    if (master >= MOTOR_AXIS_COUNT || slave >= MOTOR_AXIS_COUNT || master == slave)
    {
        return "ERR AXIS";
    }
    if (!isfinite(ratio) || ratio == 0.0f || fabsf(ratio) > 50.0f ||
        !isfinite(pos_kp) || pos_kp <= 0.0f || pos_kp > 200.0f ||
        !isfinite(max_vel_m) || max_vel_m <= 0.0f || max_vel_m > 200.0f ||
        !isfinite(vel_ff_gain) || vel_ff_gain < 0.0f || vel_ff_gain > 1.5f)
    {
        return "ERR VALUE";
    }
    if (axes[slave].state != AXIS_RUNNING) { return "ERR SLAVE_STOPPED"; }

    MotorHwSample sm, ss;
    if (!MotorHw_ReadSample(master, &sm)) { return "ERR MASTER_SAMPLE"; }
    if (!sm.position_valid)
    {
        if (Foc_GetMode(master) != FOC_MODE_POSITION && Encoder_SetZero(master))
        {
            (void)MotorHw_ReadSample(master, &sm);
        }
    }
    if (!sm.position_valid) { return "ERR MASTER_POS_LOST"; }

    if (!MotorHw_ReadSample(slave, &ss)) { return "ERR SLAVE_SAMPLE"; }
    if (!ss.position_valid)
    {
        if (Foc_GetMode(slave) != FOC_MODE_POSITION && Encoder_SetZero(slave))
        {
            (void)MotorHw_ReadSample(slave, &ss);
        }
    }
    if (!ss.position_valid) { return "ERR SLAVE_POS_LOST"; }

    uint32_t saved = Board_EnterCritical();
    if (axes[slave].state != AXIS_RUNNING)
    {
        Board_ExitCritical(saved);
        return "ERR SLAVE_STOPPED";
    }
    follow.master = (uint8_t)master;
    follow.slave = (uint8_t)slave;
    follow.ratio = ratio;
    follow.master_origin = sm.position_counts;
    follow.slave_origin = ss.position_counts;
    follow.pos_kp = pos_kp;
    follow.max_vel_m = max_vel_m;
    follow.vel_ff_gain = vel_ff_gain;
    follow.active = true;
    axes[slave].joint_target = ((float)ss.position_counts * MOTOR_RAD_PER_COUNT) /
                               ConfigStore_Get(slave)->joint.gear_ratio;
    Foc_SetPositionDirect(slave, ss.position_counts, pos_kp, max_vel_m, 0.0f);
    Board_ExitCritical(saved);
    return "OK";
}

void App_StopFollowIfSlave(unsigned int axis)
{
    uint32_t saved = Board_EnterCritical();
    if (follow.active && follow.slave == axis) { follow.active = false; }
    Board_ExitCritical(saved);
}

void App_StopFollow(void)
{
    uint32_t saved = Board_EnterCritical();
    follow.active = false;
    Board_ExitCritical(saved);
}

void App_GetFollowStatus(char *buf, unsigned int cap)
{
    bool active;
    uint8_t m, s;
    float r, kp, mv, ff;
    uint32_t saved = Board_EnterCritical();
    active = follow.active;
    m = follow.master;
    s = follow.slave;
    r = follow.ratio;
    kp = follow.pos_kp;
    mv = follow.max_vel_m;
    ff = follow.vel_ff_gain;
    Board_ExitCritical(saved);
    if (active)
    {
        snprintf(buf, cap, "OK active=1 master=%u slave=%u ratio=%.6g kp=%.6g max_vel=%.6g ff=%.6g\r\n",
                 (unsigned int)m, (unsigned int)s, (double)r, (double)kp, (double)mv, (double)ff);
    }
    else
    {
        snprintf(buf, cap, "OK active=0\r\n");
    }
}

void App_Poll(void)
{
    App_ServiceFeedback();
    App_ServiceStartup();
    MotorCalibration_Poll();

    if (!AdcCurrent_IsAlive())
    {
        for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
        {
            if (axes[i].state == AXIS_RUNNING)       { App_FaultAxis(i, MOTOR_FAULT_STALE); }
            else if (axes[i].state == AXIS_CAL_ZERO) { MotorCalibration_OnFault(i, MOTOR_FAULT_STALE); }
        }
    }

    App_UpdateLeds();
    CanIf_Poll();
    UsbVofa_Poll();
    App_ServiceRecovery();
}
