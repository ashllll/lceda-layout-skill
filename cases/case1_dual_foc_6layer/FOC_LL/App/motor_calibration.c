/**
 * @file motor_calibration.c
 * @brief 非阻塞状态机：电角零位/方向标定与低速双向齿槽标定。
 */
#include "motor_calibration.h"
#include "foc_board_config.h"
#include "cogging.h"
#include "app.h"
#include "enc_as5600_i2c.h"
#include "board_critical.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define TWO_PI_F               6.2831853071795865f

#define ZERO_CURRENT_A         FOC_CAL_ZERO_CURRENT_A     /* 适配 C2208 (10.6Ω): 0.45A 稳流定位 */
#define ZERO_CURRENT_KI        FOC_CAL_ZERO_CURRENT_KI    /* 1 kHz 积分步长 V/(A·ms) */
#define ZERO_MAX_VOLTAGE_V     FOC_CAL_ZERO_MAX_VOLTAGE_V /* 最高 6.0V (12V 下按 0.45*Vbus=5.4V) */
#define ZERO_SETTLE_MS         500U
#define ZERO_SWEEP_MS          1500U
#define ZERO_MEASURE_MS        200U
#define ZERO_PROBE_RAD         (TWO_PI_F * 0.5f)

#define COG_RPM                10.0f
#define COG_WINDOW_MS          500U
#define COG_STABLE_WINDOWS     2U
#define COG_SETTLE_TIMEOUT_MS  10000U
#define COG_COLLECT_TIMEOUT_MS 30000U
#define COG_SPEED_TOL_RPM      2.0f
#define COG_REVOLUTIONS        3.0f

typedef enum
{
    CAL_IDLE = 0,       /* 标定空闲，未执行任何标定任务 */
    CAL_ZERO_MOVE,      /* 零位标定-拖动阶段：开环稳流依次完成 6 段定位与正反扫角，检测编码器方向 */
    CAL_ZERO_MEASURE,   /* 零位标定-采样阶段：转子吸合在电角度 0 处，持续 200 ms 矢量平均求电角度零偏 */
    CAL_COG_SETTLE,     /* 齿槽标定-稳速阶段：低速（±10 RPM）启动，等待转速连续两个窗口稳定 */
    CAL_COG_COLLECT     /* 齿槽标定-采表阶段：匀速转 3 圈采集各机械角对应 Iq，正反两轮平均消摩擦 */
} CalState;

/* 零位标定 6 段动作：升压定位→保持→正向扫π→保持→反向回0→保持 */
static const struct { float target_angle; uint32_t duration_ms; int8_t travel_slot; } zero_steps[6] = {
    {0.0f,           ZERO_SETTLE_MS, -1},
    {0.0f,           ZERO_SETTLE_MS, -1},
    {ZERO_PROBE_RAD, ZERO_SWEEP_MS,   0},
    {ZERO_PROBE_RAD, ZERO_SETTLE_MS,  0},
    {0.0f,           ZERO_SWEEP_MS,   1},
    {0.0f,           ZERO_SETTLE_MS,  1}
};

static struct
{
    volatile CalState state;
    unsigned int axis;
    FocConfig cfg;
    float angle;
    float voltage_v;
    float start_angle;
    float prev_enc_rad;
    float movement[2];
    float sum_sin;
    float sum_cos;
    uint32_t prev_enc_us;
    uint32_t measure_count;
    uint8_t step_idx;
    volatile MotorCalibrationResult zero_res;
    volatile uint32_t zero_faults;
    int8_t out_dir;
    float out_zero_rad;
    /* 齿槽上下文 */
    uint8_t cog_pass;
    uint32_t window_t0_ms;
    float travel_rad;
    float window_travel_rad;
    uint8_t stable_windows;
    bool have_angle;
    float cog_mean;
    CoggingCalibrationResult cog_res;
    /* 共用计时 */
    uint32_t phase_t0_ms;
    uint32_t last_tick_ms;
} cal;

static float cog_sums[COGGING_POINTS];
static uint16_t cog_counts[COGGING_POINTS];

/** @brief 对跨越单圈边界的相邻机械角差作回绕修正（rad）。 */
static float WrapDelta(float delta)
{
    if (delta > TWO_PI_F * 0.5f)       { delta -= TWO_PI_F; }
    else if (delta < -TWO_PI_F * 0.5f) { delta += TWO_PI_F; }
    return delta;
}

/** @brief 结束电角度找零，成功时应用方向和电角度零偏。 */
static void Zero_Finish(bool ok)
{
    uint32_t saved = Board_EnterCritical();
    ok = ok && cal.zero_res == MOTOR_CALIBRATION_OK;
    uint32_t faults = cal.zero_faults;
    if (!ok && faults == 0U) { faults = MOTOR_FAULT_ENCODER; }
    App_EndZeroCalibration(cal.axis, faults);
    if (ok)
    {
        cal.cfg.encoder_direction = cal.out_dir;
        cal.cfg.electrical_zero_rad = cal.out_zero_rad;
        Foc_Configure(cal.axis, &cal.cfg);
    }
    else
    {
        Foc_Reset(cal.axis);
    }
    cal.state = CAL_IDLE;
    Board_ExitCritical(saved);
}

/** @brief 读取起始编码器角并启动指定的找零动作段。 */
static bool Zero_EnterStep(uint8_t idx)
{
    EncoderSample enc;
    EncoderResult er = Encoder_ReadLatest(cal.axis, &enc);
    if ((er != ENCODER_OK && er != ENCODER_WARNING) || (enc.status & 0x04U) != 0U)
    {
        cal.zero_res = MOTOR_CALIBRATION_FEEDBACK_ERROR;
        return false;
    }
    cal.step_idx = idx;
    cal.start_angle = cal.angle;
    cal.prev_enc_rad = enc.angle_rad;
    cal.phase_t0_ms = HAL_GetTick();
    cal.last_tick_ms = cal.phase_t0_ms - 1U;
    return true;
}

/** @brief 推进定位、往返扫角和测量，估计编码器方向与电角度零偏。 */
static void Zero_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (cal.zero_res != MOTOR_CALIBRATION_OK)
    {
        Zero_Finish(false);
        return;
    }

    if (cal.state == CAL_ZERO_MOVE)
    {
        if (now == cal.last_tick_ms) { return; }
        cal.last_tick_ms = now;

        MotorHwSample s;
        EncoderSample enc;
        EncoderResult er = Encoder_ReadLatest(cal.axis, &enc);
        if (!MotorHw_ReadSample(cal.axis, &s) ||
            (er != ENCODER_OK && er != ENCODER_WARNING) || (enc.status & 0x04U) != 0U)
        {
            cal.zero_res = MOTOR_CALIBRATION_FEEDBACK_ERROR;
            Zero_Finish(false);
            return;
        }

        uint32_t dur = zero_steps[cal.step_idx].duration_ms;
        uint32_t elapsed = (uint32_t)(now - cal.phase_t0_ms);
        float frac = (elapsed >= dur) ? 1.0f : ((float)elapsed / (float)dur);
        cal.angle = cal.start_angle + (zero_steps[cal.step_idx].target_angle - cal.start_angle) * frac;

        /* 1 kHz 电流幅值积分稳流：自动吸收 12V/24V 死区差异与电机相电阻差异，稳在 1.5 A（远低于 3 A 限流）。 */
        float i_alpha = s.ia_a;
        float i_beta = (s.ia_a + 2.0f * s.ib_a) * 0.577350269f;
        float i_mag = sqrtf(i_alpha * i_alpha + i_beta * i_beta);
        float i_limit = fminf(ZERO_CURRENT_A, cal.cfg.current_limit_a * 0.5f);
        float i_target = (cal.step_idx == 0U) ? (i_limit * frac) : i_limit;
        cal.voltage_v += ZERO_CURRENT_KI * (i_target - i_mag);
        float v_max = fminf(ZERO_MAX_VOLTAGE_V, s.vbus_v * FOC_CAL_ZERO_VBUS_RATIO);
        if (cal.voltage_v < 0.0f)       { cal.voltage_v = 0.0f; }
        else if (cal.voltage_v > v_max) { cal.voltage_v = v_max; }

        float delta = WrapDelta(enc.angle_rad - cal.prev_enc_rad);
        cal.prev_enc_rad = enc.angle_rad;
        int8_t slot = zero_steps[cal.step_idx].travel_slot;
        if (slot >= 0) { cal.movement[slot] += delta; }

        float sn, cs;
        Foc_SinCos(cal.angle, &sn, &cs);
        float alpha = cal.voltage_v * cs / s.vbus_v;
        float beta = cal.voltage_v * sn / s.vbus_v;
        MotorHw_WriteDuty(cal.axis,
                          0.5f + alpha,
                          0.5f - 0.5f * alpha + 0.8660254037844386f * beta,
                          0.5f - 0.5f * alpha - 0.8660254037844386f * beta);

        if (elapsed >= dur)
        {
            if (cal.step_idx + 1U < 6U)
            {
                if (!Zero_EnterStep((uint8_t)(cal.step_idx + 1U))) { Zero_Finish(false); }
            }
            else
            {
                float expected = ZERO_PROBE_RAD / (float)cal.cfg.pole_pairs;
                if (fabsf(cal.movement[0]) < expected * 0.1f || fabsf(cal.movement[1]) < expected * 0.1f)
                {
                    cal.zero_res = MOTOR_CALIBRATION_NO_MOVEMENT;
                    Zero_Finish(false);
                    return;
                }
                if (cal.movement[0] * cal.movement[1] >= 0.0f ||
                    fabsf(fabsf(cal.movement[0]) - expected) > expected * 0.2f ||
                    fabsf(fabsf(cal.movement[1]) - expected) > expected * 0.2f)
                {
                    cal.zero_res = MOTOR_CALIBRATION_TRACKING_ERROR;
                    Zero_Finish(false);
                    return;
                }
                cal.sum_sin = 0.0f;
                cal.sum_cos = 0.0f;
                cal.measure_count = 0U;
                cal.prev_enc_us = 0U;
                cal.phase_t0_ms = now;
                cal.state = CAL_ZERO_MEASURE;
            }
        }
        return;
    }

    if (cal.state == CAL_ZERO_MEASURE)
    {
        EncoderSample enc;
        EncoderResult er = Encoder_ReadLatest(cal.axis, &enc);
        if ((er != ENCODER_OK && er != ENCODER_WARNING) || (enc.status & 0x04U) != 0U)
        {
            cal.zero_res = MOTOR_CALIBRATION_FEEDBACK_ERROR;
            Zero_Finish(false);
            return;
        }
        if (cal.measure_count == 0U || enc.time_us != cal.prev_enc_us)
        {
            float sn, cs;
            float phase = enc.angle_rad * (float)cal.cfg.pole_pairs;
            Foc_SinCos(phase, &sn, &cs);
            cal.sum_sin += sn;
            cal.sum_cos += cs;
            cal.prev_enc_us = enc.time_us;
            ++cal.measure_count;
        }
        if ((uint32_t)(now - cal.phase_t0_ms) >= ZERO_MEASURE_MS)
        {
            if (cal.measure_count == 0U)
            {
                cal.zero_res = MOTOR_CALIBRATION_FEEDBACK_ERROR;
                Zero_Finish(false);
                return;
            }
            cal.out_dir = (cal.movement[0] > 0.0f) ? 1 : -1;
            float z = atan2f(cal.sum_sin, cal.sum_cos) * (float)cal.out_dir;
            if (z < 0.0f) { z += TWO_PI_F; }
            cal.out_zero_rad = z;
            Zero_Finish(true);
        }
    }
}

/** @brief 按标定轮次设置旋转方向，启动对应的低速采集过程。 */
static bool Cogging_StartPass(uint8_t pass)
{
    memset(cog_sums, 0, sizeof(cog_sums));
    memset(cog_counts, 0, sizeof(cog_counts));
    cal.cog_pass = pass;
    cal.travel_rad = 0.0f;
    cal.window_travel_rad = 0.0f;
    cal.stable_windows = 0U;
    cal.have_angle = false;

    uint32_t saved = Board_EnterCritical();
    Foc_SetSpeedTargetImmediate(cal.axis, (pass == 0U) ? COG_RPM : -COG_RPM);
    Board_ExitCritical(saved);

    if (pass == 0U && (App_EnableCalibration(cal.axis) & (1U << cal.axis)) == 0U) { return false; }
    cal.phase_t0_ms = HAL_GetTick();
    cal.last_tick_ms = cal.phase_t0_ms;
    cal.window_t0_ms = cal.phase_t0_ms;
    cal.state = CAL_COG_SETTLE;
    return true;
}

/** @brief 将浮点表项按最近整数舍入为有符号 16 位值。 */
static int16_t RoundToI16(float x)
{
    return (int16_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

/** @brief 结束齿槽标定，记录结果并退出标定运行。 */
static void Cogging_Finish(CoggingCalibrationResult res)
{
    App_DisableOutputs((uint8_t)(1U << cal.axis));
    if (res == COGGING_CAL_OK)
    {
        int16_t *table = Cogging_Table(cal.axis);
        float limit = Foc_GetConfig(cal.axis)->current_limit_a;
        const float inv_scale = 1.0f / COGGING_SCALE_A;
        for (unsigned int i = 0U; i < COGGING_POINTS; ++i)
        {
            float v = (float)table[i] * COGGING_SCALE_A - cal.cog_mean;
            if (fabsf(v) > limit) { res = COGGING_CAL_CURRENT; break; }
            table[i] = RoundToI16(v * inv_scale);
        }
    }
    cal.cog_res = res;
    cal.state = CAL_IDLE;
}

/** @brief 推进稳速检测和分角度采集，汇总双向齿槽补偿数据。 */
static void Cogging_Poll(void)
{
    if ((App_RunningAxes() & (1U << cal.axis)) == 0U)
    {
        Cogging_Finish(COGGING_CAL_FEEDBACK);
        return;
    }
    uint32_t now = HAL_GetTick();
    uint32_t timeout = (cal.state == CAL_COG_COLLECT) ? COG_COLLECT_TIMEOUT_MS : COG_SETTLE_TIMEOUT_MS;
    if ((uint32_t)(now - cal.phase_t0_ms) >= timeout)
    {
        Cogging_Finish(COGGING_CAL_TIMEOUT);
        return;
    }
    if (now == cal.last_tick_ms) { return; }
    cal.last_tick_ms = now;

    MotorHwSample s;
    float fb[7];
    uint32_t saved = Board_EnterCritical();
    bool ok = MotorHw_ReadSample(cal.axis, &s);
    Foc_GetFeedback(cal.axis, fb);
    Board_ExitCritical(saved);

    float iq = fb[6];
    if (!ok || !s.feedback_complete || s.faults != 0U || !isfinite(iq))
    {
        Cogging_Finish(COGGING_CAL_FEEDBACK);
        return;
    }

    float delta = cal.have_angle ? WrapDelta(s.mechanical_angle_rad - cal.prev_enc_rad) : 0.0f;
    cal.prev_enc_rad = s.mechanical_angle_rad;
    cal.have_angle = true;

    const FocConfig *cfg = Foc_GetConfig(cal.axis);
    if (cal.state == CAL_COG_SETTLE)
    {
        cal.window_travel_rad += delta * (float)cfg->encoder_direction;
        uint32_t win_ms = (uint32_t)(now - cal.window_t0_ms);
        if (win_ms < COG_WINDOW_MS) { return; }

        float target = (cal.cog_pass == 0U) ? COG_RPM : -COG_RPM;
        float avg_rpm = cal.window_travel_rad * 60000.0f / (TWO_PI_F * (float)win_ms);
        cal.stable_windows = (fabsf(avg_rpm - target) <= COG_SPEED_TOL_RPM)
                                 ? (uint8_t)(cal.stable_windows + 1U)
                                 : 0U;
        cal.window_t0_ms = now;
        cal.window_travel_rad = 0.0f;
        if (cal.stable_windows >= COG_STABLE_WINDOWS)
        {
            cal.state = CAL_COG_COLLECT;
            cal.phase_t0_ms = now;
        }
        return;
    }

    cal.travel_rad += delta * (float)cfg->encoder_direction * ((cal.cog_pass == 0U) ? 1.0f : -1.0f);
    unsigned int idx = (unsigned int)(s.mechanical_angle_rad * (COGGING_POINTS / TWO_PI_F) + 0.5f) % COGGING_POINTS;
    cog_sums[idx] += iq;
    ++cog_counts[idx];

    if (cal.travel_rad < COG_REVOLUTIONS * TWO_PI_F) { return; }

    int16_t *table = Cogging_Table(cal.axis);
    const float inv_scale = 1.0f / COGGING_SCALE_A;
    for (unsigned int i = 0U; i < COGGING_POINTS; ++i)
    {
        if (cog_counts[i] < 3U) { Cogging_Finish(COGGING_CAL_COVERAGE); return; }
        float v = cog_sums[i] / (float)cog_counts[i];
        if (!isfinite(v) || fabsf(v) >= cfg->current_limit_a * 0.99f)
        {
            Cogging_Finish(COGGING_CAL_CURRENT);
            return;
        }
        if (cal.cog_pass != 0U) { v = 0.5f * ((float)table[i] * COGGING_SCALE_A + v); }
        table[i] = RoundToI16(v * inv_scale);
        if (cal.cog_pass != 0U) { cal.cog_mean += (float)table[i] * COGGING_SCALE_A / (float)COGGING_POINTS; }
    }

    if (cal.cog_pass == 0U) { (void)Cogging_StartPass(1U); }
    else                    { Cogging_Finish(COGGING_CAL_OK); }
}

/** @brief 请求以给定 FOC 配置启动指定轴的零位和方向标定。 */
bool MotorCalibration_StartZero(unsigned int axis, const FocConfig *config)
{
    if (axis >= MOTOR_AXIS_COUNT || cal.state != CAL_IDLE) { return false; }

    memset(&cal, 0, sizeof(cal));
    cal.axis = axis;
    cal.cfg = *config;
    cal.zero_res = MOTOR_CALIBRATION_OK;
    cal.state = CAL_ZERO_MOVE;
    if (!App_BeginZeroCalibration(axis))
    {
        cal.state = CAL_IDLE;
        return false;
    }
    if (!Zero_EnterStep(0U))
    {
        Zero_Finish(false);
    }
    return true;
}

/** @brief 请求启动指定轴的双向齿槽补偿表标定。 */
bool MotorCalibration_StartCogging(unsigned int axis)
{
    if (cal.state != CAL_IDLE) { return false; }
    cal.axis = axis;
    cal.cog_mean = 0.0f;
    cal.cog_res = COGGING_CAL_OK;
    if (!Cogging_StartPass(0U)) { Cogging_Finish(COGGING_CAL_OUTPUT); }
    return true;
}

/** @brief 将指定轴的运行故障传给当前标定任务。 */
void MotorCalibration_OnFault(unsigned int axis, uint32_t faults)
{
    if (axis >= MOTOR_AXIS_COUNT) { return; }
    uint32_t saved = Board_EnterCritical();
    (void)MotorHw_SetOutputEnabled(axis, false);
    if (cal.state == CAL_IDLE || cal.state >= CAL_COG_SETTLE || cal.axis != axis)
    {
        Board_ExitCritical(saved);
        return;
    }
    cal.zero_faults |= faults;
    if (cal.zero_res == MOTOR_CALIBRATION_OK)
    {
        cal.zero_res = (faults & MOTOR_FAULT_OVERCURRENT) ? MOTOR_CALIBRATION_OVERCURRENT :
                       (faults & MOTOR_FAULT_BUS_VOLTAGE) ? MOTOR_CALIBRATION_BUS_VOLTAGE :
                                                            MOTOR_CALIBRATION_FEEDBACK_ERROR;
    }
    Board_ExitCritical(saved);
}

/** @brief 按当前阶段推进零位或齿槽标定状态机。 */
void MotorCalibration_Poll(void)
{
    if (cal.state == CAL_IDLE) { return; }
    if (cal.state <= CAL_ZERO_MEASURE) { Zero_Poll(); }
    else { Cogging_Poll(); }
}

/** @brief 返回正在标定的轴号，空闲时返回 -1。 */
int MotorCalibration_ActiveAxis(void) { return (cal.state != CAL_IDLE) ? (int)cal.axis : -1; }
/** @brief 判断是否有零位或齿槽标定正在执行。 */
bool MotorCalibration_IsBusy(void)    { return cal.state != CAL_IDLE; }

/** @brief 读取找零结果，并通过输出参数取得方向及零偏（rad）。 */
MotorCalibrationResult MotorCalibration_ZeroResult(int8_t *direction, float *zero_rad)
{
    if (direction != NULL) { *direction = cal.out_dir; }
    if (zero_rad != NULL)  { *zero_rad = cal.out_zero_rad; }
    return cal.zero_res;
}

/** @brief 返回最近一次齿槽标定的结果状态。 */
CoggingCalibrationResult MotorCalibration_CoggingResult(void) { return cal.cog_res; }
