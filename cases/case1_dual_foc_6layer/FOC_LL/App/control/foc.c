/**
 * @file foc.c
 * @brief 双轴单精度 FOC 控制器（CORDIC 硬件三角 + Clarke/Park + 解耦前馈 PI + SVPWM）。
 */
#include "foc.h"
#include "foc_board_config.h"
#include "cogging.h"
#include "board_critical.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define FOC_TWO_PI          6.2831853071795865f
#define FOC_INV_TWO_PI      0.1591549430918953f
#define FOC_INV_SQRT_3      0.5773502691896258f
#define FOC_SQRT3_OVER_2    0.8660254037844386f
#define FOC_RPM_TO_RAD_S    0.1047197551196598f
#define FOC_RAD_TO_Q31      683565275.5764316f  /* 2^32 / (2*pi) -> [0,2*pi) 映射到 Q1.31 */
#define FOC_Q31_TO_FLOAT    4.6566128730773926e-10f /* 2^-31 */
#define FOC_SPEED_DIVIDER_CFG FOC_SPEED_DIVIDER  /* 20 kHz / 10 = 2 kHz 速度外环 */
#define FOC_CURRENT_BW_HZ_CFG FOC_CURRENT_BW_HZ
#define FOC_STAGE_RES_OHM_CFG FOC_STAGE_RES_OHM

typedef struct
{
    FocConfig cfg;
    float int_d_v;
    float int_q_v;
    FocControlMode mode;
    int64_t target_counts;
    float pos_kp, pos_max_vel_m;
    float pos_vel_ff;
    float traj_offset; /* Motor radians relative to target_counts. */
    bool traj_init;
    bool direct_pos;
    float id_ref;
    float fw_id;
    float iq_ref;
    float speed;
    float speed_target;
    float speed_ref;
    float speed_int;
    unsigned int speed_tick;
    float feedback[7];
} FocAxis;

static FocAxis axes[MOTOR_AXIS_COUNT];

/** @brief 将输入对称限制在正负 limit 之间。 */
static float ClampSym(float v, float limit)
{
    if (v > limit)  { return limit; }
    if (v < -limit) { return -limit; }
    return v;
}

/** @brief 限制 PWM 占空比，在上下边界各保留 margin 裕量。 */
static float ClampDuty(float duty, float margin)
{
    if (duty < margin)        { return margin; }
    if (duty > 1.0f - margin) { return 1.0f - margin; }
    return duty;
}

/** @brief 将弧度角折返到从零开始的一个整周内。 */
static float WrapAngle0To2Pi(float angle)
{
    int32_t k = (int32_t)(angle * FOC_INV_TWO_PI);
    angle -= (float)k * FOC_TWO_PI;
    if (angle < 0.0f)        { angle += FOC_TWO_PI; }
    if (angle >= FOC_TWO_PI) { angle -= FOC_TWO_PI; }
    if (angle >= FOC_TWO_PI || angle < 0.0f) { angle = 0.0f; }
    return angle;
}

/** @brief 用硬件 CORDIC 计算弧度角的正弦和余弦。 */
void Foc_SinCos(float theta_rad, float *sin_out, float *cos_out)
{
    float wrapped = WrapAngle0To2Pi(theta_rad);
    uint32_t saved = Board_EnterCritical();
    CORDIC->WDATA = (uint32_t)(wrapped * FOC_RAD_TO_Q31);
    *cos_out = (float)(int32_t)CORDIC->RDATA * FOC_Q31_TO_FLOAT;
    *sin_out = (float)(int32_t)CORDIC->RDATA * FOC_Q31_TO_FLOAT;
    Board_ExitCritical(saved);
}

/** @brief 将输入钳位到指定上下限之间。 */
static float ClampRange(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/** @brief 按相电阻、dq 电感和目标带宽计算并限制电流环 PI 增益。 */
void Foc_ComputeCurrentGains(FocConfig *cfg, float phase_resistance_ohm)
{
    float omega = FOC_TWO_PI * FOC_CURRENT_BW_HZ_CFG;
    float r_eff = ((phase_resistance_ohm > 0.0f) ? phase_resistance_ohm : 0.0f) + FOC_STAGE_RES_OHM_CFG;
    cfg->kp_d = ClampRange(omega * cfg->ld_h, FOC_KP_MIN, FOC_KP_MAX);
    cfg->kp_q = ClampRange(omega * cfg->lq_h, FOC_KP_MIN, FOC_KP_MAX);
    cfg->ki_d = ClampRange(omega * r_eff, FOC_KI_MIN, FOC_KI_MAX);
    cfg->ki_q = cfg->ki_d;
}

/** @brief 填充默认电机及控制参数（东兴威 C2208 120KV），并计算初始电流环增益。 */
void Foc_DefaultConfig(FocConfig *cfg)
{
    cfg->sample_period_s = 1.0f / FOC_PWM_FREQ_HZ; /* 170 MHz / (2 * 4250) = 20.000 kHz */
    cfg->duty_margin = MOTOR_HW_DUTY_MARGIN;
    cfg->anti_windup_gain = 0.1f;
    cfg->ld_h = MOTOR_DEFAULT_LD_H;
    cfg->lq_h = MOTOR_DEFAULT_LQ_H;
    cfg->flux_linkage_wb = MOTOR_DEFAULT_FLUX_WB;
    cfg->pole_pairs = MOTOR_DEFAULT_POLE_PAIRS;
    cfg->encoder_direction = 1;
    cfg->electrical_zero_rad = 0.0f;
    cfg->current_limit_a = MOTOR_DEFAULT_CURRENT_LIM_A;
    cfg->speed_kp = MOTOR_DEFAULT_SPEED_KP;
    cfg->speed_ki = MOTOR_DEFAULT_SPEED_KI;
    Foc_ComputeCurrentGains(cfg, MOTOR_DEFAULT_R_PHASE_OHM);
}

/** @brief 清除位置轨迹偏移，使下一次轨迹计算重新初始化。 */
static void ResetTrajectory(FocAxis *m)
{
    m->traj_init = false;
    m->direct_pos = false;
    m->traj_offset = 0.0f;
    m->pos_vel_ff = 0.0f;
}

/** @brief 清除单轴积分、轨迹和目标值，回到零电流给定模式。 */
void Foc_Reset(unsigned int axis)
{
    FocAxis *m = &axes[axis];
    ResetTrajectory(m);
    m->int_d_v = 0.0f;
    m->int_q_v = 0.0f;
    m->mode = FOC_MODE_CURRENT;
    m->id_ref = 0.0f;
    m->fw_id = 0.0f;
    m->iq_ref = 0.0f;
    m->speed = 0.0f;
    m->speed_target = 0.0f;
    m->speed_ref = 0.0f;
    m->speed_int = 0.0f;
    m->speed_tick = 0U;
    for (unsigned int i = 0U; i < 7U; ++i) { m->feedback[i] = NAN; }
}

/** @brief 配置 CORDIC 并初始化双轴控制器。 */
void Foc_Init(void)
{
    /* CORDIC: FUNC=COSINE(0), PRECISION=6(6周期/24-bit), NRES=1(cos后sin), NARGS=0, 32-bit, 无中断。 */
    CORDIC->CSR = (6U << CORDIC_CSR_PRECISION_Pos) | CORDIC_CSR_NRES;

    memset(axes, 0, sizeof(axes));
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        Foc_DefaultConfig(&axes[i].cfg);
        Foc_Reset(i);
    }
}

/** @brief 加载指定轴的 FOC 配置并复位控制状态。 */
void Foc_Configure(unsigned int axis, const FocConfig *cfg)
{
    axes[axis].cfg = *cfg;
    Foc_Reset(axis);
}

/** @brief 返回指定轴当前使用的 FOC 配置。 */
const FocConfig *Foc_GetConfig(unsigned int axis) { return &axes[axis].cfg; }

/** @brief 更新指定轴速度环的比例与积分增益。 */
void Foc_SetSpeedGains(unsigned int axis, float kp, float ki)
{
    axes[axis].cfg.speed_kp = kp;
    axes[axis].cfg.speed_ki = ki;
}

/** @brief 返回速度模式的目标转速（rpm），其他模式返回零。 */
float Foc_GetSpeedTarget(unsigned int axis)
{
    return axes[axis].mode == FOC_MODE_SPEED ? (axes[axis].speed_target / FOC_RPM_TO_RAD_S) : 0.0f;
}

/** @brief 复制同一拍的 Id、Iq、Vd、Vq、电压限幅标志、机械角和 Iq 给定。 */
void Foc_GetFeedback(unsigned int axis, float feedback[7])
{
    memcpy(feedback, axes[axis].feedback, sizeof(axes[axis].feedback));
}

/** @brief 切换到电流模式并设置 d、q 轴电流给定（A）。 */
void Foc_SetCurrentTarget(unsigned int axis, float id_a, float iq_a)
{
    ResetTrajectory(&axes[axis]);
    axes[axis].mode = FOC_MODE_CURRENT;
    axes[axis].id_ref = id_a;
    axes[axis].iq_ref = iq_a;
    axes[axis].speed_int = 0.0f;
}

/** @brief 返回指定轴当前的电流、速度或位置控制模式。 */
FocControlMode Foc_GetMode(unsigned int axis) { return axes[axis].mode; }

/** @brief 从当前运行状态初始化切换到速度环所需的参考值和积分项。 */
static void InitSpeedLoopFromCurrent(FocAxis *m)
{
    if (m->mode == FOC_MODE_CURRENT)
    {
        m->speed_int = m->iq_ref;
        m->speed_ref = m->speed;
        m->speed_tick = 0U;
    }
}

/** @brief 将两个多圈位置计数之差换算为机械弧度。 */
static float DeltaCountsRad(int64_t a, int64_t b)
{
    /* Use the M4F conversion for ordinary distances, retaining the full unsigned range. */
    uint64_t delta = (uint64_t)a - (uint64_t)b;
    bool negative = a < b;
    uint64_t magnitude = negative ? 0U - delta : delta;
    float counts = magnitude <= UINT32_MAX ? (float)(uint32_t)magnitude : (float)magnitude;
    return (negative ? -counts : counts) * MOTOR_RAD_PER_COUNT;
}

/* Caller publishes the complete target under Board_EnterCritical. */
/** @brief 以多圈计数设置位置目标，并指定位置增益和电机侧限速。 */
void Foc_SetPositionTarget(unsigned int axis, int64_t target_counts, float pos_kp, float max_vel_m)
{
    FocAxis *m = &axes[axis];
    InitSpeedLoopFromCurrent(m);
    if (m->mode == FOC_MODE_POSITION && m->traj_init && !m->direct_pos)
    {
        m->traj_offset += DeltaCountsRad(m->target_counts, target_counts);
    }
    else { m->traj_init = false; }
    m->direct_pos = false;
    m->pos_vel_ff = 0.0f;
    m->mode = FOC_MODE_POSITION;
    m->target_counts = target_counts;
    m->pos_kp = pos_kp;
    m->pos_max_vel_m = max_vel_m;
    m->id_ref = 0.0f;
}

/** @brief 零轨迹延迟直接位置随动目标，带电机侧速度前馈（rad/s）。 */
void Foc_SetPositionDirect(unsigned int axis, int64_t target_counts, float pos_kp, float max_vel_m, float vel_ff_rad_s)
{
    FocAxis *m = &axes[axis];
    InitSpeedLoopFromCurrent(m);
    m->traj_init = false;
    m->direct_pos = true;
    m->mode = FOC_MODE_POSITION;
    m->target_counts = target_counts;
    m->pos_kp = pos_kp;
    m->pos_max_vel_m = max_vel_m;
    m->pos_vel_ff = vel_ff_rad_s;
    m->id_ref = 0.0f;
}

/** @brief 切换到速度模式，设置经过斜坡处理的目标转速（rpm）。 */
void Foc_SetSpeedTarget(unsigned int axis, float rpm)
{
    FocAxis *m = &axes[axis];
    InitSpeedLoopFromCurrent(m);
    ResetTrajectory(m);
    m->mode = FOC_MODE_SPEED;
    m->speed_target = rpm * FOC_RPM_TO_RAD_S;
    m->id_ref = 0.0f;
}

/** @brief 设置目标转速（rpm），并立即将速度参考同步到目标。 */
void Foc_SetSpeedTargetImmediate(unsigned int axis, float rpm)
{
    Foc_SetSpeedTarget(axis, rpm);
    axes[axis].speed_ref = axes[axis].speed_target;
}

/** @brief 执行一次速度 PI 调节，叠加前馈后生成 q 轴电流给定。 */
static void SpeedLoopStep(FocAxis *m, float ff_a)
{
    float dt = m->cfg.sample_period_s * (float)FOC_SPEED_DIVIDER_CFG;
    float limit = m->cfg.current_limit_a;

    if (m->mode == FOC_MODE_SPEED)
    {
        float ramp = FOC_SPEED_ACCEL_RPM * FOC_RPM_TO_RAD_S * dt;
        m->speed_ref += ClampSym(m->speed_target - m->speed_ref, ramp);
    }
    else
    {
        m->speed_ref = m->speed_target;
    }
    float err = m->speed_ref - m->speed;
    float pi_out = m->cfg.speed_kp * err + m->speed_int;
    float raw = pi_out + ff_a;
    m->iq_ref = pi_out;

    if (!((raw > limit && err > 0.0f) || (raw < -limit && err < 0.0f)))
    {
        m->speed_int = ClampSym(m->speed_int + m->cfg.speed_ki * dt * err, limit);
    }
}

/** @brief 根据多圈位置误差及轨迹约束生成电机侧速度参考（rad/s）。 */
static float PositionSpeedTarget(FocAxis *m, const MotorHwSample *s)
{
    if (!s->position_valid)
    {
        m->traj_init = false;
        return 0.0f;
    }
    float meas_offset = -DeltaCountsRad(m->target_counts, s->position_counts) + s->position_extrap_rad;
    if (m->direct_pos)
    {
        float pos_err = -meas_offset;
        return ClampSym(m->pos_vel_ff + m->pos_kp * pos_err, m->pos_max_vel_m);
    }
    if (!m->traj_init)
    {
        m->traj_offset = meas_offset;
        m->traj_init = true;
    }

    float dt = m->cfg.sample_period_s * (float)FOC_SPEED_DIVIDER_CFG;
    m->traj_offset += ClampSym(-m->traj_offset, m->pos_max_vel_m * dt);
    float pos_err = m->traj_offset - meas_offset;
    return ClampSym(m->pos_kp * pos_err, m->pos_max_vel_m * 1.25f);
}

/** @brief 用本拍电流和转子反馈执行 FOC，输出三相 PWM 占空比。 */
void Foc_Step(unsigned int axis, const MotorHwSample *s, FocDuty *duty)
{
    FocAxis *m = &axes[axis];
    const FocConfig *c = &m->cfg;

    /* 1. 机械速度与 5 kHz 速度外环 + 齿槽前馈。 */
    float ff_a = 0.0f;
    m->speed = s->mechanical_speed_rad_s * (float)c->encoder_direction;
    if (m->mode != FOC_MODE_CURRENT)
    {
        float spd_abs = fabsf(m->speed);
        if (spd_abs < 62.831853f) /* 300~600 RPM 平滑淡出齿槽前馈，避免高速超电流环带宽产生错相纹波 */
        {
            float fade = (spd_abs <= 31.415927f) ? 1.0f : (62.831853f - spd_abs) * (1.0f / 31.415927f);
            ff_a = Cogging_Current(axis, s->mechanical_angle_rad) * fade;
        }
    }
    float iq_ref = m->iq_ref;
    if (m->mode == FOC_MODE_SPEED || m->mode == FOC_MODE_POSITION)
    {
        if (m->speed_tick == 0U)
        {
            if (m->mode == FOC_MODE_POSITION)
            {
                m->speed_target = PositionSpeedTarget(m, s);
            }
            SpeedLoopStep(m, ff_a);
        }
        if (++m->speed_tick >= FOC_SPEED_DIVIDER_CFG) { m->speed_tick = 0U; }
        iq_ref = ClampSym(m->iq_ref + ff_a, c->current_limit_a);
    }

    /* 2. 电角度触发 CORDIC，同时计算 Clarke 隐藏 6 周期硬件延迟，随后 Park。 */
    float theta = WrapAngle0To2Pi(s->mechanical_angle_rad * (float)c->encoder_direction * (float)c->pole_pairs -
                                  c->electrical_zero_rad);
    CORDIC->WDATA = (uint32_t)(theta * FOC_RAD_TO_Q31);
    float alpha = s->ia_a;
    float beta = (s->ia_a + 2.0f * s->ib_a) * FOC_INV_SQRT_3;
    float cs = (float)(int32_t)CORDIC->RDATA * FOC_Q31_TO_FLOAT;
    float sn = (float)(int32_t)CORDIC->RDATA * FOC_Q31_TO_FLOAT;

    float id = alpha * cs + beta * sn;
    float iq = -alpha * sn + beta * cs;

    /* 3. dq 电流 PI + 解耦/反电动势前馈 + 电压圆限幅（C2208 高阻电机禁用弱磁，避免锁死饱和振荡）。 */
    float id_ref = (m->mode == FOC_MODE_SPEED) ? 0.0f : m->id_ref;
    float omega_e = m->speed * (float)c->pole_pairs;
    float err_d = id_ref - id;
    float err_q = iq_ref - iq;
    float trial_d = m->int_d_v + c->ki_d * c->sample_period_s * err_d;
    float trial_q = m->int_q_v + c->ki_q * c->sample_period_s * err_q;
    float raw_d = c->kp_d * err_d + trial_d - omega_e * c->lq_h * iq;
    float raw_q = c->kp_q * err_q + trial_q + omega_e * (c->ld_h * id + c->flux_linkage_wb);

    /* 1.5 Ts PWM 延迟补偿：提前发 CORDIC，隐藏在电压圆限幅计算期间。 */
    float theta_out = WrapAngle0To2Pi(theta + omega_e * (1.5f * c->sample_period_s));
    CORDIC->WDATA = (uint32_t)(theta_out * FOC_RAD_TO_Q31);

    float vlim = (1.0f - 2.0f * c->duty_margin) * s->vbus_v * FOC_INV_SQRT_3;
    float mag_sq = raw_d * raw_d + raw_q * raw_q;
    float vd = raw_d, vq = raw_q;
    bool limited = (mag_sq > vlim * vlim);
    if (limited)
    {
        /* d 轴优先限幅：先保证 Id=0 不被正向助磁拖慢极速，剩余电压圆余量全部给 vq。 */
        float vd_cap = vlim * 0.95f;
        if (vd > vd_cap)       { vd = vd_cap; }
        else if (vd < -vd_cap) { vd = -vd_cap; }
        float vq_max = sqrtf(fmaxf(0.0f, vlim * vlim - vd * vd));
        vq = ClampSym(vq, vq_max);
    }
    m->fw_id = 0.0f;
    m->int_d_v = trial_d + c->anti_windup_gain * (vd - raw_d);
    m->int_q_v = trial_q + c->anti_windup_gain * (vq - raw_q);

    /* 4. 反 Park / 反 Clarke + 中点共模注入 SVPWM。 */
    float cs_out = (float)(int32_t)CORDIC->RDATA * FOC_Q31_TO_FLOAT;
    float sn_out = (float)(int32_t)CORDIC->RDATA * FOC_Q31_TO_FLOAT;
    float v_alpha = vd * cs_out - vq * sn_out;
    float v_beta = vd * sn_out + vq * cs_out;
    float va = v_alpha;
    float vb = -0.5f * v_alpha + FOC_SQRT3_OVER_2 * v_beta;
    float vc = -va - vb;

    float vmax = (va > vb) ? va : vb;
    if (vc > vmax) { vmax = vc; }
    float vmin = (va < vb) ? va : vb;
    if (vc < vmin) { vmin = vc; }
    float common = 0.5f * (vmax + vmin);
    float inv_vbus = 1.0f / s->vbus_v;

    duty->duty_a = ClampDuty(0.5f + (va - common) * inv_vbus, c->duty_margin);
    duty->duty_b = ClampDuty(0.5f + (vb - common) * inv_vbus, c->duty_margin);
    duty->duty_c = ClampDuty(0.5f + (vc - common) * inv_vbus, c->duty_margin);

    m->feedback[0] = id;
    m->feedback[1] = iq;
    m->feedback[2] = vd;
    m->feedback[3] = vq;
    m->feedback[4] = limited ? 1.0f : 0.0f;
    m->feedback[5] = s->mechanical_angle_rad;
    m->feedback[6] = iq_ref;
}
