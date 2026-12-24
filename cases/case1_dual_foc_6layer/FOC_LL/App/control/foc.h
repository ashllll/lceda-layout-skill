/**
 * @file foc.h
 * @brief 双轴 FOC 控制器（30 kHz 电流内环 + 5 kHz 速度外环 + CORDIC + SVPWM）。
 */
#ifndef FOC_H
#define FOC_H

#include "motor_hw.h"

typedef struct
{
    float kp_d;
    float ki_d;
    float kp_q;
    float ki_q;
    float sample_period_s;
    float duty_margin;
    float anti_windup_gain;
    float ld_h;
    float lq_h;
    float flux_linkage_wb;
    uint16_t pole_pairs;
    int8_t encoder_direction;  /* +1 或 -1 */
    float electrical_zero_rad;
    float current_limit_a;     /* 速度 PI 的 Iq 限幅，A */
    float speed_kp;            /* A/(rad/s) */
    float speed_ki;            /* A/rad */
} FocConfig;

typedef struct
{
    float duty_a;
    float duty_b;
    float duty_c;
} FocDuty;

typedef enum
{
    FOC_MODE_CURRENT = 0, /* 电流（转矩）模式：直接跟踪 Id/Iq 给定 */
    FOC_MODE_SPEED,       /* 速度模式：5 kHz 速度环（带斜坡）输出 Iq 给定 */
    FOC_MODE_POSITION     /* 位置模式：5 kHz 位置轨迹+比例环 -> 速度环 -> 电流环三环串级 */
} FocControlMode;

/** @brief 返回指定轴当前的电流、速度或位置控制模式。 */
FocControlMode Foc_GetMode(unsigned int axis);
/** @brief 以多圈计数设置位置目标，并指定位置增益和电机侧限速。 */
void Foc_SetPositionTarget(unsigned int axis, int64_t target_counts, float pos_kp, float max_vel_m);
/** @brief 零轨迹延迟直接位置随动目标，带电机侧速度前馈（rad/s）。 */
void Foc_SetPositionDirect(unsigned int axis, int64_t target_counts, float pos_kp, float max_vel_m, float vel_ff_rad_s);
/** @brief 配置 CORDIC 并初始化双轴控制器。 */
void Foc_Init(void);
/** @brief 填充默认电机及控制参数，并计算初始电流环增益。 */
void Foc_DefaultConfig(FocConfig *cfg);
/** @brief 按相电阻、dq 电感和目标带宽计算并限制电流环 PI 增益。 */
void Foc_ComputeCurrentGains(FocConfig *cfg, float phase_resistance_ohm);
/** @brief 加载指定轴的 FOC 配置并复位控制状态。 */
void Foc_Configure(unsigned int axis, const FocConfig *cfg);
/** @brief 更新指定轴速度环的比例与积分增益。 */
void Foc_SetSpeedGains(unsigned int axis, float kp, float ki);
/** @brief 返回指定轴当前使用的 FOC 配置。 */
const FocConfig *Foc_GetConfig(unsigned int axis);
/** @brief 返回速度模式的目标转速（rpm），其他模式返回零。 */
float Foc_GetSpeedTarget(unsigned int axis);
/* 输出同拍 [Id, Iq, Vd, Vq, voltage_limited, mech_angle_rad, iq_ref]。 */
/** @brief 复制同一拍的 Id、Iq、Vd、Vq、电压限幅标志、机械角和 Iq 给定。 */
void Foc_GetFeedback(unsigned int axis, float feedback[7]);
/** @brief 清除单轴积分、轨迹和目标值，回到零电流给定模式。 */
void Foc_Reset(unsigned int axis);
/** @brief 切换到电流模式并设置 d、q 轴电流给定（A）。 */
void Foc_SetCurrentTarget(unsigned int axis, float id_a, float iq_a);
/** @brief 切换到速度模式，设置经过斜坡处理的目标转速（rpm）。 */
void Foc_SetSpeedTarget(unsigned int axis, float rpm);
/** @brief 设置目标转速（rpm），并立即将速度参考同步到目标。 */
void Foc_SetSpeedTargetImmediate(unsigned int axis, float rpm);
/** @brief 用硬件 CORDIC 计算弧度角的正弦和余弦。 */
void Foc_SinCos(float theta_rad, float *sin_out, float *cos_out);
/** @brief 用本拍电流和转子反馈执行 FOC，输出三相 PWM 占空比。 */
void Foc_Step(unsigned int axis, const MotorHwSample *sample, FocDuty *duty);

#endif
