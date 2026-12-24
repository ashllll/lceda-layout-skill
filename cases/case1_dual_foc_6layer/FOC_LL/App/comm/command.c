/**
 * @file command.c
 * @brief 文本命令解析（匹配 FOC_LL 实盘：DRV8313 + INA181A2 + 0.03 Ω + AS5600 I2C1/I2C3 + 内部 Flash）。
 */
#include "command.h"
#include "foc_board_config.h"
#include "app.h"
#include "can_if.h"
#include "adc_monitor.h"
#include "enc_as5600_i2c.h"
#include "config_store.h"
#include "board_critical.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ALL_AXES_MASK ((1U << MOTOR_AXIS_COUNT) - 1U)

typedef enum
{
    ASYNC_NONE = 0,
    ASYNC_CAL_FULL_ZERO,
    ASYNC_CAL_FULL_COGGING,
    ASYNC_CAL_COGGING_ONLY
} AsyncTask;

static struct
{
    AsyncTask task;
    unsigned int axis;
    MotorSettings zero_params;
} async_cmd;

static const char *StoreReply(ConfigResult res)
{
    switch (res)
    {
        case CONFIG_OK:       return "OK\r\n";
        case CONFIG_INVALID:  return "ERR INVALID_CONFIG\r\n";
        case CONFIG_IO_ERROR: return "ERR FLASH_IO\r\n";
        default:              return "ERR FLASH_VERIFY\r\n";
    }
}

static bool ParseFloat(const char *s, float *out)
{
    char *end;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) { return false; }
    *out = v;
    return true;
}

static unsigned int Tokenize(char *line, char *args[], unsigned int max_args)
{
    unsigned int n = 0U;
    char *p = line;
    while (*p != '\0')
    {
        while (isspace((unsigned char)*p)) { ++p; }
        if (*p == '\0') { break; }
        if (n >= max_args) { return max_args + 1U; }
        args[n++] = p;
        while (*p != '\0' && !isspace((unsigned char)*p)) { ++p; }
        if (*p != '\0') { *p++ = '\0'; }
    }
    return n;
}

static bool StartFullCalibration(unsigned int axis, char *reply, size_t cap)
{
    if (App_RunningAxes() != 0U)
    {
        snprintf(reply, cap, "ERR CALIBRATION_ZERO %u\r\n", (unsigned int)MOTOR_CALIBRATION_BUSY);
        return true;
    }
    AxisState state = App_AxisState(axis);
    if ((state != AXIS_IDLE && state != AXIS_FAULT) || ConfigStore_Get(axis)->dirty)
    {
        snprintf(reply, cap, "ERR CALIBRATION_ZERO %u\r\n", (unsigned int)MOTOR_CALIBRATION_NOT_READY);
        return true;
    }
    App_DisableOutputs(ALL_AXES_MASK);

    MotorSettings params = ConfigStore_Get(axis)->params;
    params.calibrated = 0U;
    params.cogging_valid = 0U;
    params.cogging_crc = 0U;
    if (ConfigStore_Save(axis, &params) != CONFIG_OK)
    {
        snprintf(reply, cap, "ERR CALIBRATION_ZERO %u\r\n", (unsigned int)MOTOR_CALIBRATION_STORAGE_ERROR);
        return true;
    }
    ConfigStore_Apply(axis);

    if (!MotorCalibration_StartZero(axis, Foc_GetConfig(axis)))
    {
        snprintf(reply, cap, "ERR CALIBRATION_ZERO %u\r\n", (unsigned int)MOTOR_CALIBRATION_NOT_READY);
        return true;
    }
    async_cmd.task = ASYNC_CAL_FULL_ZERO;
    async_cmd.axis = axis;
    async_cmd.zero_params = params;
    return false;
}

static bool StartCoggingOnly(unsigned int axis, char *reply, size_t cap)
{
    const ConfigState *st = ConfigStore_Get(axis);
    if (App_RunningAxes() != 0U)
    {
        snprintf(reply, cap, "ERR STOP_BOTH_AXES\r\n");
        return true;
    }
    if (!st->saved || st->dirty || !st->params.calibrated)
    {
        snprintf(reply, cap, "ERR SAVE_AND_CALIBRATE\r\n");
        return true;
    }

    MotorSettings params = st->params;
    params.cogging_valid = 0U;
    params.cogging_crc = 0U;
    ConfigResult sr = ConfigStore_Save(axis, &params);
    if (sr != CONFIG_OK)
    {
        snprintf(reply, cap, "ERR COGGING_CALIBRATION_STORAGE %s", StoreReply(sr) + 4U);
        return true;
    }
    ConfigStore_Apply(axis);

    if (!MotorCalibration_StartCogging(axis))
    {
        snprintf(reply, cap, "ERR COGGING_CALIBRATION %u\r\n", (unsigned int)COGGING_CAL_OUTPUT);
        return true;
    }
    async_cmd.task = ASYNC_CAL_COGGING_ONLY;
    async_cmd.axis = axis;
    async_cmd.zero_params = params;
    return false;
}

bool Command_IsBusy(void)
{
    return async_cmd.task != ASYNC_NONE || MotorCalibration_IsBusy();
}

CommandCalibrationStage Command_CalibrationStage(void)
{
    if (async_cmd.task == ASYNC_CAL_FULL_ZERO) { return COMMAND_CAL_ZERO; }
    if (async_cmd.task == ASYNC_CAL_FULL_COGGING || async_cmd.task == ASYNC_CAL_COGGING_ONLY)
    {
        return COMMAND_CAL_COGGING;
    }
    return COMMAND_CAL_IDLE;
}

bool Command_Poll(char *reply, size_t cap)
{
    if (async_cmd.task == ASYNC_NONE || MotorCalibration_IsBusy()) { return false; }

    unsigned int axis = async_cmd.axis;
    if (async_cmd.task == ASYNC_CAL_FULL_ZERO)
    {
        int8_t dir = 1;
        float zero_rad = 0.0f;
        MotorCalibrationResult zr = MotorCalibration_ZeroResult(&dir, &zero_rad);
        if (zr != MOTOR_CALIBRATION_OK)
        {
            async_cmd.task = ASYNC_NONE;
            snprintf(reply, cap, "ERR CALIBRATION_ZERO %u\r\n", (unsigned int)zr);
            return true;
        }
        async_cmd.zero_params.encoder_direction = dir;
        async_cmd.zero_params.electrical_zero_rad = zero_rad;
        async_cmd.zero_params.calibrated = 1U;

        if (!MotorCalibration_StartCogging(axis))
        {
            async_cmd.task = ASYNC_NONE;
            snprintf(reply, cap, "ERR CALIBRATION_COGGING %u\r\n", (unsigned int)COGGING_CAL_OUTPUT);
            return true;
        }
        async_cmd.task = ASYNC_CAL_FULL_COGGING;
        return false;
    }

    bool full = (async_cmd.task == ASYNC_CAL_FULL_COGGING);
    const char *tag = full ? "CALIBRATION_COGGING" : "COGGING_CALIBRATION";
    async_cmd.task = ASYNC_NONE;

    CoggingCalibrationResult cr = MotorCalibration_CoggingResult();
    if (cr != COGGING_CAL_OK)
    {
        snprintf(reply, cap, "ERR %s %u\r\n", tag, (unsigned int)cr);
        return true;
    }
    ConfigResult sr = ConfigStore_SaveCogging(axis, &async_cmd.zero_params);
    ConfigStore_Apply(axis);
    if (sr != CONFIG_OK)
    {
        snprintf(reply, cap, "ERR %s_STORAGE %s", tag, StoreReply(sr) + 4U);
        return true;
    }
    snprintf(reply, cap, "%s", full ? "OK CALIBRATED_FULL\r\n" : "OK COGGING_CALIBRATED\r\n");
    return true;
}

bool Command_Start(char *line, char *reply, size_t cap)
{
    char *args[8];
    unsigned int count = Tokenize(line, args, 8U);
    if (count == 0U || count > 8U) { snprintf(reply, cap, "ERR COMMAND\r\n"); return true; }
    if (Command_IsBusy())          { snprintf(reply, cap, "ERR BUSY\r\n");    return true; }

    if (strcmp(args[0], "info") == 0 && count == 1U)
    {
        snprintf(reply, cap,
                 "OK board=FOC_LL fw=%s hw=%s motor=%s shunt_ohm=%.4f ina_gain=%.0f i_fs_a=%.3f i_max_cfg_a=%.3f pwm_hz=%.0f bw_hz=%.1f\r\n",
                 FOC_FW_VERSION, FOC_HW_DESC, MOTOR_DEFAULT_NAME,
                 (double)FOC_SHUNT_OHM, (double)FOC_INA_GAIN,
                 (double)FOC_ADC_FULL_SCALE_A, (double)FOC_MAX_CONFIG_CURRENT_A,
                 (double)FOC_PWM_FREQ_HZ, (double)FOC_CURRENT_BW_HZ);
        return true;
    }

    if (strcmp(args[0], "can") == 0)
    {
        const CanSettings *cfg = ConfigStore_GetCan();
        if (count == 2U && strcmp(args[1], "show") == 0)
        {
            snprintf(reply, cap, "OK id=%u timeout_ms=%u\r\n",
                     (unsigned int)cfg->node_id, (unsigned int)cfg->timeout_ms);
        }
        else if (count == 4U && strcmp(args[1], "set") == 0)
        {
            uint8_t old_id = cfg->node_id;
            bool ok = strspn(args[3], "0123456789") == strlen(args[3]) &&
                      ConfigStore_SetCan(args[2], strtoul(args[3], NULL, 10));
            if (ok && strcmp(args[2], "id") == 0 && !CanIf_ApplyConfig())
            {
                (void)ConfigStore_SetCan("id", old_id);
                (void)CanIf_ApplyConfig();
                ok = false;
            }
            snprintf(reply, cap, "%s\r\n", ok ? "OK" : "ERR VALUE");
        }
        else if (count == 2U && strcmp(args[1], "save") == 0)
        {
            snprintf(reply, cap, "%s", StoreReply(ConfigStore_StartCan()));
        }
        else { snprintf(reply, cap, "ERR COMMAND\r\n"); }
        return true;
    }

    /* ---- follow (on-board 2 kHz zero-latency electronic shaft) ---- */
    if (strcmp(args[0], "follow") == 0)
    {
        if (count == 2U && strcmp(args[1], "show") == 0)
        {
            App_GetFollowStatus(reply, (unsigned int)cap);
            return true;
        }
        if (count == 2U && strcmp(args[1], "off") == 0)
        {
            App_StopFollow();
            snprintf(reply, cap, "OK\r\n");
            return true;
        }
        if (count >= 3U && count <= 7U)
        {
            char *em, *es;
            unsigned long m_ax = strtoul(args[1], &em, 10);
            unsigned long s_ax = strtoul(args[2], &es, 10);
            if (*args[1] == '\0' || *em != '\0' || *args[2] == '\0' || *es != '\0')
            {
                snprintf(reply, cap, "ERR AXIS\r\n");
                return true;
            }
            float ratio = 1.0f, kp = 20.0f, max_vel = 80.0f, ff = 0.85f;
            if ((count >= 4U && !ParseFloat(args[3], &ratio)) ||
                (count >= 5U && !ParseFloat(args[4], &kp)) ||
                (count >= 6U && !ParseFloat(args[5], &max_vel)) ||
                (count >= 7U && !ParseFloat(args[6], &ff)))
            {
                snprintf(reply, cap, "ERR VALUE\r\n");
                return true;
            }
            const char *res = App_SetFollow((unsigned int)m_ax, (unsigned int)s_ax, ratio, kp, max_vel, ff);
            if (strcmp(res, "OK") == 0)
            {
                snprintf(reply, cap, "OK FOLLOW master=%lu slave=%lu ratio=%.6g kp=%.6g max_vel=%.6g ff=%.6g\r\n",
                         m_ax, s_ax, (double)ratio, (double)kp, (double)max_vel, (double)ff);
            }
            else
            {
                snprintf(reply, cap, "%s\r\n", res);
            }
            return true;
        }
        snprintf(reply, cap, "ERR COMMAND\r\n");
        return true;
    }

    const char *axis_str;
    if (strcmp(args[0], "param") == 0 || strcmp(args[0], "joint") == 0 || strcmp(args[0], "cogging") == 0)
    {
        if (count < 3U) { snprintf(reply, cap, "ERR COMMAND\r\n"); return true; }
        axis_str = args[2];
    }
    else
    {
        if (count < 2U) { snprintf(reply, cap, "ERR COMMAND\r\n"); return true; }
        bool short_target = (count == 2U) &&
                            (strcmp(args[0], "speed") == 0 ||
                             strcmp(args[0], "id") == 0 ||
                             strcmp(args[0], "iq") == 0);
        axis_str = short_target ? "0" : args[1];
    }

    char *end;
    unsigned long num = strtoul(axis_str, &end, 10);
    if (*axis_str == '\0' || *end != '\0' || num >= MOTOR_AXIS_COUNT)
    {
        snprintf(reply, cap, "ERR AXIS\r\n");
        return true;
    }
    unsigned int axis = (unsigned int)num;
    const ConfigState *st = ConfigStore_Get(axis);

    /* ---- diag ---- */
    if (strcmp(args[0], "diag") == 0 && count == 2U)
    {
        float vbus = NAN;
        MotorHwSample s = {0};
        EncoderSample enc = {0};
        (void)AdcMonitor_ReadBusVoltage(&vbus);
        (void)MotorHw_ReadSample(axis, &s);
        EncoderResult er = Encoder_ReadLatest(axis, &enc);
        snprintf(reply, cap,
                 "OK axis=%u state=%u init_stage=%u vbus=%.3f ia=%.4f ib=%.4f en=%u nrst=%u nflt=%u enc_st=%u mag=%u enc_raw=%u enc_deg=%.2f key=%u\r\n",
                 axis, (unsigned int)App_AxisState(axis), (unsigned int)MotorHw_InitStage(),
                 (double)vbus, (double)s.ia_a, (double)s.ib_a,
                 (unsigned int)MotorHw_ReadEnPin(axis),
                 (unsigned int)MotorHw_ReadNResetPin(axis),
                 (unsigned int)MotorHw_ReadNFault(axis),
                 (unsigned int)er, (unsigned int)enc.status,
                 (unsigned int)enc.angle_raw,
                 (double)(enc.angle_rad * 57.2957795f),
                 (unsigned int)MotorHw_ReadKeyPressed());
        return true;
    }

    /* ---- param ---- */
    if (strcmp(args[0], "param") == 0)
    {
        if (strcmp(args[1], "show") == 0 && count == 3U)
        {
            const MotorSettings *p = &st->params;
            const FocConfig *fc = Foc_GetConfig(axis);
            snprintf(reply, cap,
                "OK axis=%u saved=%u dirty=%u result=%u running=%u tuning_saved=%u tuning_result=%u\r\n"
                "phase_resistance_ohm=%.9g\r\nld_h=%.9g\r\nlq_h=%.9g\r\n"
                "flux_linkage_wb=%.9g\r\npole_pairs=%u\r\ncurrent_limit_a=%.9g\r\n"
                "speed_kp=%.9g\r\nspeed_ki=%.9g\r\ncalibrated=%u\r\n"
                "encoder_direction=%d\r\nelectrical_zero_rad=%.9g\r\n"
                "cogging_gain=%.9g\r\ncogging_valid=%u\r\n"
                "cogging_points=%u\r\ncogging_scale_a=0.001\r\n"
                "kp_d=%.6g\r\nki_d=%.6g\r\nkp_q=%.6g\r\nki_q=%.6g\r\nEND\r\n",
                axis, (unsigned int)st->saved, (unsigned int)st->dirty,
                (unsigned int)st->result, (unsigned int)((App_RunningAxes() >> axis) & 1U),
                (unsigned int)st->tuning_saved, (unsigned int)st->tuning_result,
                (double)p->phase_resistance_ohm, (double)p->ld_h, (double)p->lq_h,
                (double)p->flux_linkage_wb, p->pole_pairs, (double)p->current_limit_a,
                (double)p->speed_kp, (double)p->speed_ki, p->calibrated, p->encoder_direction,
                (double)p->electrical_zero_rad, (double)p->cogging_gain, p->cogging_valid, p->cogging_points,
                (double)fc->kp_d, (double)fc->ki_d, (double)fc->kp_q, (double)fc->ki_q);
            return true;
        }
        if (strcmp(args[1], "set") == 0 && count == 5U)
        {
            float v;
            snprintf(reply, cap, "%s",
                     (ParseFloat(args[4], &v) && ConfigStore_Set(axis, args[3], v))
                         ? "OK STAGED\r\n"
                         : "ERR PARAMETER\r\n");
            return true;
        }
        if (count == 3U && (strcmp(args[1], "save") == 0 || strcmp(args[1], "reload") == 0))
        {
            if (App_RunningAxes() != 0U) { snprintf(reply, cap, "ERR STOP_BOTH_AXES\r\n"); return true; }
            ConfigResult res;
            if (strcmp(args[1], "save") == 0)
            {
                MotorSettings params = st->params;
                params.calibrated = 0U;
                params.cogging_valid = 0U;
                params.cogging_crc = 0U;
                res = ConfigStore_Save(axis, &params);
                if (res == CONFIG_OK) { ConfigStore_Apply(axis); }
            }
            else
            {
                res = ConfigStore_Load(axis);
                ConfigStore_Apply(axis);
            }
            snprintf(reply, cap, "%s", StoreReply(res));
            return true;
        }
        snprintf(reply, cap, "ERR COMMAND\r\n");
        return true;
    }

    if (strcmp(args[0], "tune") == 0 && count == 5U)
    {
        float v[3];
        if (!ParseFloat(args[2], &v[0]) || !ParseFloat(args[3], &v[1]) || !ParseFloat(args[4], &v[2]))
        {
            snprintf(reply, cap, "ERR VALUE\r\n");
            return true;
        }
        snprintf(reply, cap, "%s", StoreReply(ConfigStore_StartTuning(axis, v[0], v[1], v[2])));
        return true;
    }

    if (strcmp(args[0], "cogging") == 0 && strcmp(args[1], "calibrate") == 0 && count == 3U)
    {
        return StartCoggingOnly(axis, reply, cap);
    }
    if (strcmp(args[0], "calibrate") == 0 && count == 2U)
    {
        return StartFullCalibration(axis, reply, cap);
    }

    if (strcmp(args[0], "enable") == 0 && count == 3U)
    {
        if (strcmp(args[2], "0") != 0 && strcmp(args[2], "1") != 0)
        {
            snprintf(reply, cap, "ERR ENABLE_VALUE\r\n");
            return true;
        }
        if (args[2][0] == '0') { App_DisableOutputs((uint8_t)(1U << axis)); }
        else                   { (void)App_EnableOutputs((uint8_t)(1U << axis)); }

        unsigned int en = (App_RunningAxes() >> axis) & 1U;
        if (en == (unsigned int)(args[2][0] - '0'))
        {
            snprintf(reply, cap, "OK ENABLE axis=%u state=%u\r\n", axis, en);
        }
        else
        {
            const char *reason = !st->saved ? "UNSAVED" :
                                 st->dirty ? "UNSAVED_CHANGES" :
                                 !st->params.calibrated ? "UNCALIBRATED" :
                                 ((App_FaultAxes() & (1U << axis)) != 0U) ? "FAULT" : "NOT_READY";
            snprintf(reply, cap, "ERR ENABLE axis=%u state=%u reason=%s\r\n", axis, en, reason);
        }
        return true;
    }
    if (strcmp(args[0], "stop") == 0 && count == 2U)
    {
        App_DisableOutputs((uint8_t)(1U << axis));
        snprintf(reply, cap, "OK\r\n");
        return true;
    }
    if (strcmp(args[0], "start") == 0 && count == 2U)
    {
        snprintf(reply, cap, "%s",
                 ((App_EnableOutputs((uint8_t)(1U << axis)) & (1U << axis)) != 0U)
                     ? "OK\r\n"
                     : "ERR NOT_READY\r\n");
        return true;
    }
    if (strcmp(args[0], "joint") == 0)
    {
        if (count == 3U && strcmp(args[1], "show") == 0)
        {
            const JointSettings *j = &st->joint;
            snprintf(reply, cap, "OK axis=%u gear_ratio=%.9g pos_kp=%.9g max_vel_rad_s=%.9g\r\n",
                     axis, (double)j->gear_ratio, (double)j->pos_kp, (double)j->max_vel_rad_s);
            return true;
        }
        if (count == 5U && strcmp(args[1], "set") == 0)
        {
            float value;
            bool ok = ParseFloat(args[4], &value) && ConfigStore_SetJoint(axis, args[3], value);
            snprintf(reply, cap, "%s\r\n", ok ? "OK" : "ERR VALUE");
            return true;
        }
        if (count == 3U && strcmp(args[1], "save") == 0)
        {
            snprintf(reply, cap, "%s", StoreReply(ConfigStore_StartJoint(axis)));
            return true;
        }
    }
    if (strcmp(args[0], "zero") == 0 && count == 2U)
    {
        const char *result = Foc_GetMode(axis) == FOC_MODE_POSITION ? "ERR POS_ACTIVE" :
                             Encoder_SetZero(axis) ? "OK" : "ERR POSITION_LOST";
        snprintf(reply, cap, "%s\r\n", result);
        return true;
    }
    if (strcmp(args[0], "position") == 0 && count == 3U)
    {
        float p_rad;
        if (!ParseFloat(args[2], &p_rad))
        {
            snprintf(reply, cap, "ERR VALUE\r\n");
            return true;
        }
        snprintf(reply, cap, "%s\r\n", App_SetPositionTarget(axis, p_rad));
        return true;
    }

    if ((strcmp(args[0], "speed") == 0 || strcmp(args[0], "id") == 0 || strcmp(args[0], "iq") == 0) &&
        (count == 2U || count == 3U))
    {
        float v;
        if (!ParseFloat(args[count - 1U], &v)) { snprintf(reply, cap, "ERR VALUE\r\n"); return true; }
        if (strcmp(args[0], "speed") == 0)
        {
            snprintf(reply, cap, "%s\r\n", App_SetSpeedTarget(axis, v));
            return true;
        }
        if (App_AxisState(axis) != AXIS_RUNNING) { snprintf(reply, cap, "ERR STOPPED\r\n"); return true; }
        if (fabsf(v) > Foc_GetConfig(axis)->current_limit_a)
        {
            snprintf(reply, cap, "ERR CURRENT_LIMIT\r\n");
            return true;
        }
        uint32_t saved = Board_EnterCritical();
        if (App_AxisState(axis) != AXIS_RUNNING)
        {
            Board_ExitCritical(saved);
            snprintf(reply, cap, "ERR STOPPED\r\n");
            return true;
        }
        App_StopFollowIfSlave(axis);
        Foc_SetCurrentTarget(axis, args[0][1] == 'd' ? v : 0.0f,
                             args[0][1] == 'q' ? v : 0.0f);
        Board_ExitCritical(saved);
        snprintf(reply, cap, "OK\r\n");
        return true;
    }

    snprintf(reply, cap, "ERR COMMAND\r\n");
    return true;
}
