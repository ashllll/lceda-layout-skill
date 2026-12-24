/**
 * @file config_store.c
 * @brief STM32G474 内部 Flash 配置存储（Page 60=M0, Page 61=M1, Page 62=CAN, 魔数 MFC3）。
 */
#include "config_store.h"
#include "foc_board_config.h"
#include "flash_store.h"
#include "board_critical.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define AXIS_PAGE_MAGIC  0x3343464DU /* "MFC3" */
#define AXIS_PAGE_VER    1U
#define CAN_PAGE_MAGIC   0x314E4143U /* "CAN1" */
#define CAN_PAGE_VER     1U
#define TWO_PI_F         6.2831853071795865f

typedef struct
{
    uint32_t magic;
    uint32_t version;
    MotorSettings params;
    JointSettings joint;
    int16_t cogging[CONFIG_COGGING_POINTS];
    uint32_t crc32;
    uint32_t pad; /* 8 字节对齐 */
} AxisFlashPage;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint8_t node_id;
    uint8_t reserved;
    uint16_t timeout_ms;
    uint32_t crc32;
} CanFlashPage;

static ConfigState states[MOTOR_AXIS_COUNT];
static CanSettings can_settings;
static AxisFlashPage page_buf; /* 静态复用避免占用栈空间 */

static uint32_t AxisPageIdx(unsigned int axis)
{
    return (axis == MOTOR_AXIS_M0) ? FOC_FLASH_M0_PAGE : FOC_FLASH_M1_PAGE;
}

static uint32_t Crc32(const void *buf, unsigned int size)
{
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t crc = 0xFFFFFFFFU;
    while (size-- > 0U)
    {
        crc ^= *p++;
        for (unsigned int i = 0U; i < 8U; ++i)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

static void SetDefaults(MotorSettings *p)
{
    FocConfig cfg;
    Foc_DefaultConfig(&cfg);
    memset(p, 0, sizeof(*p));
    p->phase_resistance_ohm = MOTOR_DEFAULT_R_PHASE_OHM;
    p->ld_h = cfg.ld_h;
    p->lq_h = cfg.lq_h;
    p->flux_linkage_wb = cfg.flux_linkage_wb;
    p->current_limit_a = cfg.current_limit_a;
    p->speed_kp = cfg.speed_kp;
    p->speed_ki = cfg.speed_ki;
    p->pole_pairs = cfg.pole_pairs;
    p->encoder_direction = 1;
    p->cogging_gain = 1.0f;
    p->cogging_points = CONFIG_COGGING_POINTS;
}

static bool TuningValid(float kp, float ki, float gain)
{
    return isfinite(kp) && kp >= 0.0f &&
           isfinite(ki) && ki >= 0.0f &&
           isfinite(gain) && gain >= 0.0f;
}

static bool SettingsValid(const MotorSettings *p)
{
    return isfinite(p->phase_resistance_ohm) && p->phase_resistance_ohm > 0.0f &&
           isfinite(p->ld_h) && p->ld_h > 0.0f &&
           isfinite(p->lq_h) && p->lq_h > 0.0f &&
           isfinite(p->flux_linkage_wb) && p->flux_linkage_wb >= 0.0f &&
           isfinite(p->current_limit_a) && p->current_limit_a > 0.0f &&
           p->current_limit_a <= FOC_MAX_CONFIG_CURRENT_A &&
           TuningValid(p->speed_kp, p->speed_ki, p->cogging_gain) &&
           p->pole_pairs != 0U &&
           (p->encoder_direction == 1 || p->encoder_direction == -1) &&
           isfinite(p->electrical_zero_rad) &&
           p->electrical_zero_rad >= 0.0f && p->electrical_zero_rad < TWO_PI_F &&
           p->calibrated <= 1U && p->cogging_valid <= 1U &&
           p->cogging_points == CONFIG_COGGING_POINTS &&
           (!p->cogging_valid || p->calibrated);
}

static bool JointValid(const JointSettings *j)
{
    return isfinite(j->gear_ratio) && fabsf(j->gear_ratio) >= 0.01f &&
           isfinite(j->pos_kp) && j->pos_kp >= 0.0f &&
           isfinite(j->max_vel_rad_s) && j->max_vel_rad_s > 0.0f;
}

static ConfigResult WriteAxisPage(unsigned int axis)
{
    memset(&page_buf, 0, sizeof(page_buf));
    page_buf.magic = AXIS_PAGE_MAGIC;
    page_buf.version = AXIS_PAGE_VER;
    page_buf.params = states[axis].params;
    page_buf.joint = states[axis].joint;
    memcpy(page_buf.cogging, Cogging_Table(axis), sizeof(page_buf.cogging));
    page_buf.crc32 = Crc32(&page_buf, offsetof(AxisFlashPage, crc32));
    return FlashStore_WritePage(AxisPageIdx(axis), &page_buf, sizeof(page_buf))
               ? CONFIG_OK
               : CONFIG_IO_ERROR;
}

static void LoadCan(void)
{
    CanFlashPage page;
    can_settings = (CanSettings){1U, 0U};
    if (FlashStore_Read(FOC_FLASH_CAN_PAGE, 0U, &page, sizeof(page)) &&
        page.magic == CAN_PAGE_MAGIC && page.version == CAN_PAGE_VER &&
        page.crc32 == Crc32(&page, offsetof(CanFlashPage, crc32)) &&
        page.node_id >= 1U && page.node_id <= 127U &&
        (page.timeout_ms == 0U || (page.timeout_ms >= 50U && page.timeout_ms <= 10000U)))
    {
        can_settings.node_id = page.node_id;
        can_settings.timeout_ms = page.timeout_ms;
    }
}

void ConfigStore_Init(void)
{
    LoadCan();
    for (unsigned int i = 0U; i < MOTOR_AXIS_COUNT; ++i)
    {
        (void)ConfigStore_Load(i);
        ConfigStore_Apply(i);
    }
}

const ConfigState *ConfigStore_Get(unsigned int axis) { return &states[axis]; }

ConfigResult ConfigStore_Load(unsigned int axis)
{
    ConfigState *st = &states[axis];
    st->saved = false;
    st->dirty = false;
    st->tuning_saved = false;
    st->joint = (JointSettings){.gear_ratio = 1.0f, .pos_kp = 5.0f, .max_vel_rad_s = 10.0f};
    SetDefaults(&st->params);

    if (!FlashStore_Read(AxisPageIdx(axis), 0U, &page_buf, sizeof(page_buf)))
    {
        return st->result = CONFIG_IO_ERROR;
    }
    if (page_buf.magic != AXIS_PAGE_MAGIC || page_buf.version != AXIS_PAGE_VER ||
        page_buf.crc32 != Crc32(&page_buf, offsetof(AxisFlashPage, crc32)) ||
        !SettingsValid(&page_buf.params))
    {
        return st->result = st->tuning_result = CONFIG_INVALID;
    }

    st->params = page_buf.params;
    if (JointValid(&page_buf.joint)) { st->joint = page_buf.joint; }
    if (st->params.cogging_valid)
    {
        uint32_t bytes = CONFIG_COGGING_POINTS * sizeof(int16_t);
        if (Crc32(page_buf.cogging, bytes) == st->params.cogging_crc)
        {
            memcpy(Cogging_Table(axis), page_buf.cogging, bytes);
        }
        else
        {
            st->params.cogging_valid = 0U;
        }
    }
    st->saved = true;
    st->tuning_saved = true;
    return st->result = st->tuning_result = CONFIG_OK;
}

bool ConfigStore_Set(unsigned int axis, const char *name, float value)
{
    MotorSettings next = states[axis].params;
    if (!isfinite(value)) { return false; }

    if (strcmp(name, "pole_pairs") == 0)
    {
        if (value < 1.0f || value > 65535.0f || floorf(value) != value) { return false; }
        next.pole_pairs = (uint16_t)value;
    }
    else if (strcmp(name, "phase_resistance_ohm") == 0) { next.phase_resistance_ohm = value; }
    else if (strcmp(name, "ld_h") == 0)                 { next.ld_h = value; }
    else if (strcmp(name, "lq_h") == 0)                 { next.lq_h = value; }
    else if (strcmp(name, "flux_linkage_wb") == 0)      { next.flux_linkage_wb = value; }
    else if (strcmp(name, "current_limit_a") == 0)      { next.current_limit_a = value; }
    else { return false; }

    if (!SettingsValid(&next)) { return false; }
    states[axis].params = next;
    states[axis].dirty = true;
    return true;
}

ConfigResult ConfigStore_Save(unsigned int axis, const MotorSettings *params)
{
    ConfigState *st = &states[axis];
    if (!SettingsValid(params)) { return CONFIG_INVALID; }
    st->params = *params;
    ConfigResult res = WriteAxisPage(axis);
    if (res == CONFIG_OK)
    {
        st->dirty = false;
        st->saved = true;
        st->tuning_saved = true;
        st->tuning_result = CONFIG_OK;
    }
    return st->result = res;
}

ConfigResult ConfigStore_SaveCogging(unsigned int axis, const MotorSettings *zero)
{
    MotorSettings params = *zero;
    uint32_t bytes = CONFIG_COGGING_POINTS * sizeof(int16_t);
    params.cogging_crc = Crc32(Cogging_Table(axis), bytes);
    params.cogging_valid = 1U;
    return ConfigStore_Save(axis, &params);
}

ConfigResult ConfigStore_StartTuning(unsigned int axis, float kp, float ki, float gain)
{
    ConfigState *st = &states[axis];
    if (!TuningValid(kp, ki, gain)) { return CONFIG_INVALID; }
    st->params.speed_kp = kp;
    st->params.speed_ki = ki;
    st->params.cogging_gain = gain;
    ConfigResult res = WriteAxisPage(axis);
    if (res == CONFIG_OK)
    {
        uint32_t saved = Board_EnterCritical();
        Foc_SetSpeedGains(axis, kp, ki);
        Cogging_SetGain(axis, (st->params.calibrated && st->params.cogging_valid) ? gain : 0.0f);
        Board_ExitCritical(saved);
        st->tuning_saved = true;
    }
    return st->tuning_result = res;
}

ConfigResult ConfigStore_PollTuning(void) { return states[0].tuning_result; }

bool ConfigStore_SetJoint(unsigned int axis, const char *name, float value)
{
    if (Foc_GetMode(axis) == FOC_MODE_POSITION) { return false; }
    JointSettings next = states[axis].joint;
    if (strcmp(name, "gear_ratio") == 0)         { next.gear_ratio = value; }
    else if (strcmp(name, "pos_kp") == 0)        { next.pos_kp = value; }
    else if (strcmp(name, "max_vel_rad_s") == 0) { next.max_vel_rad_s = value; }
    else { return false; }
    if (!JointValid(&next)) { return false; }
    states[axis].joint = next;
    return true;
}

ConfigResult ConfigStore_StartJoint(unsigned int axis)
{
    return WriteAxisPage(axis);
}

ConfigResult ConfigStore_PollJoint(void) { return CONFIG_OK; }

const CanSettings *ConfigStore_GetCan(void) { return &can_settings; }

bool ConfigStore_SetCan(const char *name, uint32_t value)
{
    if (strcmp(name, "id") == 0 && value >= 1U && value <= 127U)
    {
        can_settings.node_id = (uint8_t)value;
        return true;
    }
    if (strcmp(name, "timeout") == 0 && (value == 0U || (value >= 50U && value <= 10000U)))
    {
        can_settings.timeout_ms = (uint16_t)value;
        return true;
    }
    return false;
}

ConfigResult ConfigStore_StartCan(void)
{
    CanFlashPage page = {CAN_PAGE_MAGIC, CAN_PAGE_VER, can_settings.node_id, 0U, can_settings.timeout_ms, 0U};
    page.crc32 = Crc32(&page, offsetof(CanFlashPage, crc32));
    return FlashStore_WritePage(FOC_FLASH_CAN_PAGE, &page, sizeof(page)) ? CONFIG_OK : CONFIG_IO_ERROR;
}

ConfigResult ConfigStore_PollCan(void) { return CONFIG_OK; }

void ConfigStore_Apply(unsigned int axis)
{
    FocConfig cfg;
    const MotorSettings *p = &states[axis].params;
    Foc_DefaultConfig(&cfg);
    cfg.ld_h = p->ld_h;
    cfg.lq_h = p->lq_h;
    cfg.flux_linkage_wb = p->flux_linkage_wb;
    cfg.current_limit_a = p->current_limit_a;
    cfg.speed_kp = p->speed_kp;
    cfg.speed_ki = p->speed_ki;
    cfg.pole_pairs = p->pole_pairs;
    cfg.encoder_direction = p->encoder_direction;
    cfg.electrical_zero_rad = p->electrical_zero_rad;
    Foc_ComputeCurrentGains(&cfg, p->phase_resistance_ohm);
    Foc_Configure(axis, &cfg);
    Cogging_SetGain(axis, (p->calibrated && p->cogging_valid) ? p->cogging_gain : 0.0f);
}
