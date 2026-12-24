/**
 * @file config_store.h
 * @brief 双轴电机参数、调参、关节、CAN 与齿槽表内部 Flash 存储（无需外置 EEPROM）。
 */
#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include "foc.h"
#include "cogging.h"

#define CONFIG_COGGING_POINTS  COGGING_POINTS
#define CONFIG_COGGING_SCALE_A COGGING_SCALE_A

typedef struct
{
    float gear_ratio;
    float pos_kp;
    float max_vel_rad_s;
} JointSettings;

typedef struct
{
    uint8_t node_id;
    uint16_t timeout_ms;
} CanSettings;

typedef struct
{
    float phase_resistance_ohm;
    float ld_h;
    float lq_h;
    float flux_linkage_wb;
    float current_limit_a;
    float speed_kp;
    float speed_ki;
    float electrical_zero_rad;
    float cogging_gain;
    uint16_t pole_pairs;
    int8_t encoder_direction;
    uint8_t calibrated;
    uint8_t cogging_valid;
    uint16_t cogging_points;
    uint32_t cogging_crc;
} MotorSettings;

typedef enum
{
    CONFIG_OK = 0,
    CONFIG_INVALID,
    CONFIG_IO_ERROR,
    CONFIG_VERIFY_ERROR,
    CONFIG_PENDING
} ConfigResult;

typedef struct
{
    JointSettings joint;
    MotorSettings params;
    bool saved;
    bool dirty;
    ConfigResult result;
    bool tuning_saved;
    ConfigResult tuning_result;
} ConfigState;

void ConfigStore_Init(void);
const ConfigState *ConfigStore_Get(unsigned int axis);
ConfigResult ConfigStore_Load(unsigned int axis);
bool ConfigStore_Set(unsigned int axis, const char *name, float value);
ConfigResult ConfigStore_Save(unsigned int axis, const MotorSettings *params);
ConfigResult ConfigStore_SaveCogging(unsigned int axis, const MotorSettings *zero);
ConfigResult ConfigStore_StartTuning(unsigned int axis, float kp, float ki, float gain);
ConfigResult ConfigStore_PollTuning(void);
bool ConfigStore_SetJoint(unsigned int axis, const char *name, float value);
ConfigResult ConfigStore_StartJoint(unsigned int axis);
ConfigResult ConfigStore_PollJoint(void);
const CanSettings *ConfigStore_GetCan(void);
bool ConfigStore_SetCan(const char *name, uint32_t value);
ConfigResult ConfigStore_StartCan(void);
ConfigResult ConfigStore_PollCan(void);
void ConfigStore_Apply(unsigned int axis);

#endif
