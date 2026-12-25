/**
 * @file app.h
 * @brief 双轴独立状态机、启动/停机与运行保护接口。
 */
#ifndef APP_H
#define APP_H

#include "motor_hw.h"
#include <stdbool.h>
#include <stdint.h>

const char *App_SetSpeedTarget(unsigned int axis, float rpm);
float App_JointVelocity(unsigned int axis, const MotorHwSample *s);
float App_MotorSpeedRpm(unsigned int axis, const MotorHwSample *s);

#define APP_BUS_MIN_V FOC_BUS_MIN_V
#define APP_BUS_MAX_V FOC_BUS_MAX_V

typedef enum
{
    AXIS_OFF = 0,       /* 硬件未就绪 */
    AXIS_IDLE,          /* 就绪待机，MOE 关闭 */
    AXIS_CAL_ZERO,      /* 零位标定中（开环电压输出） */
    AXIS_RUNNING,       /* 闭环运行中 */
    AXIS_FAULT          /* 故障停机 */
} AxisState;

/** @brief 校验并下发关节位置目标（rad），返回 OK 或错误应答。 */
const char *App_SetPositionTarget(unsigned int axis, float p_rad);
/** @brief 按多圈计数、外推角及传动比计算关节位置（rad）。 */
float App_JointPosition(unsigned int axis, const MotorHwSample *sample);
/** @brief 读取指定轴当前的关节目标位置（rad）。 */
float App_PositionTarget(unsigned int axis);
/** @brief 开启板载 2 kHz 零延迟电子齿轮随动（master 自由手拧 -> slave 实时跟踪）。 */
const char *App_SetFollow(unsigned int master, unsigned int slave, float ratio,
                          float pos_kp, float max_vel_m, float vel_ff_gain);
/** @brief 关闭板载电子齿轮随动（仅当从轴匹配时关闭）。 */
void App_StopFollowIfSlave(unsigned int axis);
/** @brief 关闭板载电子齿轮随动。 */
void App_StopFollow(void);
/** @brief 格式化输出当前电子齿轮随动状态。 */
void App_GetFollowStatus(char *buf, unsigned int cap);
/** @brief 初始化双轴应用状态、配置和控制模块。 */
void App_Init(void);
/** @brief 在主循环中推进启动、保护恢复、标定和通信任务。 */
void App_Poll(void);

/** @brief 按位掩码请求正常运行，返回所选轴中已运行的轴掩码。 */
uint8_t App_EnableOutputs(uint8_t axes);
/** @brief 为指定轴请求标定运行，返回获准运行的轴掩码。 */
uint8_t App_EnableCalibration(unsigned int axis);
/** @brief 关闭掩码所选轴的输出并复位控制状态。 */
void App_DisableOutputs(uint8_t axes);

/* 零位标定状态切换（内部使用）。 */
/** @brief 检查指定轴是否可进入找零状态并使能标定输出。 */
bool App_BeginZeroCalibration(unsigned int axis);
/** @brief 结束电角度找零并关闭输出，根据故障位更新轴状态。 */
void App_EndZeroCalibration(unsigned int axis, uint32_t faults);

/** @brief 返回指定轴当前的应用状态。 */
AxisState App_AxisState(unsigned int axis);
/** @brief 返回处于运行状态的轴掩码。 */
uint8_t App_RunningAxes(void);
/** @brief 返回处于故障状态的轴掩码。 */
uint8_t App_FaultAxes(void);
/** @brief 返回指定轴锁存的故障原因位。 */
uint32_t App_FaultReason(unsigned int axis);

#endif
