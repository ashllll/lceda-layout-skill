/**
 * @file motor_calibration.h
 * @brief 非阻塞电角零位/方向标定与低速双向齿槽标定。
 */
#ifndef MOTOR_CALIBRATION_H
#define MOTOR_CALIBRATION_H

#include "foc.h"
#include <stdbool.h>

typedef enum
{
    MOTOR_CALIBRATION_OK = 0,           /* 零位标定成功 */
    MOTOR_CALIBRATION_INVALID_ARGUMENT, /* 传入轴号、配置或极对数无效 */
    MOTOR_CALIBRATION_BUSY,             /* 已有其他标定任务正在进行 */
    MOTOR_CALIBRATION_NOT_READY,        /* 目标轴尚未就绪（如仍处于 OFF 或过温） */
    MOTOR_CALIBRATION_FEEDBACK_ERROR,   /* 编码器或电流反馈读取异常 */
    MOTOR_CALIBRATION_BUS_VOLTAGE,      /* 标定过程中触发母线欠压或过压 */
    MOTOR_CALIBRATION_OVERCURRENT,      /* 标定过程中触发相电流过流 */
    MOTOR_CALIBRATION_OUTPUT_ERROR,     /* 功率输出使能失败或驱动器报错 */
    MOTOR_CALIBRATION_NO_MOVEMENT,      /* 扫角期间转子几乎未转动（堵转/断线/未上电） */
    MOTOR_CALIBRATION_TRACKING_ERROR,   /* 正反转位移方向未反向，或角度变化与极对数理论值偏差超 20% */
    MOTOR_CALIBRATION_STORAGE_ERROR     /* 标定结果写入 EEPROM 失败 */
} MotorCalibrationResult;

typedef enum
{
    COGGING_CAL_OK = 0,    /* 齿槽标定成功 */
    COGGING_CAL_OUTPUT,    /* 齿槽标定使能输出失败或中途发生运行故障 */
    COGGING_CAL_FEEDBACK,  /* 采集期间编码器或 FOC 反馈无效 */
    COGGING_CAL_TIMEOUT,   /* 稳速（10 s）或采表（30 s）超时 */
    COGGING_CAL_COVERAGE,  /* 机械角分格未全部采到样本，覆盖率不足 */
    COGGING_CAL_CURRENT    /* 齿槽补偿表计算出的电流幅值超过限流值 */
} CoggingCalibrationResult;

/** @brief 请求以给定 FOC 配置启动指定轴的零位和方向标定。 */
bool MotorCalibration_StartZero(unsigned int axis, const FocConfig *config);
/** @brief 请求启动指定轴的双向齿槽补偿表标定。 */
bool MotorCalibration_StartCogging(unsigned int axis);
/** @brief 按当前阶段推进零位或齿槽标定状态机。 */
void MotorCalibration_Poll(void);
/** @brief 将指定轴的运行故障传给当前标定任务。 */
void MotorCalibration_OnFault(unsigned int axis, uint32_t faults);

/** @brief 返回正在标定的轴号，空闲时返回 -1。 */
int MotorCalibration_ActiveAxis(void);
/** @brief 判断是否有零位或齿槽标定正在执行。 */
bool MotorCalibration_IsBusy(void);
/** @brief 读取找零结果，并通过输出参数取得方向及零偏（rad）。 */
MotorCalibrationResult MotorCalibration_ZeroResult(int8_t *direction, float *zero_rad);
/** @brief 返回最近一次齿槽标定的结果状态。 */
CoggingCalibrationResult MotorCalibration_CoggingResult(void);

#endif
