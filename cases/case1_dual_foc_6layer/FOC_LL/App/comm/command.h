/**
 * @file command.h
 * @brief 文本命令解析与非阻塞异步任务协调（calibrate / cogging / tune）。
 */
#ifndef COMMAND_H
#define COMMAND_H

#include "motor_calibration.h"
#include <stdbool.h>
#include <stddef.h>

typedef enum
{
    COMMAND_CAL_IDLE = 0, /* 当前无命令触发的标定流程 */
    COMMAND_CAL_ZERO,     /* 正在执行电角度零位与方向标定阶段 */
    COMMAND_CAL_COGGING   /* 正在执行齿槽转矩补偿表标定阶段 */
} CommandCalibrationStage;

/** @brief 原地解析并执行文本命令，返回 true 表示可立即发送应答。 */
bool Command_Start(char *line, char *reply, size_t capacity);
/** @brief 推进异步命令，在最终应答就绪时返回 true。 */
bool Command_Poll(char *reply, size_t capacity);

/** @brief 判断是否有尚未结束的异步命令。 */
bool Command_IsBusy(void);
/** @brief 返回当前命令所处的标定阶段，供上报进度。 */
CommandCalibrationStage Command_CalibrationStage(void);

#endif
