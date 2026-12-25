/**
 * @file cogging.h
 * @brief 原始机械角度索引的齿槽电流前馈，表按正电机转矩方向定义。
 */
#ifndef COGGING_H
#define COGGING_H

#include <stdint.h>
#include <stdbool.h>

#define COGGING_POINTS  512U
#define COGGING_SCALE_A 0.001f

/** @brief 返回指定轴可读写的齿槽补偿表。 */
int16_t *Cogging_Table(unsigned int axis);
/** @brief 设置指定轴的齿槽前馈增益，零增益关闭补偿。 */
void Cogging_SetGain(unsigned int axis, float gain);
/** @brief 按机械角对相邻表项作线性插值，返回带增益的补偿电流（A）。 */
float Cogging_Current(unsigned int axis, float mechanical_angle_rad);

#endif
