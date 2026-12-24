/**
 * @file cogging.c
 * @brief 齿槽电流前馈查表与线性插值。
 */
#include "cogging.h"
#include "motor_hw.h"
#include <math.h>

static int16_t tables[MOTOR_AXIS_COUNT][COGGING_POINTS];
static float gains[MOTOR_AXIS_COUNT];

/** @brief 返回指定轴可读写的齿槽补偿表。 */
int16_t *Cogging_Table(unsigned int axis) { return tables[axis]; }

/** @brief 设置指定轴的齿槽前馈增益，零增益关闭补偿。 */
void Cogging_SetGain(unsigned int axis, float gain)
{
    gains[axis] = gain;
}

/** @brief 按机械角对相邻表项作线性插值，返回带增益的补偿电流（A）。 */
float Cogging_Current(unsigned int axis, float mechanical_angle_rad)
{
    float position, fraction;
    unsigned int index, next;
    if (gains[axis] == 0.0f) { return 0.0f; }
    position = mechanical_angle_rad * (COGGING_POINTS / 6.2831853071795865f);
    index = (unsigned int)position;
    fraction = position - (float)index;
    index %= COGGING_POINTS;
    next = (index + 1U) % COGGING_POINTS;
    return ((float)tables[axis][index] + fraction * (float)(tables[axis][next] - tables[axis][index])) *
           COGGING_SCALE_A * gains[axis];
}
