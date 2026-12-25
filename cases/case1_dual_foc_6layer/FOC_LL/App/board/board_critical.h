/**
 * @file board_critical.h
 * @brief 板级共享数据的短临界区工具。
 */
#ifndef BOARD_CRITICAL_H
#define BOARD_CRITICAL_H

#include "main.h"

/** @brief 保存 PRIMASK 并屏蔽可屏蔽中断，返回进入前的掩码。 */
static inline uint32_t Board_EnterCritical(void)
{
    uint32_t saved_mask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return saved_mask;
}

/** @brief 恢复进入临界区时保存的 PRIMASK。 */
static inline void Board_ExitCritical(uint32_t saved_mask)
{
    __DMB();
    __set_PRIMASK(saved_mask);
}

#endif
