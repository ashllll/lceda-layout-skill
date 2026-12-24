/**
 * @file flash_store.h
 * @brief STM32G474 内部 Flash 持久化接口（使用末 4 页 0x0801E000..0x0801FFFF，无需外置 EEPROM）。
 */
#ifndef FLASH_STORE_H
#define FLASH_STORE_H

#include <stdbool.h>
#include <stdint.h>

#define FLASH_STORE_PAGE_SIZE 4096U

/** @brief 读取指定 Flash 页数据到 buf（offset 任意，len 任意，不超过页大小）。 */
bool FlashStore_Read(uint32_t page_index, uint32_t offset, void *buf, uint32_t len);

/** @brief 擦除并整页写入 Flash 页（data 长度须为 8 字节对齐且 <= 2048 字节）。 */
bool FlashStore_WritePage(uint32_t page_index, const void *data, uint32_t len);

#endif
