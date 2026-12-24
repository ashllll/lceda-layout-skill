/**
 * @file flash_store.c
 * @brief STM32G474RBT6 内部 Flash 单页擦写（单 Bank，2 KB/页，双字编程）。
 */
#include "flash_store.h"
#include "adc_current.h"
#include "foc_board_config.h"
#include "main.h"
#include <string.h>

static uint32_t PageAddress(uint32_t page_index)
{
    return FLASH_BASE + page_index * FLASH_STORE_PAGE_SIZE;
}

static bool PageAllowed(uint32_t page_index)
{
    return page_index >= FOC_FLASH_M0_PAGE && page_index <= 31U;
}

bool FlashStore_Read(uint32_t page_index, uint32_t offset, void *buf, uint32_t len)
{
    if (!PageAllowed(page_index) || buf == NULL || offset > FLASH_STORE_PAGE_SIZE ||
        len > (FLASH_STORE_PAGE_SIZE - offset))
    {
        return false;
    }
    memcpy(buf, (const void *)(PageAddress(page_index) + offset), len);
    return true;
}

bool FlashStore_WritePage(uint32_t page_index, const void *data, uint32_t len)
{
    if (!PageAllowed(page_index) || data == NULL || len == 0U || len > FLASH_STORE_PAGE_SIZE)
    {
        return false;
    }

    uint32_t base = PageAddress(page_index);
    uint32_t page_error = 0U;
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_PAGES,
        .Banks = FLASH_BANK_1,
        .Page = page_index,
        .NbPages = 1U
    };

    if (HAL_FLASH_Unlock() != HAL_OK) { return false; }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    bool dcache_was_on = ((FLASH->ACR & FLASH_ACR_DCEN) != 0U);
    if (dcache_was_on)
    {
        __HAL_FLASH_DATA_CACHE_DISABLE();
        __HAL_FLASH_DATA_CACHE_RESET();
    }

    bool ok = (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK);
    const uint8_t *src = (const uint8_t *)data;
    uint32_t off = 0U;
    while (ok && off < len)
    {
        uint64_t dword = 0xFFFFFFFFFFFFFFFFULL;
        uint32_t chunk = len - off;
        if (chunk > 8U) { chunk = 8U; }
        memcpy(&dword, src + off, chunk);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, base + off, dword) != HAL_OK)
        {
            ok = false;
            break;
        }
        off += 8U;
    }

    if (ok)
    {
        ok = (memcmp((const void *)base, data, len) == 0);
    }

    if (dcache_was_on)
    {
        __HAL_FLASH_DATA_CACHE_RESET();
        __HAL_FLASH_DATA_CACHE_ENABLE();
    }
    (void)HAL_FLASH_Lock();
    AdcCurrent_ClearFaults();
    return ok;
}
