/* 实例表与离线记录共用同一种 CRC32 算法。 */
#ifndef FLASH_CRC_H
#define FLASH_CRC_H

#include <stdint.h>

static uint32_t Flash_Crc32(const void *data, uint32_t length)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t bit;

    while (length-- != 0U)
    {
        crc ^= *p++;
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

#endif
