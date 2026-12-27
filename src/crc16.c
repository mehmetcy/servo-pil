#include "crc16.h"

uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
    uint32_t c = (uint32_t)crc ^ ((uint32_t)byte << 8);

    for (uint8_t i = 0U; i < 8U; i++) {
        c = ((c & 0x8000U) != 0U) ? ((c << 1) ^ 0x1021U) : (c << 1);
    }
    return (uint16_t)(c & 0xFFFFU);
}

uint16_t crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = CRC16_INIT;

    for (size_t i = 0U; i < len; i++) {
        crc = crc16_update(crc, data[i]);
    }
    return crc;
}
