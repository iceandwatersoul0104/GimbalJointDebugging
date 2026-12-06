#ifndef CRC16_H
#define CRC16_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CRC-16/MCRF4XX: init = 0xFFFF, reflected poly = 0x8408, no final XOR.
   Standard check vector "123456789" -> 0x6F91. */
static inline uint16_t Crc16_Mcrf4xx(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    size_t i;

    for (i = 0U; i < len; ++i)
    {
        uint8_t bit;
        crc ^= (uint16_t)data[i];
        for (bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 1U) != 0U)
            {
                crc = (uint16_t)((crc >> 1U) ^ 0x8408U);
            }
            else
            {
                crc = (uint16_t)(crc >> 1U);
            }
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif

#endif /* CRC16_H */
