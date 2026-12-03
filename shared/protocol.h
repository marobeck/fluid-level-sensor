#pragma once
#include <stdint.h>

/**
 * Shared request/response protocol
 *
 * Request  (logger -> reader), 4 bytes:
 *   [0] START (0xA5)
 *   [1] TYPE  (0x01)
 *   [2] SEQ   (increments per request, echoed back so stale replies are ignored)
 *   [3] CRC8  over bytes 0..2
 *
 * Response (reader -> logger), 10 bytes:
 *   [0]   START (0xA5)
 *   [1]   TYPE  (0x81)
 *   [2]   SEQ   (copy of the request's SEQ)
 *   [3]   STATUS (0 = OK, 1 = sensor timeout)
 *   [4]   COUNT  (number of samples summed)
 *   [5-8] SUM    (uint32, little endian, sum of charge times in timer ticks)
 *   [9]   CRC8   over bytes 0..8
 *
 * The reader only ever transmits in reply to a valid request, so there is
 * never more than one driver on the RS-485 bus.
 */
namespace proto
{
    constexpr uint8_t START = 0xA5;
    constexpr uint8_t TYPE_REQUEST = 0x01;
    constexpr uint8_t TYPE_RESPONSE = 0x81;

    constexpr uint8_t STATUS_OK = 0;
    constexpr uint8_t STATUS_SENSOR_TIMEOUT = 1;

    constexpr uint8_t REQUEST_LEN = 4;
    constexpr uint8_t RESPONSE_LEN = 10;

    // Pro Mini @ 8MHz, Timer1 prescaler 8 -> 1 tick = 1us.
    // Change this if F_CPU or the prescaler changes.
    constexpr float TICK_US = 1.0f;

    // CRC-8, polynomial 0x07, init 0x00
    inline uint8_t crc8(const uint8_t *data, uint8_t len)
    {
        uint8_t crc = 0;
        while (len--)
        {
            crc ^= *data++;
            for (uint8_t i = 0; i < 8; i++)
            {
                crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
            }
        }
        return crc;
    }
}