#include "frame.h"

/* CRC-16/CCITT-FALSE（与 serial_range_node.cpp 中 tofCrc 完全一致） */
static uint16_t Crc16(const uint8_t *data, uint8_t length)
{
    uint16_t crc = 0xFFFFu;
    uint8_t bit;
    while (length-- != 0u) {
        crc ^= (uint16_t)*data++ << 8;
        for (bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint8_t AppendU32(uint8_t *dst, uint32_t value)
{
    uint8_t tmp[10];
    uint8_t n = 0u;
    uint8_t i;

    if (value == 0u) {
        dst[0] = (uint8_t)'0';
        return 1u;
    }
    while (value != 0u) {
        tmp[n++] = (uint8_t)('0' + (value % 10u));
        value /= 10u;
    }
    for (i = 0u; i < n; ++i) {
        dst[i] = tmp[n - 1u - i];
    }
    return n;
}

static uint8_t MapTof1Status(uint8_t raw_status)
{
    /*
     * serial_range_node.cpp 协议定义：
     *   0 = 有效测距（RangeStatus == 0）
     *   1 = 传感器测距无效（RangeStatus != 0）
     *   2 = 本轮等待超时
     *   3 = 通道离线或 I2C/驱动故障
     */
    if (raw_status == 0u) {
        return 0u;
    }
    if (raw_status == STATUS_TIMEOUT) {
        return 2u;
    }
    if (raw_status == STATUS_OFFLINE || raw_status == STATUS_ACQUISITION_ERROR) {
        return 3u;
    }
    return 1u;
}

uint8_t Frame_Encode(uint8_t output[FRAME_MAX_SIZE], uint32_t sequence, uint32_t start_ms,
                     const RangeSample samples[CHANNEL_COUNT])
{
    static const char hex_digits[16] = "0123456789ABCDEF";
    uint8_t pos = 0u;
    uint8_t channel;
    uint16_t crc;

    output[pos++] = (uint8_t)'$';
    output[pos++] = (uint8_t)'T';
    output[pos++] = (uint8_t)'O';
    output[pos++] = (uint8_t)'F';
    output[pos++] = (uint8_t)'1';
    output[pos++] = (uint8_t)',';
    pos = (uint8_t)(pos + AppendU32(output + pos, sequence));
    output[pos++] = (uint8_t)',';
    pos = (uint8_t)(pos + AppendU32(output + pos, start_ms));

    for (channel = 0u; channel < CHANNEL_COUNT; ++channel) {
        uint8_t st = MapTof1Status(samples[channel].status);
        uint32_t dist = (st == 0u) ? (uint32_t)samples[channel].distance_mm : 0u;
        output[pos++] = (uint8_t)',';
        pos = (uint8_t)(pos + AppendU32(output + pos, dist));
        output[pos++] = (uint8_t)',';
        output[pos++] = (uint8_t)('0' + st);
    }

    crc = Crc16(output + 1u, (uint8_t)(pos - 1u));
    output[pos++] = (uint8_t)'*';
    output[pos++] = (uint8_t)hex_digits[(crc >> 12) & 0x0Fu];
    output[pos++] = (uint8_t)hex_digits[(crc >> 8) & 0x0Fu];
    output[pos++] = (uint8_t)hex_digits[(crc >> 4) & 0x0Fu];
    output[pos++] = (uint8_t)hex_digits[crc & 0x0Fu];
    output[pos++] = (uint8_t)'\r';
    output[pos++] = (uint8_t)'\n';
    return pos;
}
