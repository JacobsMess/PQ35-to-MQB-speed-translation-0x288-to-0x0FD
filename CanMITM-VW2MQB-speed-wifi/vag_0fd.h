// PQ35 Motor_2 (0x288) -> MQB ESP_21 (0x0FD) frame builder. Pure C++, no Arduino deps (unit-tested in tools/).
#pragma once
#include <stdint.h>

namespace vag0fd {

static const uint8_t kMagic[16] = {
    0xA3, 0xA9, 0x66, 0x13, 0x85, 0x1F, 0x0D, 0x37,
    0xF0, 0xC2, 0x8E, 0xA1, 0x38, 0xB1, 0x4E, 0xD9};

// CRC8, poly 0x2F, init 0x00, no reflection.
inline uint8_t crc8(const uint8_t *p, uint8_t len) {
    uint8_t crc = 0;
    while (len--) {
        crc ^= *p++;
        for (uint8_t b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x2F) : (uint8_t)(crc << 1);
    }
    return crc;
}

// Fills out[8] with ESP_21. speedByte288 = 0x288 D4 (byte 3), 1.28 km/h per bit; ESP_v_Signal is 0.01 km/h.
inline void build(uint8_t out[8], uint8_t speedByte288, uint8_t counter) {
    const uint16_t v = (uint16_t)(speedByte288 * 128u);  // 1.28 km/h == 128 x 0.01 km/h, exact
    counter &= 0x0F;
    out[1] = 0xD0 | counter;
    out[2] = 0x1F;
    out[3] = 0x82;
    out[4] = (uint8_t)v;
    out[5] = (uint8_t)(v >> 8);
    out[6] = 0x00;
    out[7] = 0x00;
    const uint8_t p[8] = {(uint8_t)(out[1] & 0xF0), out[2], out[3], out[4], out[5], out[6], out[7], 0x00};
    out[0] = crc8(p, 8) ^ kMagic[counter];
}

}  // namespace vag0fd
