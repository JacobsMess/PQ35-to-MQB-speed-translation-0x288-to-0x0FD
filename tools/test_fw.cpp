// Host-side tests for the firmware's pure logic: vag_0fd.h and gvret.h.
#include <cstdio>
#include <cstring>

#include "../CanMITM-VW2MQB-speed-wifi/gvret.h"
#include "../CanMITM-VW2MQB-speed-wifi/vag_0fd.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static bool eq(const uint8_t *a, const uint8_t *b, size_t n) { return std::memcmp(a, b, n) == 0; }

// CRC check against a captured frame: recompute D0 from D1..D7.
static bool crcOk(const uint8_t f[8]) {
    const uint8_t p[8] = {(uint8_t)(f[1] & 0xF0), f[2], f[3], f[4], f[5], f[6], f[7], 0};
    return (vag0fd::crc8(p, 8) ^ vag0fd::kMagic[f[1] & 0x0F]) == f[0];
}

static void testVag() {
    const uint8_t golf[8] = {0xCB, 0xD4, 0x1F, 0x80, 0xB4, 0x29, 0x00, 0x00};  // real MK7 Golf ESP_21
    CHECK(crcOk(golf));

    uint8_t out[8];
    vag0fd::build(out, 0x50, 0);  // same case as the C tool's test: 80 x 1.28 = 102.40 km/h
    const uint8_t want[8] = {0x74, 0xD0, 0x1F, 0x82, 0x00, 0x28, 0x00, 0x00};
    CHECK(eq(out, want, 8));

    // Integer scaling must match the old float path for every input byte, and every frame must self-verify.
    for (int s = 0; s < 256; s++) {
        for (uint8_t c = 0; c < 16; c++) {
            vag0fd::build(out, (uint8_t)s, c);
            const uint16_t oldFloat = (uint16_t)((float)s * 1.28f * 100.0f + 0.5f);
            CHECK((uint16_t)(out[4] | out[5] << 8) == oldFloat);
            CHECK((out[1] & 0x0F) == c);
            CHECK(crcOk(out));
        }
    }
    vag0fd::build(out, 1, 0x13);  // counter masked to 4 bits
    CHECK(out[1] == 0xD3);
}

static void testEncode() {
    gvret::Frame f = {0x11223344, 0x0FD, 1, 8, false, {1, 2, 3, 4, 5, 6, 7, 8}};
    uint8_t o[gvret::kMaxFrameBytes];
    size_t n = gvret::encodeFrame(o, f);
    const uint8_t want[] = {0xF1, 0x00, 0x44, 0x33, 0x22, 0x11, 0xFD, 0x00, 0x00, 0x00, 0x18,
                            1, 2, 3, 4, 5, 6, 7, 8, 0x00};
    CHECK(n == sizeof want && eq(o, want, n));

    gvret::Frame x = {0, 0x18DAF110, 0, 3, true, {9, 9, 9}};
    n = gvret::encodeFrame(o, x);
    CHECK(n == 15);
    CHECK(o[9] == 0x98 && o[10] == 0x03);  // ext bit31 set, len 3 on bus 0
}

static size_t feedAll(gvret::Parser &p, const uint8_t *in, size_t len, uint8_t *out) {
    size_t total = 0;
    uint8_t r[gvret::kMaxReplyBytes];
    for (size_t i = 0; i < len; i++) {
        const size_t n = p.feed(in[i], 0xAABBCCDD, r);
        std::memcpy(out + total, r, n);
        total += n;
    }
    return total;
}

static void testParser() {
    const gvret::BusInfo buses[2] = {{true, true, 500000}, {true, false, 500000}};
    gvret::Parser p(buses, 2, 2);
    uint8_t out[256];

    // SavvyCAN's connect sequence: binary mode, then numbuses, params, devinfo, ext buses, keepalive.
    const uint8_t hello[] = {0xE7, 0xE7, 0xF1, 0x0C, 0xF1, 0x06, 0xF1, 0x07, 0xF1, 0x0D, 0xF1, 0x09};
    size_t n = feedAll(p, hello, sizeof hello, out);
    const uint8_t want[] = {0xF1, 0x0C, 0x02,
                            0xF1, 0x06, 0x11, 0x20, 0xA1, 0x07, 0x00, 0x01, 0x20, 0xA1, 0x07, 0x00,
                            0xF1, 0x07, 0x02, 0x00, 0x20, 0x00, 0x00, 0x00,
                            0xF1, 0x0D, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                            0xF1, 0x09, 0xDE, 0xAD};
    CHECK(n == sizeof want && eq(out, want, n));

    const uint8_t sync[] = {0xF1, 0x01};
    n = feedAll(p, sync, sizeof sync, out);
    const uint8_t wantSync[] = {0xF1, 0x01, 0xDD, 0xCC, 0xBB, 0xAA};
    CHECK(n == 6 && eq(out, wantSync, 6));

    // A TX request whose payload contains 0xF1 bytes must be skipped whole, without replies or desync.
    const uint8_t txReq[] = {0xF1, 0x00, 0xFD, 0x00, 0x00, 0x00, 0x01, 0x03, 0xF1, 0x09, 0xF1, 0x00,
                             0xF1, 0x09};
    n = feedAll(p, txReq, sizeof txReq, out);
    CHECK(n == 4 && out[0] == 0xF1 && out[1] == 0x09 && out[2] == 0xDE);

    // Set-bus-params (8 bytes of payload containing F1 0C) is skipped; the following command is answered.
    const uint8_t setup[] = {0xF1, 0x05, 0xF1, 0x0C, 0, 0, 0xF1, 0x0C, 0, 0, 0xF1, 0x0C};
    n = feedAll(p, setup, sizeof setup, out);
    CHECK(n == 3 && out[1] == 0x0C && out[2] == 2);

    // Oversized length in a TX request is clamped to 8 data bytes.
    const uint8_t big[] = {0xF1, 0x00, 1, 0, 0, 0, 0, 0x0F, 1, 2, 3, 4, 5, 6, 7, 8, 0, 0xF1, 0x0C};
    n = feedAll(p, big, sizeof big, out);
    CHECK(n == 3 && out[1] == 0x0C);
}

int main() {
    testVag();
    testEncode();
    testParser();
    if (fails) {
        std::printf("%d test(s) failed\n", fails);
        return 1;
    }
    std::printf("firmware logic: all tests passed\n");
    return 0;
}
