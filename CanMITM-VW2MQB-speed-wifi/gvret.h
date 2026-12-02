// Minimal GVRET binary protocol (what SavvyCAN speaks over "Network connection (GVRET)", TCP port 23).
// Pure C++, no Arduino deps (unit-tested in tools/). Frames sent by SavvyCAN are parsed and discarded:
// this device never transmits on request from WiFi.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace gvret {

struct Frame {
    uint32_t us;  // timestamp, micros()
    uint32_t id;
    uint8_t bus;
    uint8_t len;
    bool ext;
    uint8_t data[8];
};

struct BusInfo {
    bool enabled;
    bool listenOnly;
    uint32_t bitrate;
};

static const size_t kMaxFrameBytes = 20;  // F1 00 ts4 id4 len|bus data8 chk
static const size_t kMaxReplyBytes = 17;  // F1 0D + 15 zeros

inline void put32(uint8_t *o, uint32_t v) {
    o[0] = (uint8_t)v; o[1] = (uint8_t)(v >> 8); o[2] = (uint8_t)(v >> 16); o[3] = (uint8_t)(v >> 24);
}

// F1 00 | ts(4 LE) | id(4 LE, bit31 = extended) | len | bus<<4 | data | 0
inline size_t encodeFrame(uint8_t *o, const Frame &f) {
    const uint8_t len = f.len > 8 ? 8 : f.len;
    size_t n = 0;
    o[n++] = 0xF1;
    o[n++] = 0x00;
    put32(o + n, f.us); n += 4;
    put32(o + n, f.ext ? (f.id | 0x80000000UL) : f.id); n += 4;
    o[n++] = (uint8_t)(len | (f.bus << 4));
    for (uint8_t i = 0; i < len; i++) o[n++] = f.data[i];
    o[n++] = 0;
    return n;
}

class Parser {
  public:
    Parser(const BusInfo *buses, uint8_t numBuses, uint16_t build) : buses_(buses), num_(numBuses), build_(build) {}

    // Feed one byte from SavvyCAN. Any reply goes to out (>= kMaxReplyBytes); returns its length.
    size_t feed(uint8_t b, uint32_t nowUs, uint8_t *out) {
        switch (state_) {
            case IDLE:
                if (b == 0xF1) state_ = CMD;  // 0xE7 (binary mode on) and text commands are ignored
                return 0;
            case SKIP:
                if (--skip_ == 0) state_ = IDLE;
                return 0;
            case FRAME_HDR:  // id(4) bus(1) len(1), then data + checksum are skipped
                if (++step_ == 6) skipThen((b & 0x0F) > 8 ? 9 : (b & 0x0F) + 1);
                return 0;
            case CMD:
            default:
                state_ = IDLE;
                return command(b, nowUs, out);
        }
    }

  private:
    enum State : uint8_t { IDLE, CMD, SKIP, FRAME_HDR };

    void skipThen(uint16_t n) { skip_ = n; state_ = SKIP; }

    size_t command(uint8_t c, uint32_t nowUs, uint8_t *o) {
        size_t n = 0;
        switch (c) {
            case 0x00:  // build CAN frame (TX request) - discarded
            case 0x0B:  // echo CAN frame - discarded
                step_ = 0;
                state_ = FRAME_HDR;
                return 0;
            case 0x01:  // time sync
                o[n++] = 0xF1; o[n++] = 0x01;
                put32(o + n, nowUs);
                return n + 4;
            case 0x04: case 0x08: case 0x0A: skipThen(1); return 0;  // dig out, single-wire, systype
            case 0x05: skipThen(8); return 0;                        // set CAN bus params (ignored)
            case 0x0E: skipThen(12); return 0;                       // set ext buses (ignored)
            case 0x06:                                               // get CAN bus params
                o[n++] = 0xF1; o[n++] = 0x06;
                for (uint8_t i = 0; i < 2; i++) {
                    const BusInfo bi = i < num_ ? buses_[i] : BusInfo{false, false, 0};
                    o[n++] = (uint8_t)((bi.enabled ? 1 : 0) | (bi.listenOnly ? 0x10 : 0));
                    put32(o + n, bi.bitrate); n += 4;
                }
                return n;
            case 0x07:  // device info
                o[n++] = 0xF1; o[n++] = 0x07;
                o[n++] = (uint8_t)build_; o[n++] = (uint8_t)(build_ >> 8);
                o[n++] = 0x20; o[n++] = 0; o[n++] = 0; o[n++] = 0;
                return n;
            case 0x09:  // keepalive
                o[0] = 0xF1; o[1] = 0x09; o[2] = 0xDE; o[3] = 0xAD;
                return 4;
            case 0x0C:  // number of buses
                o[0] = 0xF1; o[1] = 0x0C; o[2] = num_;
                return 3;
            case 0x0D:  // ext buses: none
                o[n++] = 0xF1; o[n++] = 0x0D;
                while (n < 17) o[n++] = 0;
                return n;
            default:
                return 0;
        }
    }

    const BusInfo *buses_;
    uint8_t num_;
    uint16_t build_;
    State state_ = IDLE;
    uint8_t step_ = 0;
    uint16_t skip_ = 0;
};

}  // namespace gvret
