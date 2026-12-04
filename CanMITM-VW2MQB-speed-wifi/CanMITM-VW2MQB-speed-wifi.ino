/*
 * PQ35 -> MQB speed translator (0x288 -> 0x0FD) with SavvyCAN logging over WiFi.
 * Hardware: ESP32VWMITM (Jamie Jones). Both buses 500 kbit/s.
 *
 *   Bus 0  ESP32 TWAI  RX16/TX17   CN1 2/5   LISTEN-ONLY (never ACKs or transmits on the van CAN)
 *   Bus 1  MCP2515     16 MHz xtal CN1 3/6   receives all, transmits 0x0FD
 *
 * Works with either wiring, so it replaces both earlier sketches:
 *   two-bus    van on 2/5, rack on 3/6 -> 0x288 arrives on bus 0
 *   single-bus van + rack on 3/6        -> 0x288 arrives on bus 1
 * The first bus that delivers 0x288 is locked as the source until reset, so the same van CAN wired to both
 * channels is translated once, not twice.
 *
 * WiFi: join SSID below, then SavvyCAN > Add device connection > Network connection (GVRET) > 192.168.4.1.
 * Bus 0 = 2/5, bus 1 = 3/6. Our own 0x0FD is logged on bus 1 as it is sent. Frames typed into SavvyCAN
 * are discarded: nothing from WiFi ever reaches either bus.
 *
 * OTA: arduino-cli upload -p 192.168.4.1 --protocol network --upload-field password=<WIFI_PASS> ...
 * Parked only: the loop (and so 0x0FD) stops for the ~15 s transfer, and the rack drops to failsafe assist.
 *
 * Libraries: ACAN_ESP32, ACAN2515 (Pierre Molinaro). Board: ESP32 Dev Module.
 */

#ifndef ARDUINO_ARCH_ESP32
#error "Select an ESP32 board"
#endif

#include <ACAN2515.h>
#include <ACAN_ESP32.h>
#include <ArduinoOTA.h>

#include "vag_0fd.h"
#include "wifi_log.h"

// ===== Identity: printed at boot and stored in the binary, so a flash dump says what is on the board =====
static const uint16_t FW_BUILD = 3;
static const char FW_ID[] = "FWID:PQ35-0FD-wifi build 3 " __DATE__ " " __TIME__;

// ===== WiFi (WPA2 needs >= 8 characters) =====
static const char WIFI_SSID[] = "Jethro-CAN";
static const char WIFI_PASS[] = "change-me-123";

// ===== Pins =====
static const gpio_num_t TWAI_RX = GPIO_NUM_16;
static const gpio_num_t TWAI_TX = GPIO_NUM_17;
static const uint8_t MCP_SCK = 18, MCP_MOSI = 23, MCP_MISO = 19, MCP_CS = 5, MCP_INT = 27;
static const uint32_t MCP_QUARTZ_HZ = 16UL * 1000UL * 1000UL;  // 8 MHz here silently runs the bus at 1 Mbit/s
static const uint8_t LED = 2;

static const uint32_t BITRATE = 500UL * 1000UL;
static const uint32_t ID_MOTOR2 = 0x288;
static const uint32_t ID_ESP21 = 0x0FD;

enum : uint8_t { BUS_TWAI = 0, BUS_MCP = 1 };
static const gvret::BusInfo BUSES[2] = {{true, true, BITRATE}, {true, false, BITRATE}};

ACAN2515 can1(MCP_CS, SPI, MCP_INT);

static uint8_t counter0FD = 0;
static int8_t srcBus = -1;
static uint32_t rx288 = 0, tx0FD = 0, txFail = 0;

[[noreturn]] static void fatal(const char *what, uint32_t code) {
    Serial.printf("%s init failed: 0x%lX - restarting in 2 s\n", what, (unsigned long)code);
    delay(2000);
    ESP.restart();
}

static void logFrame(const CANMessage &m, uint8_t bus) {
    gvret::Frame f;
    f.us = micros();
    f.id = m.id;
    f.bus = bus;
    f.len = m.len;
    f.ext = m.ext;
    memcpy(f.data, m.data, 8);
    wifilog::push(f);
}

static void translate(const CANMessage &in, uint8_t bus) {
    if (in.id != ID_MOTOR2 || in.ext || in.rtr || in.len < 4) return;
    if (srcBus < 0) {
        srcBus = (int8_t)bus;
        Serial.printf("0x288 source locked to bus %u (%s)\n", bus, bus == BUS_TWAI ? "2/5" : "3/6");
    }
    if (bus != srcBus) return;
    rx288++;

    CANMessage out;
    out.id = ID_ESP21;
    out.ext = false;
    out.rtr = false;
    out.len = 8;
    vag0fd::build(out.data, in.data[3], counter0FD);

    if (can1.tryToSend(out)) {
        tx0FD++;
        counter0FD = (counter0FD + 1) & 0x0F;  // advance only on send, so the rack sees an unbroken sequence
        logFrame(out, BUS_MCP);
        digitalWrite(LED, (tx0FD >> 4) & 1);  // ~3 Hz blink while translating
    } else {
        txFail++;
    }
}

void setup() {
    pinMode(LED, OUTPUT);
    Serial.begin(115200);
    Serial.printf("\n%s\n", FW_ID);

    ACAN_ESP32_Settings s0(BITRATE);
    s0.mRxPin = TWAI_RX;
    s0.mTxPin = TWAI_TX;
    s0.mRequestedCANMode = ACAN_ESP32_Settings::ListenOnlyMode;
    s0.mDriverReceiveBufferSize = 256;
    if (const uint32_t e = ACAN_ESP32::can.begin(s0)) fatal("TWAI", e);

    SPI.begin(MCP_SCK, MCP_MISO, MCP_MOSI);
    ACAN2515Settings s1(MCP_QUARTZ_HZ, BITRATE);
    s1.mRequestedMode = ACAN2515Settings::NormalMode;
    s1.mReceiveBufferSize = 64;
    // Accept all IDs into both hardware buffers (RXB0 rolls over into RXB1). The rack sends 0x086/0x09F/0x11D
    // back to back (<0.3 ms apart), so it needs both buffers; reserving RXB0 for 0x288 dropped ~3-7 % of rack
    // frames from the bus 1 log on the two-bus wiring (logged 2026-12-04).
    if (const uint16_t e = can1.begin(s1, [] { can1.isr(); })) fatal("MCP2515", e);
    if (!s1.exactBitRate()) Serial.println("WARNING: MCP2515 bit rate not exact - check MCP_QUARTZ_HZ");

    wifilog::begin(WIFI_SSID, WIFI_PASS, BUSES, 2, FW_BUILD);
    ArduinoOTA.setHostname("jethro-can");
    ArduinoOTA.setPassword(WIFI_PASS);
    ArduinoOTA.onStart([] { Serial.println("OTA start - translation paused"); });
    ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error %u\n", e); });
    ArduinoOTA.begin();

    enableLoopWDT();  // a hung loop reboots the board in ~5 s; the rack sits on failsafe assist meanwhile
}

void loop() {
    ArduinoOTA.handle();
    CANMessage m;
    while (ACAN_ESP32::can.receive(m)) {
        logFrame(m, BUS_TWAI);
        translate(m, BUS_TWAI);
    }
    while (can1.receive(m)) {
        logFrame(m, BUS_MCP);
        translate(m, BUS_MCP);
    }

    static uint32_t lastPrint = 0;
    if (millis() - lastPrint >= 5000) {
        lastPrint = millis();
        Serial.printf("[stats] 0x288 rx %lu | 0x0FD tx %lu fail %lu | src bus %d | wifi %s, dropped %lu\n",
                      (unsigned long)rx288, (unsigned long)tx0FD, (unsigned long)txFail, srcBus,
                      wifilog::clientConnected() ? "client" : "idle", (unsigned long)wifilog::dropped());
    }
}
