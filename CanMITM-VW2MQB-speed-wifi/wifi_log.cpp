#include "wifi_log.h"

#include <Arduino.h>
#include <WiFi.h>

namespace wifilog {
namespace {

const uint16_t kPort = 23;          // SavvyCAN's GVRET network port
const UBaseType_t kQueueLen = 512;  // ~0.5 s of a busy 500 kbit/s bus

QueueHandle_t q;
volatile bool connected = false;
volatile uint32_t drops = 0;
const gvret::BusInfo *busInfo;
uint8_t busCount;
uint16_t buildNum;

void task(void *) {
    WiFiServer server(kPort);
    server.begin();
    server.setNoDelay(true);
    WiFiClient client;
    gvret::Parser parser(busInfo, busCount, buildNum);
    uint8_t tx[1400];  // one TCP segment's worth

    for (;;) {
        if (server.hasClient()) {  // newest client wins
            client.stop();
            client = server.available();
            client.setNoDelay(true);
            parser = gvret::Parser(busInfo, busCount, buildNum);
            xQueueReset(q);
        }
        connected = client && client.connected();
        if (!connected) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        uint8_t reply[gvret::kMaxReplyBytes];
        while (client.available()) {
            const size_t n = parser.feed((uint8_t)client.read(), micros(), reply);
            if (n) client.write(reply, n);
        }

        size_t n = 0;
        gvret::Frame f;
        while (n + gvret::kMaxFrameBytes <= sizeof tx &&
               xQueueReceive(q, &f, n ? 0 : pdMS_TO_TICKS(10)) == pdTRUE) {
            n += gvret::encodeFrame(tx + n, f);
        }
        if (n) client.write(tx, n);
    }
}

}  // namespace

void begin(const char *ssid, const char *pass, const gvret::BusInfo *buses, uint8_t numBuses, uint16_t build) {
    busInfo = buses;
    busCount = numBuses;
    buildNum = build;
    q = xQueueCreate(kQueueLen, sizeof(gvret::Frame));
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, pass);
    xTaskCreatePinnedToCore(task, "gvret", 6144, nullptr, 1, nullptr, 0);
    Serial.printf("WiFi AP '%s' up; SavvyCAN GVRET at %s:%u\n", ssid, WiFi.softAPIP().toString().c_str(), kPort);
}

void push(const gvret::Frame &f) {
    if (!connected) return;
    if (xQueueSend(q, &f, 0) != pdTRUE) drops = drops + 1;
}

uint32_t dropped() { return drops; }
bool clientConnected() { return connected; }

}  // namespace wifilog
