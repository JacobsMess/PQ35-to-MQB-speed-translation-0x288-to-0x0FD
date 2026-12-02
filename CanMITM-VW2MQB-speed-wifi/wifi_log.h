// WiFi access point + GVRET TCP server (port 23) for SavvyCAN. Runs in its own task on core 0, fed by a
// queue, so a slow or stalled WiFi link can never delay the 0x288 -> 0x0FD translation on core 1.
#pragma once
#include "gvret.h"

namespace wifilog {

void begin(const char *ssid, const char *pass, const gvret::BusInfo *buses, uint8_t numBuses, uint16_t build);
void push(const gvret::Frame &f);  // non-blocking; no-op without a client, counts a drop if the queue is full
uint32_t dropped();
bool clientConnected();

}  // namespace wifilog
