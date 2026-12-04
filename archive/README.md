# Archived — do not flash

These are kept for history only. They share the correct CRC and frame layout with the current sketch, but every one
sets `QUARTZ_FREQUENCY = 8 MHz`. The ESP32VWMITM's MCP2515 has a **16 MHz** crystal.

With 8 MHz configured on a 16 MHz crystal, the MCP2515 runs every bit at twice the speed: 1 Mbit/s instead of
500 kbit/s. The failure is silent:

- `ACAN2515::begin()` still returns 0;
- loopback still passes, because loopback never leaves the chip;
- `tryToSend()` still returns true;
- nothing a 500 kbit/s node can decode ever appears on the bus.

That matches exactly the "B1/B2 heartbeat never appears… likely CAN transceiver issue" notes in these files. The
transceiver was not at fault; the crystal setting was.

| File | What it was | Also wrong |
|---|---|---|
| `Can filter 0x288 to 0x0FD - Filtered Can - no MCP2515 traffic (8MHz).txt` | ESP32 RX → MCP2515 TX, heartbeats, debug notes | The diagnosis in its notes. An identical copy, `…all on ESP32 CANHL.txt`, was removed. |
| `Can ttanslator mirrored can lines (8MHz).ino.txt` | Symmetric bench test: each bus answers 0x288 on the same bus | Not the van topology; answers on the wrong bus. |
| `ChatGPT tweaks (8MHz).ino.txt` | ESP32 RX → MCP2515 TX, heartbeats | Crystal only. Otherwise equivalent to the current sketch, plus 0x123 heartbeats. |

**If you want the heartbeats back:** take `ChatGPT tweaks`, set `QUARTZ_FREQUENCY` to `16UL * 1000UL * 1000UL`, and check
that 0x123 is unused on both buses.

## Flash dump, 2026-12-04

A full flash read of the board in the van (`tools/identify_firmware.sh`) matched
`Can filter 0x288 to 0x0FD - Filtered Can - no MCP2515 traffic`, but **built with a 16 MHz crystal setting**
(literal 16000000 passed to `ACAN2515Settings`), not the 8 MHz in the file. Two-bus: ESP32 TWAI receives 0x288 on
2/5, MCP2515 sends 0x0FD on 3/6, and both buses get a 0x123 heartbeat every 100 ms (A1/A2 on the van side, B1/B2 on
the rack side). Arduino-ESP32 2.0.x (ESP-IDF 4.4.7).
