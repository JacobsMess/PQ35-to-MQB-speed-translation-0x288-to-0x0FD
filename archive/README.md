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
