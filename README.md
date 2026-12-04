# PQ35 → MQB speed translation (0x288 → 0x0FD)

Feeds an MQB electric steering rack (T6.1) from a VW T5's PQ35 CAN, so the rack sets assist from vehicle speed
instead of its fixed failsafe level. Write-up: [openinverter forum thread](https://openinverter.org/forum/viewtopic.php?p=89300#p89300).

Hardware: [ESP32VWMITM](https://github.com/jamiejones85/ESP32VWMITM) (Jamie Jones). Both CAN buses run at 500 kbit/s.

| Bus | Controller | Pins | Role |
|---|---|---|---|
| Van side (two-bus sketch) | ESP32 TWAI (RX GPIO16, TX GPIO17) | CN1 2 / 5 | receives 0x288 (Motor_2) |
| Rack side | MCP2515, **16 MHz crystal** (CS 5, INT 27, SCK 18, MISO 19, MOSI 23) | CN1 3 / 6 | sends 0x0FD (ESP_21) |

## Files

| File | Status |
|---|---|
| `CanMITM-VW2MQB-speed-wifi/` | **Recommended.** Replaces both sketches below: works with either wiring (locks onto whichever bus delivers 0x288 first), van side is listen-only, and both buses plus the sent 0x0FD stream to SavvyCAN over WiFi (GVRET). Loop watchdog, auto-restart on init failure, `FWID:` identity string in the binary. Set `WIFI_PASS` before flashing. |
| `CanMITM-VW2MQB-speed.ino` | Superseded by the wifi sketch. **Two-bus.** ESP32 receives 0x288 on 2/5; MCP2515 (16 MHz) transmits 0x0FD on 3/6. The rack is isolated from the van CAN. |
| `CanMITM-VW2MQB-speed-singlebus/` | Superseded by the wifi sketch. **Single-bus** (Jamie Jones' version). Identical except the ESP32 receive is commented out: the MCP2515 both receives 0x288 (hardware filter, 0x288 only) and transmits 0x0FD on 3/6. The rack must share the van's CAN; 2/5 is unused. Its header comment still describes the two-bus layout. |
| `tools/identify_firmware.sh` | Backs up a board's flash with esptool and says which sketch is on it. Read-only. |
| `tools/vag_0fd_translate.c` | **Reference.** PC tool from the forum post: translates a SavvyCAN CSV of 0x288 into 0x0FD and verifies 0x0FD CRCs in a log. `make -C tools test` checks it against a real MK7 Golf frame. |
| `Claude minimla ESP32 test` | Bench test: 0x123 heartbeat on the ESP32 bus only. Still valid. |
| `archive/` | Superseded. All of them set the MCP2515 crystal to 8 MHz; see [archive/README.md](archive/README.md). |

## 0x0FD (ESP_21) frame

| Byte | Content |
|---|---|
| 0 | CRC8: poly 0x2F, init 0x00, no reflection, over `[D1 & 0xF0, D2..D7, 0x00]`, then XOR `magic[counter]` |
| 1 | `0xD0 | counter` (counter 0–15, +1 per frame) |
| 2, 3 | `0x1F 0x82` (static) |
| 4, 5 | speed, little-endian, 0.01 km/h (`ESP_v_Signal`) |
| 6, 7 | `0x00 0x00` |

`magic = A3 A9 66 13 85 1F 0D 37 F0 C2 8E A1 38 B1 4E D9`. CRC algorithm from [uhi22/tesla-crc (vag)](https://github.com/uhi22/tesla-crc/tree/main/vag): 91,622 of 91,622 Golf frames pass.

Speed source: 0x288 byte 3 × 1.28 km/h.

Failsafe: if 0x288 stops or the ESP32 loses power, 0x0FD stops and the rack drops to its fixed assist level.

Which sketch is in the van decides the wiring: the two-bus sketch needs the van on 2/5 and the rack on 3/6; the single-bus sketch needs both on 3/6.

## WiFi logging (wifi sketch)

1. Join the board's access point (`Jethro-CAN`, password `WIFI_PASS` in the sketch).
2. SavvyCAN → Connection → Add device connection → **Network connection (GVRET)** → `192.168.4.1`.
3. Bus 0 = CN1 2/5 (ESP32, listen-only), bus 1 = CN1 3/6 (MCP2515). The translator's own 0x0FD shows on bus 1 as it is sent.

Frames typed into SavvyCAN are discarded; nothing from WiFi reaches either bus. Logging runs in its own task on core 0 and
drops frames (counted in the serial stats) rather than ever delaying the translation. The MCP2515 accepts every ID into both
hardware buffers: the rack sends its frames back to back and needs both. (With single-bus wiring a very busy bus could
occasionally cost one 0x288; the next follows within 20 ms. The van is two-bus, where 0x288 arrives on the ESP32 side.)

Bus 1 IDs seen on the T5 (2026-12-04): 0x0FD (this board); 0x086, 0x09F, 0x11D, 0x32A, 0x1B000012, 0x17F00012 (rack,
node 0x12); 0x1B00003B (iBooster NM frame, gone with the iBooster unplugged).

`make -C tools test` also runs `test_fw`, which checks the firmware's 0x0FD builder (all 256 speeds × 16 counters against
the old float maths and the CRC) and the GVRET encoder/parser against SavvyCAN's connect sequence.

## OTA update (wifi sketch, build 3+)

Parked, ignition on, laptop on the board's WiFi:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 CanMITM-VW2MQB-speed-wifi
arduino-cli upload -p 192.168.4.1 --protocol network --fqbn esp32:esp32:esp32 \
    --upload-field password=<WIFI_PASS> CanMITM-VW2MQB-speed-wifi
```

Password = `WIFI_PASS`. Translation stops for the ~15 s transfer and the reboot (rack on failsafe assist), so never
while driving. If the new firmware can't bring WiFi up, OTA is gone until the next USB flash; keep `backup.bin`.
