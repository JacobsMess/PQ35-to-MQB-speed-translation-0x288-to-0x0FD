#!/usr/bin/env bash
# Back up an ESP32VWMITM's flash and say which sketch from this repo is on it.
#   ./identify_firmware.sh /dev/ttyUSB0            dump the board, then identify
#   ./identify_firmware.sh existing_dump.bin       identify a dump you already have
# Needs esptool (pip install esptool). Read-only: nothing is written to the board.
# Restore later with:  esptool.py --chip esp32 -p PORT write_flash 0 <dump>.bin
set -euo pipefail

src=${1:?usage: $0 /dev/ttyUSBx | dump.bin}
esptool=$(command -v esptool.py || command -v esptool) || { echo "install esptool: pip install esptool"; exit 1; }

if [[ -c $src ]]; then
    dump="esp32vwmitm_$(date +%Y%m%d_%H%M%S).bin"
    echo "Reading whole flash from $src into $dump (hold BOOT if it won't connect)..."
    "$esptool" --chip esp32 -p "$src" -b 460800 read_flash 0 ALL "$dump"
else
    dump=$src
fi

app=$(mktemp)
trap 'rm -f "$app"' EXIT
dd if="$dump" of="$app" bs=4096 skip=16 status=none   # factory app partition at 0x10000 (default partition table)

echo; echo "== App image header (build time, core/IDF version)"
{ "$esptool" --chip esp32 image_info --version 2 "$app" 2>/dev/null || "$esptool" --chip esp32 image-info "$app" 2>/dev/null; } | grep -Ei "project|version|compile|idf|time|date" || echo "(no app description - not a standard layout)"

echo; echo "== Verdict"
s=$(strings -n 8 "$dump")
has() { grep -qF -- "$1" <<<"$s"; }
if has "FWID:"; then
    grep -m1 -o "FWID:.*" <<<"$s"
    echo "-> CanMITM-VW2MQB-speed-wifi (identity string above)"
elif has "ESP32 CAN Translator: 0x288 -> 0x0FD"; then
    echo "-> CanMITM-VW2MQB-speed.ino (two-bus) OR -singlebus (16 MHz; their strings are identical)."
    echo "   Tell them apart on the serial monitor (115200) with the van running:"
    echo "     '[Stats] RX: 0 | TX: <rising> | Waiting for messages...'  = two-bus (it never counts RX)"
    echo "     RX and TX both rising, Ratio ~100%                         = single-bus"
elif grep -qF "$(printf '\xa3\xa9\x66\x13\x85\x1f\x0d\x37')" "$app" && ! has "Translator"; then
    echo "-> A 0x0FD translator with no serial text: one of archive/ (0x123 A1/A2 + B1/B2 heartbeats)."
    echo "   Found on the van board 2026-12-04: 'Can filter 0x288 to 0x0FD' rebuilt at 16 MHz (two-bus)."
elif has "ESP32 CAN Heartbeat Test"; then
    echo "-> 'Claude minimla ESP32 test' (0x123 heartbeat bench test)"
else
    echo "-> None of the current sketches. Likely one of archive/ (8 MHz, no serial banner) or something else."
    echo "   Readable strings worth a look:"
    grep -Ei "can|mcp|0x|mhz|translat" <<<"$s" | head -20 || true
fi
