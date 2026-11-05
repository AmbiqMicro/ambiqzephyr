#!/bin/sh
# Copyright (c) 2026 Ambiq Micro, Inc.
# SPDX-License-Identifier: Apache-2.0
#
# Build, flash and read out the STIMER test on an Apollo510 EVB.
#
#   scripts/run_board.sh [board]
#
# Needs ZEPHYR_BASE (the ambiqzephyr tree with the fix applied), the Zephyr
# toolchain, SEGGER J-Link, pyserial, and SERIAL set to the EVB's console
# port (macOS: /dev/cu.usbmodem*, Linux: /dev/ttyACM*). Close any other
# terminal (tio, screen) on that port first.
set -e

board=${1:-apollo510_evb}
: "${SERIAL:?set SERIAL to the EVB console port}"
: "${ZEPHYR_BASE:?set ZEPHYR_BASE}"

app=$(cd "$(dirname "$0")/.." && pwd)
build="$app/build-$board"
mkdir -p "$app/logs"
log="$app/logs/$board-$(date +%Y%m%d-%H%M%S).log"

cmake -GNinja -S "$app" -B "$build" -DBOARD="$board"
ninja -C "$build"

# Start reading before the reset so no line is lost.
python3 "$app/scripts/capture.py" "$SERIAL" "$log" 180 &
cap=$!
sleep 1
# west flashes only from inside a west workspace; otherwise use JLinkExe.
if command -v west >/dev/null 2>&1 && west topdir >/dev/null 2>&1; then
	west flash -d "$build"
else
	printf 'r\nloadfile %s\nr\ng\nexit\n' "$build/zephyr/zephyr.hex" > "$build/flash.jlink"
	JLinkExe -device AP510NFA-CBR -if SWD -speed 1000 -autoconnect 1 -NoGui 1 \
		-CommandFile "$build/flash.jlink"
fi
status=0
wait $cap || status=$?
echo "Log: $log"
exit $status
