#!/usr/bin/env python3
# Copyright (c) 2026 Ambiq Micro, Inc.
# SPDX-License-Identifier: Apache-2.0
"""Save the test's serial output until STIMER-TEST DONE or a timeout.

Usage: capture.py <serial port> <log file> [timeout s]
Exit code 0 when DONE was seen, 1 on timeout (a hang is a B4 failure).
"""

import sys
import time

import serial

port, log = sys.argv[1], sys.argv[2]
limit = float(sys.argv[3]) if len(sys.argv) > 3 else 180.0
end = time.monotonic() + limit
with serial.Serial(port, 115200, timeout=1) as ser, open(log, "w") as out:
    while time.monotonic() < end:
        line = ser.readline().decode(errors="replace")
        if not line:
            continue
        out.write(line)
        out.flush()
        if line.startswith("STIMER-TEST"):
            print(line, end="", flush=True)
        if "STIMER-TEST DONE" in line:
            sys.exit(0)
print(
    f"No 'STIMER-TEST DONE' within {limit:.0f} s. If the last line is a "
    "'phase=N ... start' line, the board stopped waking up: count it as B4 FAIL."
)
sys.exit(1)
