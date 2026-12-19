#!/usr/bin/env python
#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#
"""
Run the Unity tests in the flashed unit test app and report the result.

Run from an ESP-IDF terminal (pyserial comes with the ESP-IDF Python environment):

    python run_tests.py                     # run all tests on the auto-detected board
    python run_tests.py --flash             # build and flash the test app first
    python run_tests.py --flash -t esp32    # same, for an original ESP32 board
    python run_tests.py "[queue]"           # run tests tagged [queue]
    python run_tests.py '"Queue preserves FIFO order"'   # run one test by name
    python run_tests.py -p /dev/cu.usbmodem1201

The filter is passed straight to the Unity menu: '*' runs everything, '[tag]'
runs a tag, '!' in front inverts a tag, and a quoted string runs one test.

Exit status: 0 if all selected tests passed, 1 if any failed, 2 if the run
could not be completed (no board, no prompt, timeout, build/flash failure).
"""

import argparse
import os
import re
import subprocess
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial not found: run this from an ESP-IDF terminal (source the ESP-IDF export/activate script)")

APP_DIR = os.path.dirname(os.path.abspath(__file__))

# Each target is a preset in CMakePresets.json with its own build directory
TARGETS = ["esp32s3", "esp32"]

ESPRESSIF_VID = 0x303A  # native USB Serial/JTAG (ESP32-S3 and later)

# USB-UART bridges used on DevKit boards: CP210x, CH340/CH343, FTDI
BRIDGE_VIDS = {0x10C4, 0x1A86, 0x0403}

READY_PROMPT = b"Press ENTER to see the list of tests."
RUN_FINISHED = b"Enter next test, or 'enter' to see menu"
SUMMARY = re.compile(r"(\d+) Tests (\d+) Failures (\d+) Ignored")


def find_port():
    ports = list(list_ports.comports())

    # Prefer native Espressif USB, then known USB-UART bridges
    for vids in ({ESPRESSIF_VID}, BRIDGE_VIDS):
        candidates = [p for p in ports if p.vid in vids]

        if len(candidates) == 1:
            return candidates[0].device

        if len(candidates) > 1:
            names = ", ".join(p.device for p in candidates)
            sys.exit(f"Several possible boards found ({names}); choose one with --port")

    names = "\n  ".join(f"{p.device}  {p.description}" for p in ports) or "(none)"
    sys.exit(f"No ESP32 board found; choose a port with --port. Available ports:\n  {names}")


def idf_py():
    # The EIM activate script defines idf.py as a shell function, which a
    # subprocess cannot see, so call tools/idf.py with the ESP-IDF Python.
    idf_path = os.environ.get("IDF_PATH")

    if not idf_path:
        return ["idf.py"]

    python_env = os.environ.get("IDF_PYTHON_ENV_PATH")
    python = os.path.join(python_env, "bin", "python") if python_env else sys.executable

    return [python, os.path.join(idf_path, "tools", "idf.py")]


def build_and_flash(target, port):
    arguments = ["--preset", target, "-p", port, "build", "flash"]
    print("$ idf.py " + " ".join(arguments), flush=True)

    # The VS Code ESP-IDF terminal exports IDF_PRESET and IDF_TARGET for the
    # workspace's selected project configuration. idf.py treats IDF_PRESET as
    # --preset and refuses to build when IDF_TARGET differs from the preset's
    # target. Both describe the project's configuration, not this app's, so
    # never inherit them: the preset chosen by --target sets both.
    env = dict(os.environ)
    env.pop("IDF_PRESET", None)
    env.pop("IDF_TARGET", None)

    if subprocess.run(idf_py() + arguments, cwd=APP_DIR, env=env).returncode != 0:
        print("Build or flash failed", file=sys.stderr)
        sys.exit(2)


def hard_reset(port):
    # esptool-style reset: pulse RTS with DTR released. Works on both the
    # native USB Serial/JTAG port and USB-UART bridges with auto-reset wiring.
    # (The VS Code extension's runner uses a different sequence that leaves the
    # ESP32-S3 native USB port in download mode.)
    port.dtr = False
    port.rts = True
    time.sleep(0.1)
    port.rts = False


def read_until(port, token, timeout, echo):
    buffer = b""
    pending = b""
    deadline = time.time() + timeout

    while time.time() < deadline:
        chunk = port.read(4096)

        if not chunk:
            continue

        buffer += chunk

        if echo:
            pending += chunk
            *lines, pending = pending.split(b"\n")
            for line in lines:
                print(line.decode(errors="replace").rstrip("\r"), flush=True)

        if token in buffer:
            if echo and pending:
                print(pending.decode(errors="replace").rstrip("\r"), flush=True)
            return True, buffer

    return False, buffer


def main():
    parser = argparse.ArgumentParser(description="Run Unity tests on the flashed unit test app.")
    parser.add_argument("filter", nargs="?", default="*", help="Unity menu filter (default: '*' = all tests)")
    parser.add_argument("-t", "--target", choices=TARGETS, default=TARGETS[0],
                        help="chip to build for when flashing (default: %(default)s)")
    parser.add_argument("-p", "--port", help="serial port (default: auto-detect the board)")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    parser.add_argument("--flash", action="store_true", help="build and flash the test app before running")
    parser.add_argument("--timeout", type=float, default=120, help="seconds to wait for the run to finish")
    args = parser.parse_args()

    port_name = args.port or find_port()

    if args.flash:
        build_and_flash(args.target, port_name)

    with serial.Serial(port_name, args.baud, timeout=0.2) as port:
        hard_reset(port)

        ready, boot_output = read_until(port, READY_PROMPT, 10, echo=False)

        if not ready:
            print(boot_output.decode(errors="replace"), file=sys.stderr)
            print(f"Did not see the Unity prompt on {port_name}. Is the unit test app flashed "
                  "(try --flash), and is its console on this port?", file=sys.stderr)
            return 2

        port.reset_input_buffer()
        port.write(args.filter.encode() + b"\n")

        finished, output = read_until(port, RUN_FINISHED, args.timeout, echo=True)

    if not finished:
        print(f"Timed out after {args.timeout:.0f}s waiting for the test run to finish", file=sys.stderr)
        return 2

    summary = SUMMARY.search(output.decode(errors="replace"))

    if summary is None:
        print("Test run finished without a Unity summary line", file=sys.stderr)
        return 2

    tests, failures, _ = (int(value) for value in summary.groups())

    if tests == 0:
        print(f"No tests matched filter {args.filter!r}", file=sys.stderr)
        return 2

    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
