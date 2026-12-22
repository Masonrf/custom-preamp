#!/usr/bin/env python3
"""Helper for autonomous flashing, resetting, and serial monitoring of preamp-esp32
via the Raspberry Pi Pico Multi-VCOM Debugger.

Default Windows VCOM mapping:
  COM5 : Pi Pico Debugger GPIO Control CLI
  COM6 : ESP32-Host UART0 (esp32-host)
  COM7 : ESP32-BT   UART0 (esp32-bt)

Debugger GPIO channels (ALL OPEN-DRAIN WITH EXTERNAL PULL-UPS):
  CH0 (GP6) : Board RESET_N (LOW resets BOTH ESP32-Host and ESP32-BT)
  CH1 (GP7) : ESP32-Host BOOTMODE (GPIO0; LOW during reset -> UART download mode)
  CH2 (GP8) : ESP32-BT   BOOTMODE (GPIO0; LOW during reset -> UART download mode)

Open-drain rule:
  - Assert LOW : `set <ch> 0`
  - Release    : `mode <ch> in`  (high-Z; external pull-up pulls HIGH)
  - NEVER drive CH0/CH1/CH2 push-pull HIGH (`set <ch> 1`, `toggle`, `pulse`).

Run with PlatformIO's bundled Python (which already includes pyserial):
  %USERPROFILE%\\.platformio\\penv\\Scripts\\python.exe tools/pico_debug.py --help
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    import serial
except ImportError as exc:
    sys.stderr.write(
        "ERROR: pyserial is required. Run with PlatformIO's Python:\n"
        r"  %USERPROFILE%\.platformio\penv\Scripts\python.exe tools/pico_debug.py ..."
        "\n"
    )
    raise SystemExit(1) from exc

DEFAULT_CLI_PORT = "COM5"
DEFAULT_HOST_PORT = "COM6"
DEFAULT_BT_PORT = "COM7"
DEFAULT_BAUD = 115200

CH_RESET_N = 0
CH_HOST_BOOT = 1
CH_BT_BOOT = 2

RESET_HOLD_S = 0.10
BOOT_SETTLE_S = 0.25

REPO_ROOT = Path(__file__).resolve().parent.parent


def find_pio() -> str:
    """Locate the PlatformIO CLI executable."""
    found = shutil.which("pio")
    if found:
        return found

    sibling = Path(sys.executable).resolve().parent / (
        "pio.exe" if os.name == "nt" else "pio"
    )
    if sibling.is_file():
        return str(sibling)

    home_pio = Path.home() / ".platformio" / "penv" / "Scripts" / "pio.exe"
    if home_pio.is_file():
        return str(home_pio)

    raise FileNotFoundError(
        "Could not find PlatformIO CLI ('pio'). Expected it on PATH or at "
        f"{home_pio}."
    )


class PicoCli:
    """Minimal synchronous client for the Pi Pico Debugger CLI on COM5."""

    def __init__(self, port: str, timeout: float = 1.0) -> None:
        self.port = port
        self.timeout = timeout
        self._ser: Optional[serial.Serial] = None

    def __enter__(self) -> "PicoCli":
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = 115200
        ser.timeout = 0.05
        ser.write_timeout = 1.0
        ser.dtr = True
        ser.rts = False
        ser.open()
        self._ser = ser

        # Drain auto-welcome banner emitted ~50 ms after DTR rises
        time.sleep(0.15)
        self._drain()
        # Disable local echo for clean scripted parsing
        self.send("echo off", check_ok=False)
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._ser is not None and self._ser.is_open:
            self._ser.close()
        self._ser = None

    def _drain(self) -> bytes:
        assert self._ser is not None
        chunks = []
        while True:
            n = self._ser.in_waiting
            data = self._ser.read(n if n > 0 else 1)
            if not data:
                break
            chunks.append(data)
        return b"".join(chunks)

    def send(self, command: str, check_ok: bool = True) -> str:
        assert self._ser is not None
        self._ser.reset_input_buffer()
        self._ser.write((command.strip() + "\r\n").encode("ascii"))
        self._ser.flush()

        deadline = time.monotonic() + self.timeout
        buf = bytearray()
        while time.monotonic() < deadline:
            chunk = self._ser.read(self._ser.in_waiting or 1)
            if chunk:
                buf.extend(chunk)
                if buf.endswith(b"> "):
                    break
        text = buf.decode("utf-8", errors="replace")
        if text.endswith("> "):
            text = text[:-2]
        text = text.replace("\r\n", "\n").strip()

        if check_ok and text.startswith("ERR:"):
            raise RuntimeError(f"Debugger CLI error for '{command}': {text}")
        return text

    # --- Open-drain safe primitives ---
    def od_assert_low(self, ch: int) -> None:
        """Pull an open-drain channel LOW."""
        self.send(f"set {ch} 0")

    def od_release(self, ch: int) -> None:
        """Release an open-drain channel to high-Z INPUT (external pull-up pulls HIGH)."""
        self.send(f"mode {ch} in")

    def release_all_control_lines(self) -> None:
        """Release RESET_N and both BOOTMODE pins to safe high-Z INPUT."""
        self.od_release(CH_RESET_N)
        self.od_release(CH_HOST_BOOT)
        self.od_release(CH_BT_BOOT)

    def reset_board(self) -> None:
        """Reset both ESP32s into normal SPI flash boot."""
        self.od_release(CH_HOST_BOOT)
        self.od_release(CH_BT_BOOT)
        self.od_assert_low(CH_RESET_N)
        time.sleep(RESET_HOLD_S)
        self.od_release(CH_RESET_N)

    def enter_bootloader(self, target: str) -> None:
        """Put 'host' (including 'host-n8r2') or 'bt' into ROM UART download mode (resets both chips)."""
        if target in ("host", "host-n8r2"):
            boot_ch, other_ch = CH_HOST_BOOT, CH_BT_BOOT
        elif target == "bt":
            boot_ch, other_ch = CH_BT_BOOT, CH_HOST_BOOT
        else:
            raise ValueError(f"Unknown target: {target}")

        self.od_release(other_ch)
        self.od_assert_low(boot_ch)
        self.od_assert_low(CH_RESET_N)
        time.sleep(RESET_HOLD_S)
        self.od_release(CH_RESET_N)
        time.sleep(BOOT_SETTLE_S)
        # Release BOOTMODE after the chip has latched download mode so the next
        # reset boots directly into normal flash firmware.
        self.od_release(boot_ch)


def target_config(target: str, args: argparse.Namespace) -> Tuple[str, str]:
    if target == "host":
        return "esp32-host", args.host_port
    if target == "host-n8r2":
        return "esp32-host-n8r2", args.host_port
    if target == "bt":
        return "esp32-bt", args.bt_port
    raise ValueError(f"Unknown target: {target}")


def cmd_status(args: argparse.Namespace) -> int:
    with PicoCli(args.cli_port) as cli:
        print(cli.send("status", check_ok=False))
    return 0


def cmd_reset(args: argparse.Namespace) -> int:
    with PicoCli(args.cli_port) as cli:
        cli.reset_board()
    print("Board reset complete (CH1/CH2 released high-Z, CH0 pulsed LOW 100 ms -> high-Z).")
    return 0


def cmd_bootloader(args: argparse.Namespace) -> int:
    with PicoCli(args.cli_port) as cli:
        cli.enter_bootloader(args.target)
    _, port = target_config(args.target, args)
    print(
        f"ESP32-{args.target.upper()} is now in UART download mode on {port} "
        "(BOOTMODE released high-Z)."
    )
    return 0


def cmd_flash(args: argparse.Namespace) -> int:
    pio = find_pio()
    env_name, upload_port = target_config(args.target, args)

    if not args.skip_build:
        print(f"Building {env_name}...")
        build_res = subprocess.run(
            [pio, "run", "-e", env_name],
            cwd=str(REPO_ROOT),
        )
        if build_res.returncode != 0:
            return build_res.returncode

    print(f"Entering UART download mode for {env_name} via {args.cli_port}...")
    with PicoCli(args.cli_port) as cli:
        cli.enter_bootloader(args.target)

    try:
        # Omit `-t nobuild` so PlatformIO always flashes bootloader, partitions,
        # boot_app0, and firmware (required on blank/unprogrammed ESP32 modules).
        upload_cmd = [pio, "run", "-e", env_name, "-t", "upload", "--upload-port", upload_port]
        upload_env = os.environ.copy()
        esptool_cfg = REPO_ROOT / "esptool.cfg"
        if esptool_cfg.is_file():
            upload_env.setdefault("ESPTOOL_CFGFILE", str(esptool_cfg))
        print(f"Uploading {env_name} over {upload_port}...")
        upload_res = subprocess.run(upload_cmd, cwd=str(REPO_ROOT), env=upload_env)
        if upload_res.returncode != 0:
            return upload_res.returncode
    finally:
        with PicoCli(args.cli_port) as cli:
            if args.no_reset:
                cli.release_all_control_lines()
            else:
                print("Resetting board to boot new firmware...")
                cli.reset_board()

    return 0


def open_uart_port(port: str, baud: int) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.05
    # DTR=True is required by the Pi Pico TinyUSB CDC bridge to forward UART RX
    ser.dtr = True
    ser.rts = False
    ser.open()
    ser.reset_input_buffer()
    return ser


def cmd_monitor(args: argparse.Namespace) -> int:
    ports: Dict[str, serial.Serial] = {}
    try:
        if args.target in ("host", "both"):
            ports["HOST"] = open_uart_port(args.host_port, args.baud)
        if args.target in ("bt", "both"):
            ports["BT"] = open_uart_port(args.bt_port, args.baud)

        # Open UART ports BEFORE resetting so early boot output is never missed
        if args.reset:
            time.sleep(0.05)
            with PicoCli(args.cli_port) as cli:
                cli.reset_board()

        multi = len(ports) > 1
        line_bufs: Dict[str, str] = {k: "" for k in ports}
        end_time = (
            time.monotonic() + args.seconds if args.seconds > 0 else float("inf")
        )

        while time.monotonic() < end_time:
            had_data = False
            for label, ser in ports.items():
                n = ser.in_waiting
                if n > 0:
                    had_data = True
                    text = ser.read(n).decode("utf-8", errors="replace")
                    if not multi:
                        sys.stdout.write(text)
                        sys.stdout.flush()
                    else:
                        line_bufs[label] += text.replace("\r\n", "\n").replace("\r", "\n")
                        while "\n" in line_bufs[label]:
                            line, line_bufs[label] = line_bufs[label].split("\n", 1)
                            sys.stdout.write(f"[{label}] {line}\n")
                            sys.stdout.flush()
            if not had_data:
                time.sleep(0.01)

        if multi:
            for label, rem in line_bufs.items():
                if rem:
                    sys.stdout.write(f"[{label}] {rem}\n")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        for ser in ports.values():
            if ser.is_open:
                ser.close()

    return 0


def cmd_raw(args: argparse.Namespace) -> int:
    raw_cmd = " ".join(args.command)
    with PicoCli(args.cli_port) as cli:
        print(cli.send(raw_cmd, check_ok=False))
    return 0


def discover_test_suites(filter_name: Optional[str]) -> List[str]:
    test_dir = REPO_ROOT / "test"
    suites = sorted(
        d.name for d in test_dir.iterdir()
        if d.is_dir() and d.name.startswith("test_")
    )
    if filter_name:
        suites = [s for s in suites if filter_name in s]
    return suites


def cmd_test(args: argparse.Namespace) -> int:
    pio = find_pio()
    env_name, port = target_config(args.target, args)
    suites = discover_test_suites(args.filter)
    if not suites:
        print(f"ERROR: No test suites found matching '{args.filter}'.", file=sys.stderr)
        return 1

    upload_env = os.environ.copy()
    esptool_cfg = REPO_ROOT / "esptool.cfg"
    if esptool_cfg.is_file():
        upload_env.setdefault("ESPTOOL_CFGFILE", str(esptool_cfg))

    summary_re = re.compile(r"^(\d+)\s+Tests\s+(\d+)\s+Failures\s+(\d+)\s+Ignored", re.MULTILINE)
    total_tests = 0
    total_failures = 0
    total_ignored = 0
    suite_failures: List[str] = []

    for suite in suites:
        print(f"\n====================================================================")
        print(f"HARDWARE TEST SUITE: {suite} ({env_name} on {port})")
        print(f"====================================================================")

        # 1. Build test binary
        build_res = subprocess.run(
            [pio, "test", "-e", env_name, "-f", suite, "--without-uploading", "--without-testing"],
            cwd=str(REPO_ROOT),
        )
        if build_res.returncode != 0:
            suite_failures.append(f"{suite} (build failed)")
            continue

        # 2. Enter download mode & upload test binary
        with PicoCli(args.cli_port) as cli:
            cli.enter_bootloader(args.target)

        up_res = subprocess.run(
            [
                pio, "test", "-e", env_name, "-f", suite,
                "--without-building", "--without-testing",
                "--upload-port", port,
            ],
            cwd=str(REPO_ROOT),
            env=upload_env,
        )
        if up_res.returncode != 0:
            with PicoCli(args.cli_port) as cli:
                cli.release_all_control_lines()
            suite_failures.append(f"{suite} (upload failed)")
            continue

        # 3. Open UART BEFORE resetting so early Unity output is never missed
        captured = []
        match = None
        ser = open_uart_port(port, args.baud)
        try:
            time.sleep(0.05)
            with PicoCli(args.cli_port) as cli:
                cli.reset_board()

            deadline = time.monotonic() + args.timeout
            buf = ""
            while time.monotonic() < deadline:
                n = ser.in_waiting
                if n > 0:
                    chunk = ser.read(n).decode("utf-8", errors="replace")
                    sys.stdout.write(chunk)
                    sys.stdout.flush()
                    captured.append(chunk)
                    buf += chunk.replace("\r\n", "\n").replace("\r", "\n")
                    m = summary_re.search(buf)
                    if m:
                        # Drain trailing OK/FAIL line
                        time.sleep(0.15)
                        rem = ser.read(ser.in_waiting or 0).decode("utf-8", errors="replace")
                        if rem:
                            sys.stdout.write(rem)
                            sys.stdout.flush()
                        match = m
                        break
                else:
                    time.sleep(0.01)
        finally:
            if ser.is_open:
                ser.close()

        if match is None:
            print(f"\n[FAIL] {suite}: timed out after {args.timeout}s waiting for Unity summary!")
            suite_failures.append(f"{suite} (timeout)")
            continue

        t_cnt, f_cnt, i_cnt = map(int, match.groups())
        total_tests += t_cnt
        total_failures += f_cnt
        total_ignored += i_cnt
        if f_cnt > 0 or t_cnt == 0:
            suite_failures.append(f"{suite} ({f_cnt} failures / {t_cnt} tests)")

    print(f"\n====================================================================")
    print(f"HARDWARE TEST TOTAL ({env_name}): {total_tests} Tests, {total_failures} Failures, {total_ignored} Ignored")
    print(f"====================================================================")

    if args.reflash:
        print(f"\nReflashing production firmware for {env_name}...")
        flash_args = argparse.Namespace(
            cli_port=args.cli_port,
            host_port=args.host_port,
            bt_port=args.bt_port,
            target=args.target,
            skip_build=False,
            no_reset=False,
        )
        rc = cmd_flash(flash_args)
        if rc != 0:
            print("ERROR: Failed to reflash production firmware!", file=sys.stderr)
            return rc

    if suite_failures:
        print("FAILED SUITES:", ", ".join(suite_failures))
        return 1
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Control the Pi Pico Debugger for preamp-esp32 flashing and testing."
    )
    p.add_argument("--cli-port", default=DEFAULT_CLI_PORT, help=f"Debugger GPIO CLI port (default: {DEFAULT_CLI_PORT})")
    p.add_argument("--host-port", default=DEFAULT_HOST_PORT, help=f"ESP32-Host UART port (default: {DEFAULT_HOST_PORT})")
    p.add_argument("--bt-port", default=DEFAULT_BT_PORT, help=f"ESP32-BT UART port (default: {DEFAULT_BT_PORT})")

    sub = p.add_subparsers(dest="subcmd", required=True)

    s_status = sub.add_parser("status", help="Show Pi Pico Debugger GPIO and UART bridge status")
    s_status.set_defaults(func=cmd_status)

    s_reset = sub.add_parser("reset", help="Open-drain reset of both ESP32s into normal boot")
    s_reset.set_defaults(func=cmd_reset)

    s_boot = sub.add_parser("bootloader", help="Put host or bt ESP32 into UART download mode")
    s_boot.add_argument("target", choices=("host", "bt"))
    s_boot.set_defaults(func=cmd_bootloader)

    s_flash = sub.add_parser("flash", help="Build, enter download mode, upload, and reset board")
    s_flash.add_argument("target", choices=("host", "host-n8r2", "bt"))
    s_flash.add_argument("--skip-build", action="store_true", help="Upload existing build without recompiling")
    s_flash.add_argument("--no-reset", action="store_true", help="Do not reset board after upload")
    s_flash.set_defaults(func=cmd_flash)

    s_mon = sub.add_parser("monitor", help="Capture UART debug logs from host, bt, or both")
    s_mon.add_argument("target", choices=("host", "bt", "both"))
    s_mon.add_argument("--seconds", type=float, default=10.0, help="Capture duration in seconds (0 = until Ctrl+C)")
    s_mon.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"UART baud rate (default: {DEFAULT_BAUD})")
    s_mon.add_argument("--reset", action="store_true", help="Reset board right after opening UART port(s) to capture boot logs")
    s_mon.set_defaults(func=cmd_monitor)

    s_raw = sub.add_parser("cmd", help="Send a raw command to the Pi Pico Debugger CLI (COM5)")
    s_raw.add_argument("command", nargs="+")
    s_raw.set_defaults(func=cmd_raw)

    s_test = sub.add_parser("test", help="Build, flash, and run PlatformIO Unity unit tests on live hardware")
    s_test.add_argument("target", choices=("host", "host-n8r2", "bt"))
    s_test.add_argument("-f", "--filter", default=None, help="Run only suites matching substring (e.g. test_dsp_core)")
    s_test.add_argument("--timeout", type=float, default=30.0, help="Per-suite Unity timeout in seconds (default: 30)")
    s_test.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"UART baud rate (default: {DEFAULT_BAUD})")
    s_test.add_argument("--reflash", action="store_true", help="Reflash production firmware after tests finish")
    s_test.set_defaults(func=cmd_test)

    return p


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
