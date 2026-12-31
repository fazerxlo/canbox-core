#!/usr/bin/env python3
"""
Standalone bench preflight checker for OpenCanbox NUC131 (Linux).

Verifies all hardware and host-side connections before flashing or running SVT:
  1. [USB]       ST-Link V2, CH340 SLCAN, FTDI USB-UART, and /dev/ttyRealCanbox symlink
  2. [CAN0]      SocketCAN interface UP state, competing processes, and 1.5s passive bus check
  3. [CAN->UART] Emulates PSA Comfort CAN wake/ignition (0x0F6/0x036) + door toggle (0x220)
                 and verifies matching Hiworld 0x12 UART uplink frames with checksum validation
  4. [UART]      Hiworld 38,400 8N1 probe (0x30 / 0x24) or passive RX with checksum validation
  5. [ST-LINK]   Non-destructive SWD probe (NO flash/reset/halt) + CAN0 TEC/REC/BOFF/SILENT

Exit code is 0 only when all required checks pass (non-zero otherwise).
"""
import argparse
import os
import re
import select
import socket
import struct
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

try:
    import serial  # type: ignore
except ImportError:
    serial = None

# USB VID:PID targets
USB_STLINK_IDS = ("0483:3748", "0483:374b")
USB_CH340_ID = "1a86:7523"
USB_FTDI_ID = "0403:6001"

DEFAULT_UART_PORT = "/dev/ttyRealCanbox"
DEFAULT_UART_BAUD = 38400
DEFAULT_CAN_IFACE = "can0"

# Physical BSI cyclic IDs that indicate a live vehicle/BSI on the bus during SVT mode
BSI_CYCLIC_IDS = {
    0x036: "BSI_IGN_DIMMER",
    0x0F6: "BSI_BODY_TEMP",
    0x260: "BSI_PROFILES",
    0x128: "BSI_DASH_LIGHTS",
    0x220: "BSI_DOORS",
    0x221: "BSI_TRIP_INST",
}

# Hiworld frames (header 0x5A 0xA5 <len> <cmd> <payload...> <cs>)
# cs = ((len + cmd + sum(payload)) - 1) & 0xFF
PROBE_FRAMES = {
    "0x30": bytes([0x5A, 0xA5, 0x00, 0x30, 0x2F]),
    "0x24": bytes([0x5A, 0xA5, 0x02, 0x24, 0x22, 0x00, 0x47]),
}

# Emulated PSA Comfort CAN2004 frames for bench wake + end-to-end CAN->UART verification
CAN_WAKE_0F6 = (0x0F6, bytes([0x08, 0x5A, 0x00, 0x00, 0x00, 0xFF, 0x67, 0x00]))  # Ignition ON
CAN_WAKE_036 = (0x036, bytes([0x0E, 0x00, 0x00, 0x20, 0x01, 0x00, 0x00, 0xA0]))  # Ignition ON + dimmer
CAN_DOOR_CLOSED = (0x220, bytes([0x04, 0x00]))  # All doors closed (idle bus flag)
CAN_DOOR_FL_OPEN = (0x220, bytes([0x80, 0x00]))  # Front-Left (Driver) door OPEN -> UART 0x12 B2 & 0x80

# NUC131 CAN0 & GPIO MMIO register addresses (read-only)
CAN0_CON = 0x40180000
CAN0_STATUS = 0x40180004
CAN0_ERR = 0x40180008
CAN0_TEST = 0x40180014
GPIOC_DOUT = 0x50004088

LEC_NAMES = {
    0: "NoError",
    1: "StuffError",
    2: "FormError",
    3: "AckError",
    4: "Bit1Error",
    5: "Bit0Error",
    6: "CRCError",
    7: "Unused",
}


@dataclass
class CheckResult:
    section: str
    status: str  # PASS, WARN, FAIL, SKIP
    summary: str


def repo_root() -> str:
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def hiworld_checksum(length: int, cmd: int, payload: bytes) -> int:
    return ((length + cmd + sum(payload)) - 1) & 0xFF


def extract_hiworld_frames(buf: bytearray) -> List[Tuple[int, bytes]]:
    """Parse all valid 0x5A 0xA5 frames from buffer, mutating buf in-place."""
    frames: List[Tuple[int, bytes]] = []
    while len(buf) >= 5:
        idx = buf.find(b"\x5A\xA5")
        if idx < 0:
            # Keep a trailing 0x5A in case the next chunk starts with 0xA5
            if buf and buf[-1] == 0x5A:
                del buf[:-1]
            else:
                buf.clear()
            break
        if idx > 0:
            del buf[:idx]
        if len(buf) < 5:
            break
        length = buf[2]
        frame_len = 4 + length + 1
        if len(buf) < frame_len:
            break
        cmd = buf[3]
        payload = bytes(buf[4 : 4 + length])
        rx_cs = buf[4 + length]
        exp_cs = hiworld_checksum(length, cmd, payload)
        if rx_cs == exp_cs:
            frames.append((cmd, payload))
            del buf[:frame_len]
        else:
            # Invalid checksum: advance 1 byte to resync
            del buf[:1]
    return frames


def check_usb(uart_port: str, skip_stlink: bool) -> CheckResult:
    print("=== [USB] Checking USB devices and serial symlinks ===")
    try:
        proc = subprocess.run(
            ["lsusb"],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
    except FileNotFoundError:
        print("  [FAIL] `lsusb` not found in PATH (install usbutils).")
        return CheckResult("[USB]", "FAIL", "lsusb not installed")
    except subprocess.TimeoutExpired:
        print("  [FAIL] `lsusb` timed out.")
        return CheckResult("[USB]", "FAIL", "lsusb timed out")

    if proc.returncode != 0:
        msg = proc.stderr.strip() or f"exit code {proc.returncode}"
        print(f"  [FAIL] `lsusb` failed: {msg}")
        return CheckResult("[USB]", "FAIL", f"lsusb error: {msg}")

    lines = proc.stdout.splitlines()

    def find_usb(ids: Tuple[str, ...]) -> Optional[str]:
        for line in lines:
            low = line.lower()
            for vid_pid in ids:
                if f"id {vid_pid}" in low:
                    return line.strip()
        return None

    stlink_line = find_usb(USB_STLINK_IDS)
    ch340_line = find_usb((USB_CH340_ID,))
    ftdi_line = find_usb((USB_FTDI_ID,))

    missing_req: List[str] = []
    warnings: List[str] = []

    if stlink_line:
        print(f"  [OK]   ST-Link V2:     {stlink_line}")
    elif skip_stlink:
        print("  [WARN] ST-Link V2:     not found (ignored due to --skip-stlink)")
        warnings.append("no ST-Link")
    else:
        print("  [FAIL] ST-Link V2:     not found (expected 0483:3748 or 0483:374b)")
        missing_req.append("ST-Link")

    if ch340_line:
        print(f"  [OK]   CH340 SLCAN:    {ch340_line}")
    else:
        print(f"  [FAIL] CH340 SLCAN:    not found (expected {USB_CH340_ID})")
        missing_req.append("CH340")

    if ftdi_line:
        print(f"  [OK]   FTDI USB-UART:  {ftdi_line}")
    else:
        print(f"  [FAIL] FTDI USB-UART:  not found (expected {USB_FTDI_ID})")
        missing_req.append("FTDI")

    if os.path.exists(uart_port):
        real_target = os.path.realpath(uart_port)
        kind = "symlink" if os.path.islink(uart_port) else "device"
        print(f"  [OK]   UART node:      {uart_port} ({kind} -> {real_target})")
    else:
        print(f"  [FAIL] UART node:      {uart_port} not found (check udev rules / FTDI cable)")
        missing_req.append(os.path.basename(uart_port))

    if missing_req:
        return CheckResult("[USB]", "FAIL", f"Missing: {', '.join(missing_req)}")
    if warnings:
        return CheckResult("[USB]", "WARN", f"OK ({', '.join(warnings)})")
    return CheckResult("[USB]", "PASS", "ST-Link, CH340, FTDI, /dev/ttyRealCanbox present")


def check_competing_can_processes() -> Tuple[List[str], List[str]]:
    """Return (slcand_procs, savvycan_procs) from `ps`."""
    slcand_procs: List[str] = []
    savvycan_procs: List[str] = []
    try:
        proc = subprocess.run(
            ["ps", "-eo", "pid=,args="],
            capture_output=True,
            text=True,
            timeout=3.0,
            check=False,
        )
        for line in proc.stdout.splitlines():
            s = line.strip()
            if not s:
                continue
            low = s.lower()
            # Skip our own python command line if it mentions slcand/savvycan
            if "check_nuc131_bench.py" in low:
                continue
            if re.search(r"(^|/|\s)slcand(\s|$)", low):
                slcand_procs.append(s)
            if "savvycan" in low:
                savvycan_procs.append(s)
    except Exception:
        pass
    return slcand_procs, savvycan_procs


def check_can0(iface: str, listen_sec: float) -> Tuple[CheckResult, bool, bool]:
    """Return (CheckResult, can_is_up, bsi_traffic_detected)."""
    print(f"\n=== [CAN0] Checking SocketCAN interface `{iface}` ===")
    try:
        proc = subprocess.run(
            ["ip", "-s", "link", "show", iface],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
    except FileNotFoundError:
        print("  [FAIL] `ip` command not found in PATH.")
        return CheckResult("[CAN0]", "FAIL", "`ip` tool missing"), False, False
    except subprocess.TimeoutExpired:
        print(f"  [FAIL] `ip -s link show {iface}` timed out.")
        return CheckResult("[CAN0]", "FAIL", "ip link timed out"), False, False

    if proc.returncode != 0:
        print(f"  [FAIL] Interface `{iface}` does not exist.")
        print("         Hint: Bring it up with `./tools/bench/slcan.sh` (do not run raw slcand).")
        return CheckResult("[CAN0]", "FAIL", f"{iface} missing (run ./tools/bench/slcan.sh)"), False, False

    first_line = proc.stdout.splitlines()[0] if proc.stdout.splitlines() else ""
    is_up = bool(re.search(r"<[^>]*\bUP\b[^>]*>", first_line))
    if not is_up:
        print(f"  [FAIL] Interface `{iface}` is DOWN: {first_line}")
        print("         Hint: Bring it up with `./tools/bench/slcan.sh`.")
        return CheckResult("[CAN0]", "FAIL", f"{iface} DOWN (run ./tools/bench/slcan.sh)"), False, False

    print(f"  [OK]   {first_line}")
    # Print compact RX/TX stats lines from `ip -s link show`
    for line in proc.stdout.splitlines()[1:]:
        stripped = line.strip()
        if stripped:
            print(f"         {stripped}")

    warnings: List[str] = []
    slcand_procs, savvycan_procs = check_competing_can_processes()
    if len(slcand_procs) > 1:
        print(f"  [WARN] Multiple `slcand` processes detected ({len(slcand_procs)}):")
        for p in slcand_procs:
            print(f"         {p}")
        warnings.append(f"{len(slcand_procs)} slcand procs")
    elif len(slcand_procs) == 1:
        print(f"  [OK]   Single `slcand` active: {slcand_procs[0]}")
    else:
        print("  [INFO] No `slcand` process detected (native/vcan or kernel CAN driver).")

    if savvycan_procs:
        print(f"  [WARN] Competing `SavvyCAN` process detected:")
        for p in savvycan_procs:
            print(f"         {p}")
        warnings.append("SavvyCAN running")

    # Passive listen on SocketCAN for listen_sec
    print(f"  [*]    Passively listening on `{iface}` for {listen_sec:.1f}s...")
    seen_ids: Dict[int, int] = {}
    err_frames = 0
    try:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((iface,))
        sock.setblocking(False)
        deadline = time.monotonic() + listen_sec
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rlist, _, _ = select.select([sock], [], [], min(remaining, 0.1))
            if not rlist:
                continue
            raw = sock.recv(16)
            if len(raw) < 16:
                continue
            can_id, _dlc, _data = struct.unpack("<IB3x8s", raw)
            if can_id & 0x20000000:
                err_frames += 1
                continue
            std_id = can_id & 0x1FFFFFFF
            seen_ids[std_id] = seen_ids.get(std_id, 0) + 1
        sock.close()
    except OSError as exc:
        print(f"  [FAIL] Failed to listen on `{iface}`: {exc}")
        return CheckResult("[CAN0]", "FAIL", f"SocketCAN listen error: {exc}"), False, False

    total_frames = sum(seen_ids.values())
    bsi_seen = sorted(cid for cid in seen_ids if cid in BSI_CYCLIC_IDS)

    if total_frames == 0 and err_frames == 0:
        print("  [OK]   Bus is clean/quiet (0 frames received in passive window).")
    else:
        id_summary = ", ".join(f"0x{cid:03X}({cnt})" for cid, cnt in sorted(seen_ids.items())[:10])
        if len(seen_ids) > 10:
            id_summary += f", ... (+{len(seen_ids) - 10} more)"
        print(f"  [INFO] Observed {total_frames} frame(s), {err_frames} error frame(s): {id_summary or 'none'}")

    if bsi_seen:
        bsi_desc = ", ".join(f"0x{cid:03X}({BSI_CYCLIC_IDS[cid]})" for cid in bsi_seen)
        print(f"  [WARN] Unexpected Physical BSI cyclic traffic on bus: {bsi_desc}")
        print("         Isolate Physical BSI before running SVT against simulator/bench.")
        warnings.append(f"BSI traffic ({', '.join(f'0x{c:03X}' for c in bsi_seen)})")
    elif total_frames > 0:
        warnings.append(f"{total_frames} frames on bus")

    if err_frames > 0:
        warnings.append(f"{err_frames} CAN err frames")

    if warnings:
        return CheckResult("[CAN0]", "WARN", "; ".join(warnings)), True, bool(bsi_seen)
    return CheckResult("[CAN0]", "PASS", f"{iface} UP, clean/isolated bus"), True, False


def send_can_frame(sock: socket.socket, can_id: int, data: bytes) -> None:
    pkt = struct.pack("<IB3x8s", can_id & 0x7FF, len(data), data.ljust(8, b"\x00"))
    sock.send(pkt)


def _drain_uart(ser, buf: bytearray, frames_out: List[Tuple[int, bytes]]) -> int:
    chunk = ser.read(256)
    if not chunk:
        return 0
    buf.extend(chunk)
    frames_out.extend(extract_hiworld_frames(buf))
    return len(chunk)


def check_can_and_uart(
    iface: str,
    can_is_up: bool,
    bsi_detected: bool,
    port: str,
    baud: int,
    timeout_s: float,
    probe_key: str,
    skip_uart_tx: bool,
    skip_can_tx: bool,
    force_can_tx: bool,
) -> Tuple[CheckResult, CheckResult]:
    """Emulate PSA CAN wake + door toggle on can0 and verify Hiworld UART responses."""
    print(f"\n=== [CAN->UART & UART] Emulating CAN on `{iface}` and verifying `{port}` @ {baud} 8N1 ===")
    if serial is None:
        print("  [FAIL] `pyserial` is not installed (`pip install pyserial`).")
        return (
            CheckResult("[CAN->UART]", "FAIL", "pyserial not installed"),
            CheckResult("[UART]", "FAIL", "pyserial not installed"),
        )

    if not os.path.exists(port):
        print(f"  [FAIL] Serial device `{port}` does not exist.")
        return (
            CheckResult("[CAN->UART]", "FAIL", f"{port} not found"),
            CheckResult("[UART]", "FAIL", f"{port} not found"),
        )

    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
        )
    except Exception as exc:
        print(f"  [FAIL] Could not open `{port}`: {exc}")
        return (
            CheckResult("[CAN->UART]", "FAIL", f"UART open failed: {exc}"),
            CheckResult("[UART]", "FAIL", f"open failed: {exc}"),
        )

    do_can_tx = not skip_can_tx and can_is_up and (not bsi_detected or force_can_tx)
    can_skip_reason = ""
    if skip_can_tx:
        can_skip_reason = "Skipped via --skip-can-tx"
    elif not can_is_up:
        can_skip_reason = f"{iface} not UP"
    elif bsi_detected and not force_can_tx:
        can_skip_reason = "Physical BSI detected on bus (use --force-can-tx to override)"

    can_sock: Optional[socket.socket] = None
    if do_can_tx:
        try:
            can_sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            can_sock.bind((iface,))
        except OSError as exc:
            print(f"  [FAIL] Could not bind `{iface}` for CAN emulation: {exc}")
            do_can_tx = False
            can_skip_reason = f"SocketCAN bind error: {exc}"

    all_frames: List[Tuple[int, bytes]] = []
    raw_rx_count = 0
    door_open_verified = False
    door_closed_verified = False

    try:
        ser.reset_input_buffer()
        buf = bytearray()

        # Phase 1: Wake NUC131 via CAN (0x0F6 + 0x036 + baseline 0x220 closed)
        if do_can_tx and can_sock is not None:
            print("  [*]    Phase 1: Emulating PSA wake/ignition (0x0F6, 0x036) + doors closed (0x220=04 00)...")
            for _ in range(5):
                send_can_frame(can_sock, *CAN_WAKE_0F6)
                send_can_frame(can_sock, *CAN_WAKE_036)
                send_can_frame(can_sock, *CAN_DOOR_CLOSED)
                step_end = time.monotonic() + 0.1
                while time.monotonic() < step_end:
                    raw_rx_count += _drain_uart(ser, buf, all_frames)

        # Phase 2: UART probe (0x30 or 0x24) or passive listen
        if skip_uart_tx:
            print(f"  [*]    Phase 2: Passive UART listen (--skip-uart-tx) for {timeout_s:.1f}s...")
        else:
            tx_frame = PROBE_FRAMES[probe_key]
            print(f"  [*]    Phase 2: Sending Hiworld {probe_key} probe: {tx_frame.hex(' ').upper()}")
            ser.write(tx_frame)
            ser.flush()

        probe_deadline = time.monotonic() + timeout_s
        next_keepalive = time.monotonic() + 0.2
        while time.monotonic() < probe_deadline:
            now = time.monotonic()
            if do_can_tx and can_sock is not None and now >= next_keepalive:
                send_can_frame(can_sock, *CAN_WAKE_0F6)
                next_keepalive = now + 0.2
            prev_len = len(all_frames)
            raw_rx_count += _drain_uart(ser, buf, all_frames)
            if len(all_frames) > prev_len and any(cmd == 0xF0 for cmd, _ in all_frames[prev_len:]):
                break

        # Phase 3: End-to-end CAN 0x220 door OPEN -> CLOSED toggle verified via UART 0x12
        if do_can_tx and can_sock is not None:
            print("  [*]    Phase 3a: Emulating CAN 0x220 Driver Door OPEN (80 00) -> expecting UART 0x12 (B2 & 0x80)...")
            open_deadline = time.monotonic() + 1.5
            next_tx = 0.0
            while time.monotonic() < open_deadline:
                now = time.monotonic()
                if now >= next_tx:
                    send_can_frame(can_sock, *CAN_WAKE_0F6)
                    send_can_frame(can_sock, *CAN_DOOR_FL_OPEN)
                    next_tx = now + 0.12
                prev_len = len(all_frames)
                raw_rx_count += _drain_uart(ser, buf, all_frames)
                for cmd, payload in all_frames[prev_len:]:
                    if cmd == 0x12 and len(payload) >= 3 and (payload[2] & 0x80):
                        door_open_verified = True
                        print(f"  [OK]   Verified UART 0x12 Driver Door OPEN:   {payload.hex(' ').upper()}")
                        break
                if door_open_verified:
                    break

            print("  [*]    Phase 3b: Emulating CAN 0x220 All Doors CLOSED (04 00) -> expecting UART 0x12 (!(B2 & 0x80))...")
            close_deadline = time.monotonic() + 1.5
            next_tx = 0.0
            while time.monotonic() < close_deadline:
                now = time.monotonic()
                if now >= next_tx:
                    send_can_frame(can_sock, *CAN_WAKE_0F6)
                    send_can_frame(can_sock, *CAN_DOOR_CLOSED)
                    next_tx = now + 0.12
                prev_len = len(all_frames)
                raw_rx_count += _drain_uart(ser, buf, all_frames)
                for cmd, payload in all_frames[prev_len:]:
                    if cmd == 0x12 and len(payload) >= 3 and (payload[2] & 0x80) == 0:
                        door_closed_verified = True
                        print(f"  [OK]   Verified UART 0x12 All Doors CLOSED:   {payload.hex(' ').upper()}")
                        break
                if door_closed_verified:
                    break
        else:
            print(f"  [INFO] Skipping CAN emulation ({can_skip_reason}).")
    finally:
        if can_sock is not None:
            can_sock.close()
        ser.close()

    # Evaluate [UART]
    if not all_frames:
        print(f"  [NO UART RX] No valid `5A A5 ...` frame received (raw bytes={raw_rx_count}).")
        print("  Troubleshooting hints:")
        print("    - Verify +12V bench power and GND common with FTDI adapter.")
        print("    - Check UART TX/RX polarity (try swapping TX <-> RX).")
        print("    - Box may be in deep sleep or CAN_H/CAN_L swapped/unterminated (120 ohm).")
        if skip_uart_tx:
            print("    - `--skip-uart-tx` was set; passive mode only hears periodic heartbeats/events.")
        uart_res = CheckResult("[UART]", "FAIL", f"NO UART RX (raw={raw_rx_count}B)")
    else:
        fw_version: Optional[str] = None
        cmds_seen: List[str] = []
        logged_cmds = set()
        for cmd, payload in all_frames:
            cmds_seen.append(f"0x{cmd:02X}")
            payload_hex = payload.hex(" ").upper() if payload else "<empty>"
            if cmd == 0xF0 and fw_version is None:
                fw_version = payload.rstrip(b"\x00").decode("ascii", errors="replace").strip()
                print(f"  [OK]   RX Cmd 0xF0 (Version): \"{fw_version}\"  [raw: {payload_hex}]")
            elif cmd not in logged_cmds and cmd != 0xF0:
                logged_cmds.add(cmd)
                print(f"  [OK]   RX Cmd 0x{cmd:02X} (len={len(payload)}): {payload_hex}")

        unique_cmds = ", ".join(dict.fromkeys(cmds_seen))
        if fw_version:
            uart_res = CheckResult("[UART]", "PASS", f"Cmd {unique_cmds} | FW: {fw_version}")
        else:
            uart_res = CheckResult("[UART]", "PASS", f"Valid Hiworld RX: {unique_cmds}")

    # Evaluate [CAN->UART]
    if skip_can_tx:
        e2e_res = CheckResult("[CAN->UART]", "SKIP", "Skipped by user (--skip-can-tx)")
    elif not can_is_up:
        e2e_res = CheckResult("[CAN->UART]", "FAIL", f"Skipped: {iface} not UP")
    elif bsi_detected and not force_can_tx:
        e2e_res = CheckResult("[CAN->UART]", "WARN", "Skipped: Physical BSI on bus (--force-can-tx to run)")
    elif not do_can_tx:
        e2e_res = CheckResult("[CAN->UART]", "FAIL", can_skip_reason)
    elif door_open_verified and door_closed_verified:
        e2e_res = CheckResult("[CAN->UART]", "PASS", "0x0F6/0x036 wake + 0x220->0x12 open/closed verified")
    else:
        missing = []
        if not door_open_verified:
            missing.append("0x12 OPEN")
        if not door_closed_verified:
            missing.append("0x12 CLOSED")
        print(f"  [FAIL] CAN->UART door toggle incomplete (missing: {', '.join(missing)}).")
        print("         Check CAN_H/CAN_L wiring, 120-ohm termination, or ST-Link CAN0 TEC/REC/SILENT.")
        e2e_res = CheckResult("[CAN->UART]", "FAIL", f"Missing UART {', '.join(missing)}")

    return e2e_res, uart_res


def _tcl_read_regs(host: str, port: int, timeout_s: float) -> Optional[Dict[int, int]]:
    """Read NUC131 CAN0/GPIO registers from an already-running OpenOCD TCL server."""
    addrs = (CAN0_CON, CAN0_STATUS, CAN0_ERR, CAN0_TEST, GPIOC_DOUT)
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(timeout_s)
    try:
        sock.connect((host, port))
        regs: Dict[int, int] = {}
        for addr in addrs:
            sock.sendall(f"mdw 0x{addr:08X} 1\x1a".encode("utf-8"))
            buf = bytearray()
            while b"\x1a" not in buf:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buf.extend(chunk)
            out = buf.decode("utf-8", errors="ignore").rstrip("\x1a").strip()
            for line in out.splitlines():
                if ":" in line:
                    regs[addr] = int(line.split(":", 1)[1].strip().split()[0], 16)
                    break
        return regs if len(regs) == len(addrs) else None
    except OSError:
        return None
    finally:
        sock.close()


def _openocd_oneshot_regs(cfg_path: str, timeout_s: float) -> Tuple[Optional[Dict[int, int]], str]:
    """Run a strictly passive, non-destructive OpenOCD probe (init + mdw + shutdown)."""
    addrs = (CAN0_CON, CAN0_STATUS, CAN0_ERR, CAN0_TEST, GPIOC_DOUT)
    cmd = ["openocd", "-f", cfg_path, "-d0", "-c", "init"]
    for addr in addrs:
        cmd.extend(["-c", f"mdw 0x{addr:08X} 1"])
    cmd.extend(["-c", "shutdown"])

    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except FileNotFoundError:
        return None, "`openocd` not found in PATH"
    except subprocess.TimeoutExpired:
        return None, f"openocd timed out after {timeout_s:.1f}s"

    combined = (proc.stdout or "") + "\n" + (proc.stderr or "")
    regs: Dict[int, int] = {}
    for line in combined.splitlines():
        m = re.match(r"^\s*0x([0-9a-fA-F]+):\s*([0-9a-fA-F]+)", line)
        if m:
            addr = int(m.group(1), 16)
            val = int(m.group(2), 16)
            if addr in addrs:
                regs[addr] = val

    if len(regs) == len(addrs):
        return regs, ""

    err_lines = [ln.strip() for ln in combined.splitlines() if ln.strip()]
    tail = err_lines[-1] if err_lines else f"exit code {proc.returncode}"
    return None, tail


def check_stlink(cfg_path: str, timeout_s: float, skip_stlink: bool) -> CheckResult:
    print("\n=== [ST-LINK] Checking NUC131 SWD target (read-only, NO reset/halt) ===")
    if skip_stlink:
        print("  [SKIP] Skipped via --skip-stlink.")
        return CheckResult("[ST-LINK]", "SKIP", "Skipped by user (--skip-stlink)")

    # Prefer attaching to an already-running OpenOCD TCL daemon so we never fight over USB
    regs = _tcl_read_regs("127.0.0.1", 6666, min(timeout_s, 3.0))
    source = "existing OpenOCD TCL :6666"
    err_msg = ""

    if regs is None:
        if not os.path.exists(cfg_path):
            print(f"  [FAIL] OpenOCD config not found: {cfg_path}")
            return CheckResult("[ST-LINK]", "FAIL", f"missing {os.path.basename(cfg_path)}")
        source = f"passive OpenOCD ({os.path.basename(cfg_path)})"
        regs, err_msg = _openocd_oneshot_regs(cfg_path, timeout_s)

    if regs is None:
        print(f"  [FAIL] NUC131 target unreachable via {source}: {err_msg}")
        print("         Check ST-Link SWDIO/SWCLK/GND wiring, +12V/+3.3V power, or competing OpenOCD.")
        return CheckResult("[ST-LINK]", "FAIL", f"SWD unreachable: {err_msg}")

    can_con = regs[CAN0_CON]
    can_sts = regs[CAN0_STATUS]
    can_err = regs[CAN0_ERR]
    can_test = regs[CAN0_TEST]
    pc_dout = regs[GPIOC_DOUT]

    tec = can_err & 0xFF
    rec = (can_err >> 8) & 0x7F
    boff = (can_sts >> 7) & 1
    ewarn = (can_sts >> 6) & 1
    epass = (can_sts >> 5) & 1
    lec = can_sts & 0x07
    silent = (can_test >> 3) & 1
    can_stb = (pc_dout >> 3) & 1

    print(f"  [OK]   NUC131 reachable via {source}")
    print(
        f"         CAN0: TEC={tec} REC={rec} BOFF={boff} EPASS={epass} EWARN={ewarn} "
        f"SILENT={silent} LEC={lec}({LEC_NAMES.get(lec, '?')})"
    )
    print(
        f"         RAW:  CON=0x{can_con:04X} STS=0x{can_sts:04X} ERR=0x{can_err:04X} "
        f"TEST=0x{can_test:04X} CAN_STB={can_stb}"
    )

    detail = f"TEC={tec} REC={rec} BOFF={boff} SILENT={silent}"
    if boff or tec >= 96 or rec >= 96:
        print("  [WARN] CAN0 error counters or BOFF elevated.")
        return CheckResult("[ST-LINK]", "WARN", detail)
    return CheckResult("[ST-LINK]", "PASS", detail)


def print_summary(results: List[CheckResult]) -> int:
    print("\n" + "=" * 82)
    print(f"{'CHECK':<12} | {'STATUS':<6} | DETAILS")
    print("-" * 82)
    failed = False
    for r in results:
        print(f"{r.section:<12} | {r.status:<6} | {r.summary}")
        if r.status == "FAIL":
            failed = True
    print("=" * 82)
    overall = "FAIL" if failed else "PASS"
    print(f"OVERALL BENCH PREFLIGHT: {overall}")
    return 1 if failed else 0


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    default_cfg = os.path.join(repo_root(), "openocd_nuc131.cfg")
    parser = argparse.ArgumentParser(
        description="Linux bench preflight check for OpenCanbox NUC131 (with CAN->UART emulation)."
    )
    parser.add_argument(
        "--can-iface",
        default=DEFAULT_CAN_IFACE,
        help=f"SocketCAN interface name (default: {DEFAULT_CAN_IFACE})",
    )
    parser.add_argument(
        "--can-listen",
        type=float,
        default=1.5,
        help="Passive CAN listen duration in seconds (default: 1.5)",
    )
    parser.add_argument(
        "--uart-port",
        default=DEFAULT_UART_PORT,
        help=f"UART device/symlink path (default: {DEFAULT_UART_PORT})",
    )
    parser.add_argument(
        "--uart-baud",
        type=int,
        default=DEFAULT_UART_BAUD,
        help=f"UART baud rate (default: {DEFAULT_UART_BAUD})",
    )
    parser.add_argument(
        "--uart-timeout",
        type=float,
        default=2.0,
        help="UART RX wait timeout in seconds (default: 2.0)",
    )
    parser.add_argument(
        "--uart-probe",
        choices=("0x30", "0x24"),
        default="0x30",
        help="Hiworld probe frame to transmit: 0x30 (version) or 0x24 (407 handshake) (default: 0x30)",
    )
    parser.add_argument(
        "--openocd-cfg",
        default=default_cfg,
        help=f"Path to OpenOCD config (default: {default_cfg})",
    )
    parser.add_argument(
        "--stlink-timeout",
        type=float,
        default=5.0,
        help="ST-Link/OpenOCD probe timeout in seconds (default: 5.0)",
    )
    parser.add_argument(
        "--skip-can-tx",
        action="store_true",
        help="Do not emulate CAN frames on can0; passive CAN check only.",
    )
    parser.add_argument(
        "--force-can-tx",
        action="store_true",
        help="Emulate CAN frames even if Physical BSI traffic was detected during passive listen.",
    )
    parser.add_argument(
        "--skip-uart-tx",
        action="store_true",
        help="Do not transmit UART probe frame; passive listen only.",
    )
    parser.add_argument(
        "--skip-stlink",
        action="store_true",
        help="Skip ST-Link / SWD OpenOCD probe.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    usb_res = check_usb(args.uart_port, args.skip_stlink)
    can_res, can_is_up, bsi_detected = check_can0(args.can_iface, args.can_listen)
    e2e_res, uart_res = check_can_and_uart(
        iface=args.can_iface,
        can_is_up=can_is_up,
        bsi_detected=bsi_detected,
        port=args.uart_port,
        baud=args.uart_baud,
        timeout_s=args.uart_timeout,
        probe_key=args.uart_probe,
        skip_uart_tx=args.skip_uart_tx,
        skip_can_tx=args.skip_can_tx,
        force_can_tx=args.force_can_tx,
    )
    stlink_res = check_stlink(args.openocd_cfg, args.stlink_timeout, args.skip_stlink)
    return print_summary([usb_res, can_res, e2e_res, uart_res, stlink_res])


if __name__ == "__main__":
    sys.exit(main())
