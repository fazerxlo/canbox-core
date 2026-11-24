#!/usr/bin/env python3
"""
tools/sas_sweep_bench.py — Non-destructive 3-Box OEM Steering Angle (SAS) Bench Sweep (C-010).

Uses pure stdlib SocketCAN (can0) + pyserial (/dev/ttyRealCanbox):
  1. Keeps 407 bench ignition + reverse baseline alive (0x036, 0x0F6 B7[7]=1, 0x128, 0x0B6)
     and sends the selected box's HU keepalive (Hiworld / SimpleSoft / Raise).
  2. Sweeps candidate SAS CAN IDs:
       0x10B (DLC 4 & 8), 0x305 (DLC 7 & 8), 0x0C5 (DLC 4),
       0x0A2 (DLC 8), 0x0B2 (DLC 8), 0x084 (DLC 8), 0x0E6 (DLC 8)
     through 0° -> +180° -> -180° -> 0° in three 16-bit BE encodings:
       - signed_be_0p1 : int16 BE (deg * 10)
       - offset_8000   : uint16 BE (0x8000 + deg * 10)
       - offset_8192   : uint16 BE (8192 + deg * 10)
     for 2.0 s each (4 x 0.5 s steps, 50 ms CAN period).
  3. Captures and diffs raw UART RX frames per candidate+format, identifies exact changing
     cmd/payload bytes and polarity, and automatically tests reverse-gate behavior on hits.
  4. Saves raw JSONL + JSON + Markdown summary under runs/sas_sweep_<timestamp>_<box>/.

Usage:
  python3 tools/sas_sweep_bench.py --box hiworld
  python3 tools/sas_sweep_bench.py --box simplesoft
  python3 tools/sas_sweep_bench.py --box raise
  python3 tools/sas_sweep_bench.py --compare runs/sas_sweep_*_hiworld runs/sas_sweep_*_simplesoft runs/sas_sweep_*_raise
"""

import argparse
import datetime
import json
import os
import select
import socket
import struct
import sys
import threading
import time
from collections import defaultdict
from typing import Dict, List, Optional, Tuple, Any

import serial

# SocketCAN constants
AF_CAN = 29
CAN_RAW = 1
CAN_FRAME_FMT = "=IB3x8s"

# 407 Bench Baseline CAN Frames (non-destructive, ignition ON + engine running)
FRAME_036_REV_ON = bytes.fromhex("0E80000F010000A0")   # +APC ON, Reverse bit B1=0x80
FRAME_036_REV_OFF = bytes.fromhex("0E00000F010000A0")  # +APC ON, Reverse OFF
FRAME_0F6_REV_ON = bytes.fromhex("88FFFFFFFF5757A0")   # +APC ON, B7[7]=1 (Reverse ON)
FRAME_0F6_REV_OFF = bytes.fromhex("88FFFFFFFF575720")  # +APC ON, B7[7]=0 (Reverse OFF)
FRAME_128_ON = bytes.fromhex("91E000000080B001")       # Kombi / Key in ignition
FRAME_0B6_ON = bytes.fromhex("1C200000000000D0")       # 900 RPM

CANDIDATES: List[Tuple[int, int]] = [
    (0x10B, 4),
    (0x10B, 8),
    (0x305, 7),
    (0x305, 8),
    (0x0C5, 4),
    (0x0A2, 8),
    (0x0B2, 8),
    (0x084, 8),
    (0x0E6, 8),
]

FORMATS: List[str] = ["signed_be_0p1", "offset_8000", "offset_8192"]
ANGLES: List[int] = [0, 180, -180, 0]


def encode_sas_payload(fmt: str, deg: int, dlc: int) -> bytes:
    """Encode steering angle in degrees into a CAN payload of length `dlc`."""
    deci = int(round(deg * 10))
    if fmt == "signed_be_0p1":
        head = struct.pack(">h", deci)
    elif fmt == "offset_8000":
        head = struct.pack(">H", (0x8000 + deci) & 0xFFFF)
    elif fmt == "offset_8192":
        head = struct.pack(">H", (8192 + deci) & 0xFFFF)
    else:
        raise ValueError(f"Unknown format: {fmt}")
    return head + bytes(max(0, dlc - 2))


# ---------------------------------------------------------------------------
# Protocol Framing & HU Keepalive Helpers (Hiworld / SimpleSoft / Raise)
# ---------------------------------------------------------------------------

def build_hiworld(cmd: int, payload: bytes = b"") -> bytes:
    length = len(payload)
    cs = ((length + cmd + sum(payload)) - 1) & 0xFF
    return bytes([0x5A, 0xA5, length, cmd]) + payload + bytes([cs])


def build_simplesoft(cmd: int, payload: bytes = b"") -> bytes:
    total_len = len(payload) + 3
    cs = (total_len + cmd + sum(payload)) & 0xFF
    return bytes([0xFD, total_len, cmd]) + payload + bytes([cs])


def build_raise(cmd: int, payload: bytes = b"") -> bytes:
    length = len(payload)
    cs = ((cmd + length + sum(payload)) & 0xFF) ^ 0xFF
    return bytes([0x2E, cmd, length]) + payload + bytes([cs])


BOX_CONFIGS = {
    "hiworld": {
        "baud": 38400,
        "init_packets": [
            build_hiworld(0x24, bytes([0x22, 0x00])),  # Car model 0x22 (Peugeot 407)
            build_hiworld(0xFF, bytes([0x01])),        # Ping / keepalive
        ],
        "keepalive_interval": 2.5,
        "keepalive_packets": [
            build_hiworld(0xFF, bytes([0x01])),
        ],
    },
    "simplesoft": {
        "baud": 19200,
        "init_packets": [
            build_simplesoft(0x81, bytes([0x01])),     # Connect state = 1
            build_simplesoft(0x8F, bytes([0x7F])),     # Query ASCII version
            build_simplesoft(0x8F, bytes([0x71])),     # Query XP BCD version
            build_simplesoft(0x90, bytes([0xFF])),     # Query vehicle status
        ],
        "keepalive_interval": 2.5,
        "keepalive_packets": [
            build_simplesoft(0x81, bytes([0x01])),
        ],
    },
    "raise": {
        "baud": 38400,
        "init_packets": [
            build_raise(0xA7, bytes([0x03, 0x01])),    # Car model select (PSA 407)
            build_raise(0x8F, bytes([0x7F])),          # Version query
        ],
        "keepalive_interval": 1.5,
        "keepalive_packets": [
            build_raise(0xA7, bytes([0x03, 0x01])),    # Prevent 17.5s MCU watchdog sleep
        ],
    },
}


class RawProtocolParser:
    """Lossless protocol framer that emits every valid (cmd, payload, raw) packet."""

    def __init__(self, box: str):
        self.box = box
        self.buf = bytearray()

    def feed(self, data: bytes) -> List[Tuple[int, bytes, bytes]]:
        self.buf.extend(data)
        out: List[Tuple[int, bytes, bytes]] = []
        if self.box == "hiworld":
            while len(self.buf) >= 5:
                if self.buf[0] != 0x5A or self.buf[1] != 0xA5:
                    del self.buf[0]
                    continue
                length = self.buf[2]
                if length > 128:
                    del self.buf[0]
                    continue
                frame_len = 5 + length
                if len(self.buf) < frame_len:
                    break
                frame = bytes(self.buf[:frame_len])
                cmd = frame[3]
                payload = frame[4 : 4 + length]
                cs = frame[4 + length]
                expected = ((length + cmd + sum(payload)) - 1) & 0xFF
                if cs == expected:
                    out.append((cmd, payload, frame))
                    del self.buf[:frame_len]
                else:
                    del self.buf[0]
        elif self.box == "simplesoft":
            while len(self.buf) >= 4:
                if self.buf[0] != 0xFD:
                    del self.buf[0]
                    continue
                total_len = self.buf[1]
                if total_len < 3 or total_len > 96:
                    del self.buf[0]
                    continue
                frame_len = total_len + 1
                if len(self.buf) < frame_len:
                    break
                frame = bytes(self.buf[:frame_len])
                cmd = frame[2]
                payload = frame[3 : frame_len - 1]
                cs = frame[frame_len - 1]
                expected = (total_len + cmd + sum(payload)) & 0xFF
                if cs == expected:
                    out.append((cmd, payload, frame))
                    del self.buf[:frame_len]
                else:
                    del self.buf[0]
        elif self.box == "raise":
            while len(self.buf) >= 4:
                if self.buf[0] != 0x2E:
                    del self.buf[0]
                    continue
                cmd = self.buf[1]
                length = self.buf[2]
                if length > 96:
                    del self.buf[0]
                    continue
                frame_len = 4 + length
                if len(self.buf) < frame_len:
                    break
                frame = bytes(self.buf[:frame_len])
                payload = frame[3 : 3 + length]
                cs = frame[3 + length]
                expected = ((cmd + length + sum(payload)) & 0xFF) ^ 0xFF
                if cs == expected:
                    out.append((cmd, payload, frame))
                    del self.buf[:frame_len]
                else:
                    del self.buf[0]
        return out


# ---------------------------------------------------------------------------
# SocketCAN Background Transmitter (Baseline + Active SAS Stimulus)
# ---------------------------------------------------------------------------

class BenchCanDriver:
    def __init__(self, interface: str):
        self.interface = interface
        self.sock: Optional[socket.socket] = None
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._reverse_on = True
        self._sas_frame: Optional[Tuple[int, bytes]] = None  # (can_id, payload)

    def open(self, check_foreign: bool = True):
        self.sock = socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW)
        self.sock.bind((self.interface,))
        self.sock.setblocking(False)
        if check_foreign:
            t_end = time.monotonic() + 0.25
            while time.monotonic() < t_end:
                r, _, _ = select.select([self.sock], [], [], 0.05)
                if r:
                    raw = self.sock.recv(16)
                    cid, _, _ = struct.unpack(CAN_FRAME_FMT, raw)
                    cid &= 0x1FFFFFFF
                    if cid in (0x036, 0x0F6):
                        raise RuntimeError(
                            f"Foreign BSI traffic detected on {self.interface} (CAN ID 0x{cid:03X})! "
                            "Disconnect physical BSI or pass --no-preflight to override."
                        )

    def _send_raw(self, can_id: int, data: bytes):
        if not self.sock:
            return
        dlc = len(data)
        pkt = struct.pack(CAN_FRAME_FMT, can_id, dlc, data.ljust(8, b"\x00"))
        try:
            self.sock.send(pkt)
        except BlockingIOError:
            pass
        except OSError:
            pass

    def set_reverse(self, enabled: bool):
        with self._lock:
            self._reverse_on = enabled

    def set_sas(self, can_id: Optional[int], data: Optional[bytes]):
        with self._lock:
            self._sas_frame = (can_id, data) if (can_id is not None and data is not None) else None

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        tick = 0
        while self._running:
            t0 = time.monotonic()
            with self._lock:
                rev = self._reverse_on
                sas = self._sas_frame

            # Send active SAS frame every 50 ms
            if sas is not None:
                self._send_raw(sas[0], sas[1])
                time.sleep(0.003)

            # Every 100 ms (every 2 ticks): 0x036, 0x0F6, 0x0B6
            if tick % 2 == 0:
                self._send_raw(0x036, FRAME_036_REV_ON if rev else FRAME_036_REV_OFF)
                time.sleep(0.003)
                self._send_raw(0x0F6, FRAME_0F6_REV_ON if rev else FRAME_0F6_REV_OFF)
                time.sleep(0.003)
                self._send_raw(0x0B6, FRAME_0B6_ON)
                time.sleep(0.003)

            # Every 200 ms (every 4 ticks): 0x128
            if tick % 4 == 0:
                self._send_raw(0x128, FRAME_128_ON)

            tick += 1
            elapsed = time.monotonic() - t0
            if elapsed < 0.05:
                time.sleep(0.05 - elapsed)

    def close(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None


# ---------------------------------------------------------------------------
# Serial Link + Raw Capture + Keepalive
# ---------------------------------------------------------------------------

class BenchUartLink:
    def __init__(self, box: str, port: str, baud: int, raw_log_path: str):
        self.box = box
        self.port = port
        self.baud = baud
        self.cfg = BOX_CONFIGS[box]
        self.parser = RawProtocolParser(box)
        self.ser: Optional[serial.Serial] = None
        self.log_fp = open(raw_log_path, "w", encoding="utf-8")
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._context: Dict[str, Any] = {
            "phase": "init",
            "can_id": None,
            "dlc": None,
            "fmt": None,
            "angle": None,
            "step_idx": None,
            "reverse": True,
        }
        self._rx_records: List[Dict[str, Any]] = []
        self.raw_rx_byte_count = 0
        self.valid_rx_packet_count = 0

    def set_context(self, **kwargs):
        with self._lock:
            self._context.update(kwargs)

    def clear_window(self):
        with self._lock:
            self._rx_records.clear()

    def snapshot_window(self) -> List[Dict[str, Any]]:
        with self._lock:
            return list(self._rx_records)

    def open_and_start(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
        self.ser.reset_input_buffer()
        self._running = True
        self._thread = threading.Thread(target=self._io_loop, daemon=True)
        self._thread.start()

    def _log_entry(self, entry: Dict[str, Any]):
        self.log_fp.write(json.dumps(entry) + "\n")
        self.log_fp.flush()

    def _tx(self, pkt: bytes, label: str):
        if not self.ser or not self.ser.is_open:
            return
        self.ser.write(pkt)
        self.ser.flush()
        with self._lock:
            ctx = dict(self._context)
        self._log_entry({
            "t": round(time.time(), 4),
            "dir": "TX",
            "label": label,
            "raw_hex": pkt.hex().upper(),
            **ctx,
        })

    def _io_loop(self):
        # Send init sequence
        for pkt in self.cfg["init_packets"]:
            self._tx(pkt, "init")
            time.sleep(0.05)
        last_ka = time.monotonic()

        while self._running:
            now = time.monotonic()
            if now - last_ka >= self.cfg["keepalive_interval"]:
                last_ka = now
                for pkt in self.cfg["keepalive_packets"]:
                    self._tx(pkt, "keepalive")

            try:
                chunk = self.ser.read(256)
            except Exception:
                chunk = b""

            if chunk:
                self.raw_rx_byte_count += len(chunk)
                ts = time.time()
                packets = self.parser.feed(chunk)
                with self._lock:
                    ctx = dict(self._context)
                for cmd, payload, raw in packets:
                    self.valid_rx_packet_count += 1
                    rec = {
                        "t": round(ts, 4),
                        "dir": "RX",
                        "cmd": f"0x{cmd:02X}",
                        "cmd_int": cmd,
                        "len": len(payload),
                        "payload_hex": payload.hex().upper(),
                        "raw_hex": raw.hex().upper(),
                        **ctx,
                    }
                    with self._lock:
                        self._rx_records.append(rec)
                    self._log_entry(rec)

    def close(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        if self.log_fp:
            self.log_fp.close()


# ---------------------------------------------------------------------------
# Analysis & Diffing Helpers
# ---------------------------------------------------------------------------

def _decode_changing_bytes(payloads_by_step: List[Optional[bytes]], diff_indices: List[int]) -> Dict[str, Any]:
    """Inspect changing byte slice as signed/unsigned 16-bit BE & LE if 2 contiguous bytes."""
    info: Dict[str, Any] = {"changing_byte_indices": diff_indices}
    if len(diff_indices) == 2 and diff_indices[1] == diff_indices[0] + 1:
        i0 = diff_indices[0]
        vals = {}
        for idx, label in enumerate(["0deg_start", "+180deg", "-180deg", "0deg_end"]):
            p = payloads_by_step[idx]
            if p and len(p) >= i0 + 2:
                b = p[i0 : i0 + 2]
                vals[label] = {
                    "hex": b.hex().upper(),
                    "be_i16": struct.unpack(">h", b)[0],
                    "be_u16": struct.unpack(">H", b)[0],
                    "le_i16": struct.unpack("<h", b)[0],
                    "le_u16": struct.unpack("<H", b)[0],
                }
        info["word16"] = vals
        # Infer polarity if +180deg and -180deg exist
        v_pos = vals.get("+180deg")
        v_neg = vals.get("-180deg")
        if v_pos and v_neg:
            if v_pos["be_i16"] < 0 and v_neg["be_i16"] > 0:
                info["inferred_polarity"] = "INVERTED (BE i16: CAN +180 -> UART neg, CAN -180 -> UART pos)"
            elif v_pos["be_i16"] > 0 and v_neg["be_i16"] < 0:
                info["inferred_polarity"] = "NATURAL (BE i16: CAN +180 -> UART pos, CAN -180 -> UART neg)"
            elif v_pos["le_i16"] < 0 and v_neg["le_i16"] > 0:
                info["inferred_polarity"] = "INVERTED (LE i16: CAN +180 -> UART neg, CAN -180 -> UART pos)"
            elif v_pos["le_i16"] > 0 and v_neg["le_i16"] < 0:
                info["inferred_polarity"] = "NATURAL (LE i16: CAN +180 -> UART pos, CAN -180 -> UART neg)"
            else:
                info["inferred_polarity"] = f"OFFSET/CUSTOM (+180=0x{v_pos['hex']}, -180=0x{v_neg['hex']})"
    return info


def analyze_sweep_window(
    records: List[Dict[str, Any]],
    step_start_times: List[float],
    baseline_cmds: Dict[str, List[str]],
    settle_sec: float = 0.12,
) -> List[Dict[str, Any]]:
    """
    Group RX frames by cmd across the 4 angle steps [0, +180, -180, 0].
    Return list of cmds whose settled payload changed across the sweep.
    """
    by_cmd_step: Dict[str, Dict[int, List[bytes]]] = defaultdict(lambda: defaultdict(list))
    for r in records:
        step_idx = r.get("step_idx")
        if step_idx is None:
            continue
        t_step = step_start_times[step_idx]
        payload = bytes.fromhex(r["payload_hex"])
        # Prefer frames after settle_sec; keep all as fallback
        if r["t"] >= t_step + settle_sec:
            by_cmd_step[r["cmd"]][step_idx].append(payload)
        elif not by_cmd_step[r["cmd"]][step_idx]:
            by_cmd_step[r["cmd"]][step_idx].append(payload)

    hits: List[Dict[str, Any]] = []
    for cmd, step_map in sorted(by_cmd_step.items()):
        # Take the last received payload in each step as the settled value
        settled: List[Optional[bytes]] = []
        for s in range(4):
            plist = step_map.get(s, [])
            settled.append(plist[-1] if plist else None)

        non_none = [p for p in settled if p is not None]
        if len(set(non_none)) <= 1:
            # Also check if a brand-new cmd appeared that wasn't in baseline at all
            if cmd not in baseline_cmds and non_none:
                hits.append({
                    "cmd": cmd,
                    "kind": "new_static_cmd",
                    "baseline_varying": False,
                    "steps_hex": [p.hex().upper() if p else None for p in settled],
                    "changing_byte_indices": [],
                })
            continue

        # Check byte-level diff across steps of equal length
        min_len = min(len(p) for p in non_none)
        diff_indices = [
            i for i in range(min_len)
            if len({p[i] for p in non_none}) > 1
        ]
        # Require +180 vs -180 difference (or any step change)
        p_pos = settled[1]
        p_neg = settled[2]
        varies_pos_neg = (p_pos is not None and p_neg is not None and p_pos != p_neg)
        baseline_varying = len(set(baseline_cmds.get(cmd, []))) > 1

        entry = {
            "cmd": cmd,
            "kind": "angle_tracking" if varies_pos_neg else "changing",
            "baseline_varying": baseline_varying,
            "steps_hex": [p.hex().upper() if p else None for p in settled],
            "packet_counts": [len(step_map.get(s, [])) for s in range(4)],
        }
        entry.update(_decode_changing_bytes(settled, diff_indices))
        hits.append(entry)
    return hits


def run_single_sweep(
    can_drv: BenchCanDriver,
    uart: BenchUartLink,
    can_id: int,
    dlc: int,
    fmt: str,
    step_sec: float,
    reverse_on: bool,
    phase: str,
) -> Tuple[List[Dict[str, Any]], List[float]]:
    can_drv.set_reverse(reverse_on)
    uart.clear_window()
    step_times: List[float] = []
    for idx, deg in enumerate(ANGLES):
        payload = encode_sas_payload(fmt, deg, dlc)
        uart.set_context(
            phase=phase,
            can_id=f"0x{can_id:03X}",
            dlc=dlc,
            fmt=fmt,
            angle=deg,
            step_idx=idx,
            reverse=reverse_on,
        )
        step_times.append(time.time())
        can_drv.set_sas(can_id, payload)
        time.sleep(step_sec)
    can_drv.set_sas(None, None)
    return uart.snapshot_window(), step_times


# ---------------------------------------------------------------------------
# Summary & 3-Box Comparison Formatting
# ---------------------------------------------------------------------------

def write_summary_md(summary: Dict[str, Any], md_path: str):
    lines = [
        f"# SAS Bench Sweep Summary — `{summary['box']}`",
        "",
        f"- **Timestamp:** `{summary['timestamp']}`",
        f"- **Interface / Port:** `{summary['interface']}` / `{summary['port']}` @ `{summary['baud']}` baud",
        f"- **UART RX stats:** `{summary['raw_rx_bytes']}` bytes, `{summary['valid_rx_packets']}` valid framed packets",
        f"- **Baseline (no SAS) RX cmds:** `{', '.join(sorted(summary['baseline_cmds'].keys())) or 'NONE'}`",
        "",
        "## Detected Hits (Changing UART Bytes)",
        "",
    ]
    hits = [r for r in summary["results"] if any(h["kind"] == "angle_tracking" and not h["baseline_varying"] for h in r["hits"])]
    if not hits:
        lines.append("_No angle-tracking UART hits detected on any candidate CAN ID._")
    else:
        lines.append("| CAN ID | DLC | Format | UART Cmd | Changing Bytes | `0°` | `+180°` | `-180°` | `0°` | Polarity | Reverse Gate |")
        lines.append("| :--- | :---: | :--- | :---: | :---: | :--- | :--- | :--- | :--- | :--- | :--- |")
        for r in hits:
            for h in r["hits"]:
                if h["kind"] != "angle_tracking" or h["baseline_varying"]:
                    continue
                st = h["steps_hex"]
                rev_gate = r.get("reverse_gate_verdict", "N/A")
                pol = h.get("inferred_polarity", "—")
                lines.append(
                    f"| `{r['can_id']}` | {r['dlc']} | `{r['fmt']}` | `{h['cmd']}` | `{h.get('changing_byte_indices')}` "
                    f"| `{st[0]}` | `{st[1]}` | `{st[2]}` | `{st[3]}` | {pol} | `{rev_gate}` |"
                )

    lines.extend(["", "## Full Candidate Matrix", ""])
    lines.append("| CAN ID | DLC | Format | Status | Notes |")
    lines.append("| :--- | :---: | :--- | :--- | :--- |")
    for r in summary["results"]:
        track = [h for h in r["hits"] if h["kind"] == "angle_tracking" and not h["baseline_varying"]]
        other = [h for h in r["hits"] if h not in track]
        if track:
            status = "**HIT**"
            notes = "; ".join(f"{h['cmd']} B{h.get('changing_byte_indices')} ({r.get('reverse_gate_verdict', '')})" for h in track)
        elif other:
            status = "noise/static"
            notes = "; ".join(f"{h['cmd']} ({h['kind']})" for h in other)
        else:
            status = "no change"
            notes = "—"
        lines.append(f"| `{r['can_id']}` | {r['dlc']} | `{r['fmt']}` | {status} | {notes} |")

    with open(md_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def print_compare_table(run_dirs: List[str]):
    print("\n# C-010 — 3-Box OEM Steering Angle (SAS) Comparison Table\n")
    print("| Box | Baud | Responding CAN ID(s) / DLC / Format | UART Cmd & Bytes | `0°` / `+180°` / `-180°` | Polarity | Reverse-Gate |")
    print("| :--- | :---: | :--- | :--- | :--- | :--- | :--- |")
    for d in run_dirs:
        jp = os.path.join(d, "summary.json") if os.path.isdir(d) else d
        with open(jp, "r", encoding="utf-8") as f:
            s = json.load(f)
        box = s["box"]
        baud = s["baud"]
        hits = []
        for r in s["results"]:
            for h in r["hits"]:
                if h["kind"] == "angle_tracking" and not h["baseline_varying"]:
                    hits.append((r, h))
        if not hits:
            print(f"| **{box}** | {baud} | _None_ | — | — | — | — |")
        else:
            for r, h in hits:
                st = h["steps_hex"]
                print(
                    f"| **{box}** | {baud} | `{r['can_id']}` DLC {r['dlc']} (`{r['fmt']}`) "
                    f"| `{h['cmd']}` B{h.get('changing_byte_indices')} "
                    f"| `{st[0]}` / `{st[1]}` / `{st[2]}` "
                    f"| {h.get('inferred_polarity', '—')} "
                    f"| `{r.get('reverse_gate_verdict', 'N/A')}` |"
                )


def main():
    parser = argparse.ArgumentParser(description="3-Box OEM Steering Angle (SAS) Bench Sweep (C-010)")
    parser.add_argument("--box", choices=["hiworld", "simplesoft", "raise"], help="Target OEM CAN box")
    parser.add_argument("--interface", default="can0", help="SocketCAN interface (default: can0)")
    parser.add_argument("--port", default="/dev/ttyRealCanbox", help="UART serial port (default: /dev/ttyRealCanbox)")
    parser.add_argument("--baud", type=int, default=None, help="Override UART baud rate")
    parser.add_argument("--step-sec", type=float, default=0.5, help="Seconds per angle step (4 steps = 2.0s default)")
    parser.add_argument("--baseline-sec", type=float, default=2.0, help="Initial baseline capture duration (s)")
    parser.add_argument("--no-preflight", action="store_true", help="Skip 250ms foreign BSI check")
    parser.add_argument("--out-dir", default=None, help="Output directory for logs and summary")
    parser.add_argument("--compare", nargs="+", help="Compare saved run dirs (summary.json) into a Markdown table")
    args = parser.parse_args()

    if args.compare:
        print_compare_table(args.compare)
        return

    if not args.box:
        parser.error("--box is required unless --compare is used")

    baud = args.baud or BOX_CONFIGS[args.box]["baud"]
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    out_dir = args.out_dir or os.path.join(repo_root, "runs", f"sas_sweep_{ts}_{args.box}")
    os.makedirs(out_dir, exist_ok=True)
    raw_log_path = os.path.join(out_dir, "raw_uart.jsonl")

    print(f"[SAS-SWEEP] Box={args.box} | CAN={args.interface} | UART={args.port}@{baud} | Step={args.step_sec}s (2s/cand)")
    print(f"[SAS-SWEEP] Logs -> {out_dir}")

    can_drv = BenchCanDriver(args.interface)
    uart = BenchUartLink(args.box, args.port, baud, raw_log_path)

    try:
        can_drv.open(check_foreign=not args.no_preflight)
        can_drv.set_reverse(True)
        can_drv.start()
        uart.open_and_start()

        # 1. Baseline phase (Ignition ON + Reverse ON, no SAS frame)
        print(f"[1/3] Baseline capture ({args.baseline_sec:.1f}s, Ignition ON + Reverse ON, no SAS)...")
        uart.set_context(phase="baseline", can_id=None, dlc=None, fmt=None, angle=None, step_idx=None, reverse=True)
        uart.clear_window()
        time.sleep(args.baseline_sec)
        base_recs = uart.snapshot_window()
        baseline_cmds: Dict[str, List[str]] = defaultdict(list)
        for r in base_recs:
            if r["payload_hex"] not in baseline_cmds[r["cmd"]]:
                baseline_cmds[r["cmd"]].append(r["payload_hex"])
        print(
            f"      RX={uart.raw_rx_byte_count} B ({uart.valid_rx_packet_count} pkts), "
            f"baseline cmds: {sorted(baseline_cmds.keys())}"
        )

        # 2. Sweep all candidates x formats
        total = len(CANDIDATES) * len(FORMATS)
        print(f"[2/3] Sweeping {total} (CAN_ID, DLC, format) combinations ({total * 4 * args.step_sec:.0f}s)...")
        results: List[Dict[str, Any]] = []
        hit_entries: List[Dict[str, Any]] = []
        idx = 0
        for can_id, dlc in CANDIDATES:
            for fmt in FORMATS:
                idx += 1
                recs, step_times = run_single_sweep(
                    can_drv, uart, can_id, dlc, fmt, args.step_sec, reverse_on=True, phase="sweep_rev_on"
                )
                hits = analyze_sweep_window(recs, step_times, baseline_cmds)
                track_hits = [h for h in hits if h["kind"] == "angle_tracking" and not h["baseline_varying"]]
                res_entry = {
                    "can_id": f"0x{can_id:03X}",
                    "can_id_int": can_id,
                    "dlc": dlc,
                    "fmt": fmt,
                    "rx_count": len(recs),
                    "hits": hits,
                }
                results.append(res_entry)
                if track_hits:
                    hit_entries.append(res_entry)
                    for h in track_hits:
                        print(
                            f"  [{idx:02d}/{total}] HIT! 0x{can_id:03X} DLC={dlc} {fmt:13s} -> "
                            f"UART {h['cmd']} B{h.get('changing_byte_indices')} "
                            f"steps={h['steps_hex']} | {h.get('inferred_polarity', '')}"
                        )
                else:
                    print(f"  [{idx:02d}/{total}] ---  0x{can_id:03X} DLC={dlc} {fmt:13s} (rx={len(recs)})")

        # 3. Reverse-gate check on every HIT
        if hit_entries:
            print(f"[3/3] Reverse-gate check on {len(hit_entries)} hit(s) (Reverse OFF: 0x0F6 B7=0x20, 0x036 B1=0x00)...")
            can_drv.set_reverse(False)
            time.sleep(0.5)
            for entry in hit_entries:
                recs_off, step_times_off = run_single_sweep(
                    can_drv, uart, entry["can_id_int"], entry["dlc"], entry["fmt"],
                    args.step_sec, reverse_on=False, phase="rev_gate_check"
                )
                hits_off = analyze_sweep_window(recs_off, step_times_off, baseline_cmds)
                track_off = [h for h in hits_off if h["kind"] == "angle_tracking" and not h["baseline_varying"]]
                entry["reverse_off_hits"] = hits_off
                if track_off:
                    entry["reverse_gate_verdict"] = "NO_REV_GATE (updates with Reverse OFF)"
                else:
                    entry["reverse_gate_verdict"] = "REV_GATED (suppressed when Reverse OFF)"
                print(
                    f"  [REV-OFF] {entry['can_id']} DLC={entry['dlc']} {entry['fmt']}: "
                    f"{entry['reverse_gate_verdict']}"
                )
            can_drv.set_reverse(True)
        else:
            print("[3/3] No hits to reverse-gate check.")

        summary = {
            "box": args.box,
            "timestamp": ts,
            "interface": args.interface,
            "port": args.port,
            "baud": baud,
            "step_sec": args.step_sec,
            "raw_rx_bytes": uart.raw_rx_byte_count,
            "valid_rx_packets": uart.valid_rx_packet_count,
            "baseline_cmds": dict(baseline_cmds),
            "results": results,
        }
        summary_json = os.path.join(out_dir, "summary.json")
        summary_md = os.path.join(out_dir, "summary.md")
        with open(summary_json, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)
        write_summary_md(summary, summary_md)
        print(f"\n[DONE] Saved:\n  - {raw_log_path}\n  - {summary_json}\n  - {summary_md}")

    finally:
        can_drv.close()
        uart.close()


if __name__ == "__main__":
    main()
