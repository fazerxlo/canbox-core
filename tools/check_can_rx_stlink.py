#!/usr/bin/env python3
"""
Verify that OpenCanbox (NUC131 connected via ST-Link / OpenOCD) receives
CAN frames transmitted by the USB CANShield (SocketCAN `can0`).

Non-destructive: attaches to OpenOCD TCL port 6666 without resetting or
flashing the MCU, snapshots CAN0 registers and `s_can_rx_rb` in SRAM,
injects test frames over `can0`, and verifies both counter increments
and exact payload match inside the MCU's CAN RX ring buffer.
"""
import argparse
import os
import socket
import struct
import subprocess
import sys
import time

DEFAULT_ELF = ".pio/build/raise_nuc131/program"
NM_BIN = os.path.expanduser(
    "~/.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm"
)

# NUC131 MMIO addresses
CAN0_CON = 0x40180000
CAN0_STATUS = 0x40180004
CAN0_ERR = 0x40180008
CAN0_BTIME = 0x4018000C
CAN0_TEST = 0x40180014
PWRCON = 0x50000200
GPIOC_DOUT = 0x50004088
GPIOD_PIN = 0x500040D0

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


class OpenOcdClient:
    def __init__(self, host="127.0.0.1", port=6666):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(3.0)
        self.sock.connect((host, port))

    def cmd(self, command: str) -> str:
        self.sock.sendall((command + "\x1a").encode("utf-8"))
        buf = bytearray()
        while b"\x1a" not in buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                break
            buf += chunk
        return buf.decode("utf-8", errors="ignore").rstrip("\x1a").strip()

    def mdw(self, addr: int, count: int = 1) -> list:
        out = self.cmd(f"mdw 0x{addr:08X} {count}")
        vals = []
        for line in out.splitlines():
            if ":" in line:
                for tok in line.split(":", 1)[1].strip().split():
                    vals.append(int(tok, 16))
        return vals[:count]

    def mdw1(self, addr: int) -> int:
        vals = self.mdw(addr, 1)
        return vals[0] if vals else 0

    def mdb1(self, addr: int) -> int:
        out = self.cmd(f"mdb 0x{addr:08X} 1")
        for line in out.splitlines():
            if ":" in line:
                return int(line.split(":", 1)[1].strip().split()[0], 16)
        return 0

    def read_bytes(self, addr: int, length: int) -> bytes:
        words = (length + 3) // 4
        vals = self.mdw(addr, words)
        raw = b"".join(struct.pack("<I", v) for v in vals)
        return raw[:length]

    def close(self):
        self.sock.close()


def ensure_openocd_running():
    res = subprocess.run(["pgrep", "-x", "openocd"], capture_output=True)
    if res.returncode != 0:
        subprocess.Popen(
            ["openocd", "-f", "openocd_nuc131.cfg", "-d0"],
            stdout=open("/tmp/openocd.log", "w"),
            stderr=subprocess.STDOUT,
        )
        time.sleep(0.6)


def check_can_interface(iface: str) -> bool:
    res = subprocess.run(
        ["ip", "-o", "link", "show", iface],
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        print(f"[FAIL] CAN interface '{iface}' not found. Run `./tools/slcan.sh` first.")
        return False
    if "UP" not in res.stdout:
        print(f"[FAIL] CAN interface '{iface}' is DOWN. Run `./tools/slcan.sh` first.")
        return False
    return True


def resolve_symbols(elf_path: str) -> dict:
    syms = {}
    nm = NM_BIN if os.path.exists(NM_BIN) else "arm-none-eabi-nm"
    if not os.path.exists(elf_path):
        raise FileNotFoundError(f"ELF not found: {elf_path}")
    out = subprocess.check_output([nm, "-n", elf_path], text=True)
    wanted = {
        "s_can_rx_rb",
        "s_valid_can_rx_count",
        "s_can_silent",
        "s_can_bus_sleeping",
        "s_can_inactivity_ticks",
        "s_ticks_ms",
    }
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[2] in wanted:
            syms[parts[2]] = int(parts[0], 16)
    return syms


def read_snapshot(ocd: OpenOcdClient, syms: dict) -> dict:
    rb_addr = syms["s_can_rx_rb"]
    rb_words = ocd.mdw(rb_addr, 6)
    can_con = ocd.mdw1(CAN0_CON)
    can_sts = ocd.mdw1(CAN0_STATUS)
    can_err = ocd.mdw1(CAN0_ERR)
    can_btime = ocd.mdw1(CAN0_BTIME)
    can_test = ocd.mdw1(CAN0_TEST)
    pc_dout = ocd.mdw1(GPIOC_DOUT)
    pd_pin = ocd.mdw1(GPIOD_PIN)
    pwrcon = ocd.mdw1(PWRCON)

    return {
        "rb_buf": rb_words[0],
        "rb_item_size": rb_words[1],
        "rb_capacity": rb_words[2],
        "rb_mask": rb_words[3],
        "rb_head": rb_words[4],
        "rb_tail": rb_words[5],
        "valid_rx": ocd.mdw1(syms["s_valid_can_rx_count"]) if "s_valid_can_rx_count" in syms else -1,
        "sw_silent": ocd.mdb1(syms["s_can_silent"]) if "s_can_silent" in syms else -1,
        "sleep": ocd.mdb1(syms["s_can_bus_sleeping"]) if "s_can_bus_sleeping" in syms else -1,
        "ticks": ocd.mdw1(syms["s_ticks_ms"]) if "s_ticks_ms" in syms else 0,
        "can_con": can_con,
        "can_sts": can_sts,
        "lec": can_sts & 0x07,
        "rxok": (can_sts >> 4) & 1,
        "epass": (can_sts >> 5) & 1,
        "ewarn": (can_sts >> 6) & 1,
        "boff": (can_sts >> 7) & 1,
        "tec": can_err & 0xFF,
        "rec": (can_err >> 8) & 0x7F,
        "btime": can_btime,
        "hw_silent": (can_test >> 3) & 1,
        "can_stb": (pc_dout >> 3) & 1,
        "can_rx_pin": (pd_pin >> 6) & 1,
        "pwr_down_en": (pwrcon >> 7) & 1,
    }


def read_ring_frames(ocd: OpenOcdClient, snap: dict, start_head: int, end_head: int) -> list:
    frames = []
    count = (end_head - start_head) & 0xFFFFFFFF
    if count == 0 or snap["rb_capacity"] == 0 or snap["rb_item_size"] < 16:
        return frames
    count = min(count, snap["rb_capacity"])
    first_idx = (end_head - count) & 0xFFFFFFFF
    for i in range(count):
        slot = (first_idx + i) & snap["rb_mask"]
        addr = snap["rb_buf"] + slot * snap["rb_item_size"]
        raw = ocd.read_bytes(addr, snap["rb_item_size"])
        can_id, dlc = struct.unpack_from("<IB", raw, 0)
        data = raw[5 : 5 + min(dlc, 8)]
        ts_ms = struct.unpack_from("<I", raw, 16)[0] if len(raw) >= 20 else 0
        frames.append((can_id, dlc, data, ts_ms))
    return frames


def send_can_frames(iface: str, can_id: int, data: bytes, count: int, interval_s: float):
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        sock.bind((iface,))
        padded = data.ljust(8, b"\x00")
        pkt = struct.pack("<IB3x8s", can_id, len(data), padded)
        for i in range(count):
            sock.send(pkt)
            if i + 1 < count:
                time.sleep(interval_s)
    finally:
        sock.close()


def fmt_snap(label: str, s: dict) -> str:
    lec_str = LEC_NAMES.get(s["lec"], str(s["lec"]))
    return (
        f"[{label}] rb_head={s['rb_head']} valid_rx={s['valid_rx']} "
        f"sleep={s['sleep']} CAN_STB={s['can_stb']} PWR_DN={s['pwr_down_en']} "
        f"SILENT(hw/sw)={s['hw_silent']}/{s['sw_silent']} "
        f"CAN0(CON=0x{s['can_con']:02X} STS=0x{s['can_sts']:02X} LEC={lec_str} "
        f"RXOK={s['rxok']} TEC={s['tec']} REC={s['rec']} BOFF={s['boff']} BTIME=0x{s['btime']:04X})"
    )


def main():
    parser = argparse.ArgumentParser(
        description="Verify NUC131 (ST-Link) receives CAN frames sent via USB CANShield (can0)"
    )
    parser.add_argument("--iface", default="can0", help="SocketCAN interface (default: can0)")
    parser.add_argument("--elf", default=DEFAULT_ELF, help="Path to firmware ELF")
    parser.add_argument("--id", default="0x220", help="Test CAN ID in hex (default: 0x220)")
    parser.add_argument("--data", default="0000000000000000", help="Test payload hex (default: 8x00)")
    parser.add_argument("--count", type=int, default=6, help="Number of frames to send (default: 6)")
    parser.add_argument("--interval", type=float, default=0.08, help="Interval in seconds (default: 0.08)")
    args = parser.parse_args()

    can_id = int(args.id, 16)
    data = bytes.fromhex(args.data)
    if len(data) > 8:
        print("[FAIL] Payload must be <= 8 bytes")
        sys.exit(2)

    if not check_can_interface(args.iface):
        sys.exit(1)

    ensure_openocd_running()
    syms = resolve_symbols(args.elf)
    if "s_can_rx_rb" not in syms:
        print(f"[FAIL] Symbol 's_can_rx_rb' not found in {args.elf}")
        sys.exit(1)

    ocd = OpenOcdClient()
    try:
        before = read_snapshot(ocd, syms)
        print(fmt_snap("BEFORE", before))

        print(
            f"[SEND]   {args.iface} -> {args.count}x 0x{can_id:03X}#{data.hex().upper()} "
            f"(every {int(args.interval * 1000)} ms)"
        )
        send_can_frames(args.iface, can_id, data, args.count, args.interval)
        time.sleep(0.15)

        after = read_snapshot(ocd, syms)
        print(fmt_snap("AFTER ", after))

        delta_rb = (after["rb_head"] - before["rb_head"]) & 0xFFFFFFFF
        delta_valid = (
            (after["valid_rx"] - before["valid_rx"])
            if before["valid_rx"] >= 0 and after["valid_rx"] >= 0
            else -1
        )
        frames = read_ring_frames(ocd, after, before["rb_head"], after["rb_head"])
        matched = [f for f in frames if f[0] == can_id and f[1] == len(data) and f[2] == data]

        if frames:
            print(f"[RX_RB]  Captured {len(frames)} frame(s) in NUC131 s_can_rx_rb:")
            for fid, fdlc, fdata, fts in frames[-6:]:
                mark = "MATCH" if (fid == can_id and fdlc == len(data) and fdata == data) else "other"
                print(f"         0x{fid:03X} [{fdlc}] {fdata.hex().upper():16s} @ {fts} ms ({mark})")

        if delta_rb > 0 and len(matched) > 0:
            print(
                f"[PASS]   NUC131 received {len(matched)}/{args.count} matching frame(s) from {args.iface} "
                f"(delta_rb_head=+{delta_rb}, delta_valid_rx=+{delta_valid}, TEC={after['tec']}, REC={after['rec']})."
            )
            sys.exit(0)

        print(
            f"[FAIL]   NUC131 did NOT receive matching frames from {args.iface} "
            f"(delta_rb_head=+{delta_rb}, matched={len(matched)}/{args.count})."
        )
        if after["can_stb"] == 1:
            print("         Hint: CAN_STB (PC.3) is still HIGH (transceiver in standby / MCU still asleep).")
        if after["btime"] != 0x2B97:
            print(f"         Hint: CAN0_BTIME=0x{after['btime']:04X} (expected 0x2B97 for 125 kbps).")
        if after["tec"] > 0 or after["rec"] > 0:
            print(f"         Hint: CAN error counters non-zero (TEC={after['tec']}, REC={after['rec']}, LEC={LEC_NAMES.get(after['lec'])}).")
        else:
            print("         Hint: Check CAN_H/CAN_L wiring, 120-ohm termination, common GND, and CANShield 125 kbps (`-s4`).")
        sys.exit(1)
    finally:
        ocd.close()


if __name__ == "__main__":
    main()
