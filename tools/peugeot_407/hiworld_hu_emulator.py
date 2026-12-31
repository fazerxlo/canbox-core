#!/usr/bin/env python3
"""
Unified Hiworld Protocol Head Unit Serial Injector (tools/peugeot_407/hiworld_hu_emulator.py)

Emulates Hiworld CAN box UART frames (38,400 8N1, 0x5A 0xA5 framing) directly into an
Android Head Unit over a USB-UART adapter for bench UI verification without a CAN bus:
  - radar : Reverse gear + Steering Angle (0x11) + Parking Radar zones (0x41) + optional ADB trigger
  - doors : Door / Trunk contact bitmasks (0x12, 10-byte PSA & 3-byte variants)
  - tpms  : 4-wheel numeric pressures in 0.1 Bar (0x66) + discrete alarm flags (0x18) + 0xF0 query listener

Examples:
  ./tools/peugeot_407/hiworld_hu_emulator.py radar --port /dev/ttyUSB1 --radar-level 3 --adb-trigger
  ./tools/peugeot_407/hiworld_hu_emulator.py doors --port /dev/ttyUSB1 --doors fl_rl
  ./tools/peugeot_407/hiworld_hu_emulator.py tpms --port /dev/ttyUSB1 --fl 2.4 --fr 2.4 --rl 1.2 --rr 2.2
"""

import argparse
import signal
import subprocess
import sys
import threading
import time

try:
    import serial
except ImportError:
    serial = None

HIWORLD_SOF = bytes([0x5A, 0xA5])

CMD_CAR_BASE_INFO = 0x11
CMD_DOOR_WINDOW = 0x12
CMD_TPMS_DISCRETE = 0x18
CMD_CAR_RADAR_STATE = 0x41
CMD_TPMS_NUMERIC = 0x66
CMD_FEATURE_ENABLE1 = 0x71
CMD_FEATURE_ENABLE2 = 0x72
CMD_VERSION_REPORT = 0xF0
CMD_HEARTBEAT = 0xFF


def calc_hiworld_cs(length: int, cmd: int, payload: bytes) -> int:
    return ((length + cmd + sum(payload)) - 1) & 0xFF


def build_hiworld_packet(cmd: int, payload) -> bytes:
    p_bytes = bytes(payload)
    length = len(p_bytes)
    cs = calc_hiworld_cs(length, cmd, p_bytes)
    return HIWORLD_SOF + bytes([length, cmd]) + p_bytes + bytes([cs])


def open_serial_or_die(port: str, baud: int):
    if serial is None:
        print("[ERROR] 'pyserial' is required. Install with: pip install pyserial", file=sys.stderr)
        sys.exit(1)
    try:
        return serial.Serial(port=port, baudrate=baud, timeout=0.1)
    except Exception as exc:
        print(f"[ERROR] Failed to open {port} @ {baud}: {exc}", file=sys.stderr)
        sys.exit(1)


def send_handshake(ser, fw_version: str = "HW_PSA_V2.04.01"):
    pkts = [
        ("Version Report (0xF0)", build_hiworld_packet(CMD_VERSION_REPORT, fw_version.encode("ascii"))),
        ("Feature Enable 1 (0x71)", build_hiworld_packet(CMD_FEATURE_ENABLE1, [0xFF, 0xFF])),
        ("Feature Enable 2 (0x72)", build_hiworld_packet(CMD_FEATURE_ENABLE2, [0xFB, 0xFF])),
    ]
    for label, pkt in pkts:
        ser.write(pkt)
        ser.flush()
        print(f"  -> Sent {label:25s}: {pkt.hex(' ')}")
        time.sleep(0.05)


def send_adb_broadcast(action: str):
    try:
        subprocess.run(
            ["adb", "shell", "am", "broadcast", "-a", action],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
    except Exception:
        pass


def run_radar(args):
    ser = open_serial_or_die(args.port, args.baud)
    if not args.no_handshake:
        send_handshake(ser, args.fw_version)

    pkt_hb = build_hiworld_packet(CMD_HEARTBEAT, [0x01])
    # B0=0x03 (ACC+IGN), B2=0x01 (Reverse active), B6..7=0x0000 (0 deg steering)
    pkt_base = build_hiworld_packet(CMD_CAR_BASE_INFO, [0x03, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00])
    pkt_radar = build_hiworld_packet(
        CMD_CAR_RADAR_STATE,
        [0xFF, 0xFF, 0xFF, args.radar_level, 0xFF, 0xFF, 0xFF, 0xFF],
    )

    if args.adb_trigger:
        print("[INFO] Broadcasting com.qf.action.BACKCAR_START over ADB...")
        send_adb_broadcast("com.qf.action.BACKCAR_START")

    running = True

    def stop(_sig, _frm):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    interval = 1.0 / max(0.5, args.rate)
    cycle = 0
    try:
        while running:
            cycle += 1
            ser.write(pkt_radar)
            ser.write(pkt_base)
            if cycle % 5 == 0:
                ser.write(pkt_hb)
            ser.flush()
            if ser.in_waiting > 0:
                rx = ser.read(ser.in_waiting)
                print(f"\n[HU RX] {rx.hex(' ')}")
            print(f"\r[TX #{cycle:05d}] Radar RR=Zone {args.radar_level} | {pkt_radar.hex(' ')}", end="", flush=True)
            time.sleep(interval)
    finally:
        print()
        if args.adb_trigger:
            send_adb_broadcast("com.qf.action.BACKCAR_STOP")
        ser.close()


def run_doors(args):
    ser = open_serial_or_die(args.port, args.baud)
    if not args.no_handshake:
        send_handshake(ser, args.fw_version)

    door_masks = {
        "fl_rl": 0x80 | 0x20,
        "fl": 0x80,
        "fr": 0x40,
        "rl": 0x20,
        "rr": 0x10,
        "trunk": 0x08,
        "all_open": 0xF8,
        "all_closed": 0x00,
    }
    mask = door_masks[args.doors]
    pkt_10b = build_hiworld_packet(CMD_DOOR_WINDOW, [0x00, 0x04, mask | 0x04, 0, 0, 0, 0, 0, 0, 0x03])
    pkt_3b = build_hiworld_packet(CMD_DOOR_WINDOW, [0x00, 0x00, mask])
    pkt_hb = build_hiworld_packet(CMD_HEARTBEAT, [0x01])

    pkt = pkt_3b if args.mode == "3byte" else pkt_10b
    print(f"[*] Streaming Doors ({args.doors}, {args.mode}): {pkt.hex(' ')}")

    running = True

    def stop(_sig, _frm):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    interval = 1.0 / max(0.5, args.rate)
    cycle = 0
    try:
        while running:
            cycle += 1
            ser.write(pkt)
            if args.mode == "both":
                ser.write(pkt_3b)
            if cycle % max(1, int(args.rate)) == 0:
                ser.write(pkt_hb)
            ser.flush()
            if ser.in_waiting > 0:
                print(f"[HU RX] {ser.read(ser.in_waiting).hex(' ')}")
            time.sleep(interval)
    finally:
        ser.close()


def run_tpms(args):
    version_pkt = build_hiworld_packet(CMD_VERSION_REPORT, args.fw_version.encode("ascii"))
    base_pkt = build_hiworld_packet(CMD_CAR_BASE_INFO, [0x01, 0, 0, 0, 0, 0, 0, 0])

    pressures = [args.fl, args.fr, args.rl, args.rr]
    raw_01bar = [max(0, min(255, int(round(p * 10)))) for p in pressures]
    alarms = [2 if p <= 0.5 else (1 if p < 1.8 else 0) for p in pressures]

    pkt_num = build_hiworld_packet(CMD_TPMS_NUMERIC, [0x01, *raw_01bar, 0x00])
    pkt_alm = build_hiworld_packet(CMD_TPMS_DISCRETE, alarms)

    print(f"Pressures (Bar): FL={args.fl:.1f} FR={args.fr:.1f} RL={args.rl:.1f} RR={args.rr:.1f}")
    print(f"  0x66 Numeric : {pkt_num.hex(' ').upper()}")
    print(f"  0x18 Alarms  : {pkt_alm.hex(' ').upper()}")

    if not args.port:
        print("Pass --port <DEV> to transmit live over serial.")
        return

    ser = open_serial_or_die(args.port, args.baud)
    if not args.no_handshake:
        send_handshake(ser, args.fw_version)

    def rx_worker():
        rx_buf = bytearray()
        while ser.is_open:
            try:
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                rx_buf.extend(chunk)
                while len(rx_buf) >= 4:
                    if rx_buf[0] != 0x5A or rx_buf[1] != 0xA5:
                        rx_buf.pop(0)
                        continue
                    plen = rx_buf[2]
                    tlen = plen + 5
                    if len(rx_buf) < tlen:
                        break
                    cmd = rx_buf[3]
                    payload = rx_buf[4 : 4 + plen]
                    if rx_buf[tlen - 1] == calc_hiworld_cs(plen, cmd, payload):
                        print(f"<- [HU RX] Cmd 0x{cmd:02X}: {rx_buf[:tlen].hex(' ').upper()}")
                        if cmd in (CMD_VERSION_REPORT, 0x7F):
                            ser.write(version_pkt)
                    del rx_buf[:tlen]
            except Exception:
                break

    threading.Thread(target=rx_worker, daemon=True).start()

    try:
        count = 0
        while True:
            ser.write(base_pkt)
            if count % 2 == 0:
                ser.write(pkt_num)
                ser.write(pkt_alm)
            ser.flush()
            count += 1
            time.sleep(0.25)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()


def main():
    parser = argparse.ArgumentParser(
        description="Unified Hiworld UART Emulator for Android Head Unit Verification (Radar, Doors, TPMS)."
    )
    sub = parser.add_subparsers(dest="subcmd", required=True)

    def add_common(p, default_port="/dev/ttyUSB1", default_rate=5.0):
        p.add_argument("-p", "--port", default=default_port, help=f"Serial port (default: {default_port})")
        p.add_argument("-b", "--baud", type=int, default=38400, help="UART baud rate (default: 38400)")
        p.add_argument("-r", "--rate", type=float, default=default_rate, help="TX frequency in Hz")
        p.add_argument("--fw-version", default="HW_PSA_V2.04.01", help="Reported 0xF0 version string")
        p.add_argument("--no-handshake", action="store_true", help="Skip initial 0xF0/0x71/0x72 burst")

    p_radar = sub.add_parser("radar", help="Emulate reverse gear + SAS (0x11) + parking radar obstacle (0x41)")
    add_common(p_radar, default_rate=10.0)
    p_radar.add_argument("-l", "--radar-level", type=int, default=3, choices=range(0, 7), help="RR proximity zone 0..6")
    p_radar.add_argument("--adb-trigger", action="store_true", help="Broadcast com.qf.action.BACKCAR_START/STOP via ADB")
    p_radar.set_defaults(func=run_radar)

    p_doors = sub.add_parser("doors", help="Emulate door/trunk open status packets (Cmd 0x12)")
    add_common(p_doors, default_rate=5.0)
    p_doors.add_argument(
        "--doors",
        default="fl_rl",
        choices=["fl_rl", "fl", "fr", "rl", "rr", "trunk", "all_open", "all_closed"],
        help="Door bitmask preset",
    )
    p_doors.add_argument("--mode", default="10byte_real", choices=["10byte_real", "3byte", "both"], help="0x12 frame variant")
    p_doors.set_defaults(func=run_doors)

    p_tpms = sub.add_parser("tpms", help="Emulate 4-wheel TPMS pressures (0x66) & discrete alarms (0x18)")
    add_common(p_tpms, default_port=None, default_rate=4.0)
    p_tpms.add_argument("--fl", type=float, default=2.2, help="Front-Left Bar (default: 2.2)")
    p_tpms.add_argument("--fr", type=float, default=2.3, help="Front-Right Bar (default: 2.3)")
    p_tpms.add_argument("--rl", type=float, default=1.2, help="Rear-Left Bar (default: 1.2 -> LOW)")
    p_tpms.add_argument("--rr", type=float, default=2.1, help="Rear-Right Bar (default: 2.1)")
    p_tpms.set_defaults(func=run_tpms)

    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
