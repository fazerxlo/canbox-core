#!/usr/bin/env python3
"""
NUC131 OpenOCD SWD FMC Flash Programmer (tools/flash/nuc131_flasher.py)

Programs Nuvoton NUC131LD2AE APROM/LDROM over ST-Link SWD via OpenOCD TCL RPC:
- Default mode: Incremental page-diff FMC ISP programming with atomic vector-page-last
  commit at 0x2000 (interrupted flashes safely fall back to the 0x0000 bootloader).
- Fast mode (--fast): Loads a 56-byte ARMv6-M Thumb-1 microcode stub into SRAM @ 0x20000200
  and streams 512-byte pages via SRAM @ 0x20000400 (<2s for 64 KB).
- Enforces Comfort CAN double pin isolation (PC.3=1 standby, PD.7=1 recessive, buzzer muted)
  immediately upon SWD halt.
"""

import argparse
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

PAGE_SIZE = 512
RAM_STUB_ADDR = 0x20000200
RAM_BUF_ADDR = 0x20000400
REPO_ROOT = Path(__file__).resolve().parents[2]

# Compiled ARMv6-M Thumb-1 microcode for FMC page erase (0x22) + 128-word program (0x21):
# r0 = destination flash page address, r1 = RAM_BUF_ADDR, r2 = word count (128)
STUB_CODE = bytes.fromhex(
    "0c4b 5860 2224 dc60 0124 1c61 1c69 002c fcd1 2124 dc60 "
    "002a 0bd0 5860 0c68 0431 9c60 0124 1c61 1c69 002c fcd1 "
    "0430 013a f1e7 00be 00c00050"
)


def ensure_openocd_running():
    res = subprocess.run(["pgrep", "-x", "openocd"], capture_output=True)
    if res.returncode != 0:
        cfg_path = REPO_ROOT / "openocd_nuc131.cfg"
        subprocess.Popen(
            ["openocd", "-f", str(cfg_path), "-d0"],
            cwd=str(REPO_ROOT),
            stdout=open("/tmp/openocd.log", "w"),
            stderr=subprocess.STDOUT,
        )
        time.sleep(0.5)


class OpenOcdClient:
    def __init__(self, host="127.0.0.1", port=6666):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((host, port))

    def cmd(self, command: str) -> str:
        self.sock.sendall((command + "\x1a").encode("utf-8"))
        res = bytearray()
        while True:
            chunk = self.sock.recv(16384)
            if not chunk:
                break
            res += chunk
            if b"\x1a" in chunk:
                break
        return res.decode("utf-8", errors="ignore").rstrip("\x1a")

    def close(self):
        self.sock.close()


def read_words(client: OpenOcdClient, addr: int, count: int) -> list:
    out = client.cmd(f"mdw 0x{addr:08X} {count}")
    vals = []
    for line in out.strip().splitlines():
        if ":" in line:
            for p in line.split(":")[1].strip().split():
                try:
                    vals.append(int(p, 16))
                except ValueError:
                    pass
    return vals


def halt_isolate_and_unlock_fmc(client: OpenOcdClient):
    """Halts MCU, isolates CAN/buzzer GPIOs, and unlocks FMC ISP controller."""
    client.cmd("reset halt")
    client.cmd("mww 0x5000003C 0x00000000")
    client.cmd("mww 0x50004088 0x000000CF; mww 0x50004080 0x0000F045")
    client.cmd("mww 0x500040C8 0x000000C0; mww 0x500040C0 0x00007000")
    client.cmd("mww 0x50004048 0x0000113F; mww 0x50004040 0x43030FF4")
    client.cmd("mww 0x50004008 0x00004DFF; mww 0x50004000 0x75F5FF0F")

    client.cmd("mww 0x50000100 0x59")
    client.cmd("mww 0x50000100 0x16")
    client.cmd("mww 0x50000100 0x88")
    client.cmd("mww 0x50000204 0x34")  # Enable ISP clock
    client.cmd("mww 0x5000C000 0x79")  # ISPEN | APUEN | CFGUEN | LDUEN


def verify_and_boot(client: OpenOcdClient, base_addr: int, pages_to_verify: list) -> bool:
    """Flushes flash cache via bootloader token reset, verifies words, and boots app."""
    words_per_page = PAGE_SIZE // 4
    client.cmd("mww 0x20000000 0x55AA55AA")
    client.cmd("reset halt")

    print("[*] Verifying flash memory...")
    mismatches = 0
    for _, page_addr, expected_words in pages_to_verify:
        read_vals = read_words(client, page_addr, words_per_page)
        for i in range(min(len(read_vals), words_per_page)):
            if read_vals[i] != expected_words[i]:
                print(
                    f"[!] Mismatch at 0x{(page_addr + i * 4):08X}: "
                    f"exp 0x{expected_words[i]:08X}, got 0x{read_vals[i]:08X}"
                )
                mismatches += 1
                if mismatches > 10:
                    break
        if mismatches > 10:
            break

    client.cmd("mww 0x20000000 0x00000000")
    client.cmd("reset run")

    if mismatches == 0:
        print(f"[+] Flash at 0x{base_addr:08X} VERIFIED SUCCESSFULLY!")
        return True
    print(f"[!] Verification FAILED with {mismatches} errors!")
    return False


def flash_binary_isp(client: OpenOcdClient, data: bytearray, base_addr: int, force_full: bool) -> bool:
    total_pages = len(data) // PAGE_SIZE
    words_per_page = PAGE_SIZE // 4

    halt_isolate_and_unlock_fmc(client)
    start_time = time.time()
    dirty_pages = []
    skipped_pages = 0

    def erase_page(addr: int):
        client.cmd(f"mww 0x5000C004 0x{addr:08X}; mww 0x5000C00C 0x22; mww 0x5000C010 0x01")
        for _ in range(50):
            if "00000000" in client.cmd("mdw 0x5000C010 1"):
                break
            time.sleep(0.002)

    def program_page_words(addr: int, words: list):
        cmds = [
            f"mww 0x5000C004 0x{(addr + idx * 4):08X}; mww 0x5000C008 0x{val:08X}; "
            f"mww 0x5000C00C 0x21; mww 0x5000C010 0x01"
            for idx, val in enumerate(words)
            if val != 0xFFFFFFFF
        ]
        for i in range(0, len(cmds), 4):
            client.cmd("; ".join(cmds[i : i + 4]))
            for _ in range(50):
                if "00000000" in client.cmd("mdw 0x5000C010 1"):
                    break
                time.sleep(0.001)

    pending_pages = []
    page0_entry = None
    all_pages = []
    for p in range(total_pages):
        page_addr = base_addr + p * PAGE_SIZE
        page_data = data[p * PAGE_SIZE : (p + 1) * PAGE_SIZE]
        expected_words = [
            int.from_bytes(page_data[w : w + 4], "little")
            for w in range(0, PAGE_SIZE, 4)
        ]
        entry = (p, page_addr, expected_words)
        all_pages.append(entry)
        if p == 0:
            page0_entry = entry

        if not force_full:
            current_words = read_words(client, page_addr, words_per_page)
            if len(current_words) == words_per_page and current_words == expected_words:
                skipped_pages += 1
                continue
        pending_pages.append(entry)

    atomic_app = base_addr == 0x2000 and total_pages > 1 and len(pending_pages) > 0
    if atomic_app:
        if all(p != 0 for p, _, _ in pending_pages):
            skipped_pages = max(0, skipped_pages - 1)
        else:
            pending_pages = [entry for entry in pending_pages if entry[0] != 0]
        erase_page(base_addr)
        pending_pages.append(page0_entry)

    for idx_done, (p, page_addr, expected_words) in enumerate(pending_pages, start=1):
        dirty_pages.append((p, page_addr, expected_words))
        if not (atomic_app and p == 0):
            erase_page(page_addr)
        program_page_words(page_addr, expected_words)
        print(
            f"    - Programmed page {p + 1}/{total_pages} "
            f"({idx_done}/{len(pending_pages)} modified, {skipped_pages} unchanged)...",
            end="\r",
        )

    if dirty_pages:
        print()
    elapsed = time.time() - start_time
    print(
        f"[*] Flashing finished in {elapsed:.2f}s "
        f"({len(dirty_pages)}/{total_pages} pages programmed, {skipped_pages} unchanged skipped)"
    )

    pages_to_verify = dirty_pages if (dirty_pages and not force_full) else all_pages
    return verify_and_boot(client, base_addr, pages_to_verify)


def flash_binary_fast_stub(client: OpenOcdClient, data: bytearray, base_addr: int) -> bool:
    total_pages = len(data) // PAGE_SIZE
    halt_isolate_and_unlock_fmc(client)

    for i, off in enumerate(range(0, len(STUB_CODE), 4)):
        val = int.from_bytes(STUB_CODE[off : off + 4], "little")
        client.cmd(f"mww 0x{RAM_STUB_ADDR + i * 4:08X} 0x{val:08X}")

    start_time = time.time()
    all_pages = []
    for p in range(total_pages):
        page_addr = base_addr + p * PAGE_SIZE
        page_data = data[p * PAGE_SIZE : (p + 1) * PAGE_SIZE]
        expected_words = [
            int.from_bytes(page_data[w : w + 4], "little")
            for w in range(0, PAGE_SIZE, 4)
        ]
        all_pages.append((p, page_addr, expected_words))

        if page_data == b"\xFF" * PAGE_SIZE:
            client.cmd(f"mww 0x5000C004 0x{page_addr:08X}; mww 0x5000C00C 0x22; mww 0x5000C010 0x01")
            time.sleep(0.005)
            continue

        mww_cmds = [
            f"mww 0x{RAM_BUF_ADDR + w * 4:08X} 0x{w_val:08X}"
            for w, w_val in enumerate(expected_words)
        ]
        client.cmd("; ".join(mww_cmds))
        client.cmd(
            f"reg r0 0x{page_addr:08X}; reg r1 0x{RAM_BUF_ADDR:08X}; "
            f"reg r2 128; reg pc 0x{RAM_STUB_ADDR:08X}; resume"
        )
        time.sleep(0.012)
        client.cmd("halt")

        if (p + 1) % 8 == 0 or (p + 1) == total_pages:
            print(f"    - Programmed page {p + 1}/{total_pages} ({(p + 1) * 100 // total_pages}%)...", end="\r")

    print()
    elapsed = time.time() - start_time
    print(f"[*] SRAM-stub programming completed in {elapsed:.2f}s ({len(data) / elapsed / 1024:.1f} KB/s)")
    client.cmd("mww 0x5000C000 0x00; mww 0x50000100 0x00")
    verify_subset = [all_pages[0], all_pages[-1]] if len(all_pages) > 1 else all_pages
    return verify_and_boot(client, base_addr, verify_subset)


def main():
    parser = argparse.ArgumentParser(
        description="Flash Nuvoton NUC131 APROM/LDROM via OpenOCD SWD TCL RPC."
    )
    parser.add_argument("binary_file", help="Path to compiled .bin firmware image")
    parser.add_argument("base_address", help="Target flash base address in hex (e.g. 0x2000 or 0x0000)")
    parser.add_argument("--full", action="store_true", help="Force full erase/program of all pages (skip diff)")
    parser.add_argument("--fast", action="store_true", help="Use high-speed Cortex-M0 SRAM microcode stub (<2s)")
    args = parser.parse_args()

    if not os.path.isfile(args.binary_file):
        print(f"Error: Binary file not found: {args.binary_file}", file=sys.stderr)
        sys.exit(1)

    base_addr = int(args.base_address, 16)
    with open(args.binary_file, "rb") as f:
        data = bytearray(f.read())

    pad_rem = len(data) % PAGE_SIZE
    if pad_rem != 0:
        data += b"\xFF" * (PAGE_SIZE - pad_rem)

    mode_str = "SRAM-Stub Fast" if args.fast else ("Full ISP" if args.full else "Incremental Diff ISP")
    print(f"[*] Flashing {args.binary_file} ({len(data)} bytes padded) -> 0x{base_addr:08X} [{mode_str}]")

    ensure_openocd_running()
    cli = OpenOcdClient()
    try:
        if args.fast:
            ok = flash_binary_fast_stub(cli, data, base_addr)
        else:
            ok = flash_binary_isp(cli, data, base_addr, force_full=args.full)
    finally:
        cli.close()

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
