# OpenCanbox Core Helper Scripts Catalog

All Linux host, bench, flashing, analysis, and vehicle-verification tools follow the 5-domain system hierarchy.

## Prerequisites

Install Linux host tools and Python packages from [requirements.txt](requirements.txt):

```bash
sudo apt install can-utils openocd
pip install -r tools/requirements.txt
```

---

## 1. Build, Verification & Code Navigation (`tools/build/`)

| Script | Purpose | Common Usage |
| :--- | :--- | :--- |
| [generate_version.py](build/generate_version.py) | PlatformIO pre-build hook embedding `CANBOX_BUILD_VERSION` | Invoked automatically via `platformio.ini` |
| [test_fast.sh](build/test_fast.sh) | Fast Unity unit / integration runner with concise output | `./tools/build/test_fast.sh` or `./tools/build/test_fast.sh -e integration_test` |
| [verify_all.sh](build/verify_all.sh) | Parallel verification gate (unit + integration + STM32 + NUC131) | `./tools/build/verify_all.sh` (`--with-esp32` optional) |
| [code_map.py](build/code_map.py) | Token-optimized C symbol, CAN ID, and UART Cmd span locator | `./tools/build/code_map.py 0x167 0x1B` or `--funcs psa_stalk` |

---

## 2. OEM CAN Box Flashing & SWD Diagnostics (`tools/flash/`)

| Script | Purpose | Common Usage |
| :--- | :--- | :--- |
| [nuc131_flasher.py](flash/nuc131_flasher.py) | OpenOCD SWD FMC flash programmer (page-diff atomic ISP or `--fast` `<2s` SRAM stub) with Comfort CAN pin isolation | `./tools/flash/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000 [--fast \| --full]` |
| [nuc131_diag.py](flash/nuc131_diag.py) | Non-destructive live NUC131 SWD register, CAN `TEC`/`LEC`, and sleep/wake inspector | `./tools/flash/nuc131_diag.py` |
| [flash_hiworld_serial.py](flash/flash_hiworld_serial.py) | Direct UART Hiworld IAP firmware updater (`~7s` @ `38,400` baud via `0xE0` trigger) | `./tools/flash/flash_hiworld_serial.py --port /dev/ttyUSB1` |
| [update_canbox_usb.py](flash/update_canbox_usb.py) | Compiles `raise_nuc131`, packs obfuscated `can_app.iap`, and deploys to USB `canmcuupdata/` or `--output` file | `./tools/flash/update_canbox_usb.py --create-dir` or `-o can_app.iap --no-build` |

---

## 3. Universal Linux Bench & SocketCAN Utilities (`tools/bench/`)

| Script | Purpose | Common Usage |
| :--- | :--- | :--- |
| [slcan.sh](bench/slcan.sh) | Managed SLCAN `can0` (`125 kbps` PSA Comfort CAN) bringup and `-k` teardown | `./tools/bench/slcan.sh` or `./tools/bench/slcan.sh -k` |
| [canbox_usb_ports.py](bench/canbox_usb_ports.py) | Auto-discovers SLCAN (`CH340`) and CANbox UART (`PL2303`/`FT232`) USB adapters by VID:PID | `python3 tools/bench/canbox_usb_ports.py` |
| [probe_canbox_uart.py](bench/probe_canbox_uart.py) | Auto-probes serial ports across baud rates to identify Hiworld (`0x5A 0xA5`) vs Raise (`0x2E`) traffic | `./tools/bench/probe_canbox_uart.py` |
| [canbox_e2e_logger.py](bench/canbox_e2e_logger.py) | Bidirectional SocketCAN + PTY UART + optional OEM reference E2E logger with 5s (`L`) / 30s (`S`) lookback dumps (`dump_*.log`) | `./tools/bench/canbox_e2e_logger.py -y` |
| [vcan_replay.py](bench/vcan_replay.py) | Local Linux `vcan0` CSV capture replayer and `native_test` desktop simulator harness | `./tools/bench/vcan_replay.py --iface vcan0 --auto-setup-vcan` |
| [record_repro_session.py](bench/record_repro_session.py) | Synchronized SocketCAN + UART + Android HU ADB `logcat` repro session recorder | `./tools/bench/record_repro_session.py` |
| [check_nuc131_bench.py](bench/check_nuc131_bench.py) | Automated hardware preflight for NUC131 SWD, `can0`, and UART bench wiring | `./tools/bench/check_nuc131_bench.py` |
| [svt_oem_preflight.py](bench/svt_oem_preflight.py) | Deterministic preflight verifier before running SVT suites on physical OEM CAN boxes | `./tools/bench/svt_oem_preflight.py --dut raise` |

### `canbox_e2e_logger.py` Runtime Hotkeys
- **`L` / `S`**: Save synchronized 5-second (`L`) or 30-second (`S`) ring-buffer lookback to `dump_YYYY-MM-DD_HH-MM-SS.log` (`[CAN]`, `[APP_UART_TX]`, `[APP_UART_RX]`, `[ORIG_CANBOX]`).
- **`c` / `m`**: Inspect live CAN RX/TX frame counters (`c`) or physical MDF (`0x525`) coexistence state (`m`).
- **`1`..`5`**: Inject Head Unit source/status downlink commands; **`q` / `Esc`** cleanly tears down PTYs and exits.

---

## 4. Log Triage & Protocol Diffing (`tools/analysis/`)

| Script | Purpose | Common Usage |
| :--- | :--- | :--- |
| [triage_canbox_log.py](analysis/triage_canbox_log.py) | Single-pass `dump_*.log` anomaly detector, CAN transition extractor, and CAN-to-UART causality timeline | `./tools/analysis/triage_canbox_log.py dump_*.log` |
| [diff_canbox_frames.py](analysis/diff_canbox_frames.py) | Byte-level differential analyzer comparing `[ORIG_CANBOX]` vs `[APP_UART_TX]` responses to CAN deltas | `./tools/analysis/diff_canbox_frames.py dump_*.log -c 1D0 1E3 -p 31` |
| [analyze_can_state_changes.py](analysis/analyze_can_state_changes.py) | Streaming raw CAN bitfield transition finder across CSV, `candump`, and `dump_*.log` captures | `./tools/analysis/analyze_can_state_changes.py capture.log -c 165 225 -d` |
| [reconstruct_sniffer_dump.py](analysis/reconstruct_sniffer_dump.py) | Offline reconstructor for `.csniff` delta captures (`Cmd 0xD1`) into unified timelines | `./tools/analysis/reconstruct_sniffer_dump.py session.csniff` |
| [triage_svt_failures.py](analysis/triage_svt_failures.py) | Single-run SVT failure root-cause extractor and `--matrix` multi-CANbox scorecard generator | `./tools/analysis/triage_svt_failures.py --latest` or `--matrix --latest` |

### `diff_canbox_frames.py` Key Flags
- `-c <HEX...>` / `-p <HEX...>`: Filter specific CAN IDs (e.g. `-c 1D0 1E3`) and UART command opcodes (e.g. `-p 31 12`).
- `-s`: Emit aggregate command mismatch summary table only (`98%+` noise reduction).
- `--export-compressed <FILE>`: Write deduplicated transition timeline without periodic `0xFF` heartbeats.

---

## 5. Peugeot 407 Workbench Verifiers (`tools/peugeot_407/`)

| Script | Purpose | Common Usage |
| :--- | :--- | :--- |
| [bsi_workbench.py](peugeot_407/bsi_workbench.py) | Physical Peugeot 407 BSI scenario runner (`config`, `climate`, `trip`, `all`) and live status sniffer | `./tools/peugeot_407/bsi_workbench.py --scenario all` or `--sniff` |
| [hil_preinstall.py](peugeot_407/hil_preinstall.py) | 8-scenario pre-car HIL verification on NUC131 (Virtual MDF, `0x525` coexistence, SWD GPIO, Economy wake, `0x260`/`0x15B`, `0xE0` IAP) | `./tools/peugeot_407/hil_preinstall.py` |
| [rd4_workbench.py](peugeot_407/rd4_workbench.py) | RD4 tuner, CD/CDC, and ISO-TP MFD text (`0x0A4`/`0x09F`/`0x11F`) workbench verifier | `./tools/peugeot_407/rd4_workbench.py -y` |
| [hvac_workbench.py](peugeot_407/hvac_workbench.py) | Dual-zone HVAC temperature/blower/distribution sweep and defrost authority verifier | `./tools/peugeot_407/hvac_workbench.py` |
| [hiworld_hu_emulator.py](peugeot_407/hiworld_hu_emulator.py) | Direct Hiworld-to-Android HU serial injector with `radar`, `doors`, and `tpms` subcommands | `./tools/peugeot_407/hiworld_hu_emulator.py radar --adb-trigger` |
| [extract_alert_log.py](peugeot_407/extract_alert_log.py) | PSA Comfort CAN alert journal (`0x120`), popup (`0x1A1`), and Hiworld (`0x42`/`0xEA`) decoder | `./tools/peugeot_407/extract_alert_log.py dump_*.log` |
