# OpenCanbox Core

**Universal, zero-heap C99 firmware framework for bridging vehicle CAN bus networks with aftermarket Android Head Units.**

![C99](https://img.shields.io/badge/C99-Strict-blue)
![PlatformIO](https://img.shields.io/badge/PlatformIO-Multi--Platform-orange)
![Linux](https://img.shields.io/badge/Linux-SocketCAN-green)
![Nuvoton](https://img.shields.io/badge/NUC131-OEM_Verified-red)
![STM32](https://img.shields.io/badge/STM32F103%2FF105-Supported-red)
![ESP32](https://img.shields.io/badge/ESP32--TWAI-Supported-red)
![License](https://img.shields.io/badge/License-MIT%2FApache%202.0-green)

OpenCanbox Core replaces closed-source factory firmware on commercial aftermarket CAN boxes (Raise/RZC NUC131, Hiworld STM32F105, SimpleSoft STM32F103) and DIY targets (STM32, ESP32, Linux SocketCAN) with a deterministic, hardware-agnostic C99 translation engine. It decodes vehicle CAN frames into Head Unit UART protocols (`Hiworld`, `Raise`, `Bagoo`), handles downlink commands back to vehicle ECUs, and synthesizes discrete physical triggers (`ACC`, `ILL`, `REVERSE`).

---

## Core Engineering Guarantees

* **Strict C99 & Zero Heap:** Compiles cleanly under `-std=c99 -Wall -Wextra -Werror` with zero dynamic allocation (`malloc`/`free` prohibited), non-blocking timers, and lock-free power-of-two SPSC ring buffers ([ring_buffer.c](src/core/ring_buffer.c)).
* **8 KB SRAM OEM Fit:** Compile-time profile/protocol pinning ([canbox_config.h](include/core/canbox_config.h)), Flash `.rodata` `O(1)` CAN ID filtering, and slim delta shadows keep `.data + .bss` around `~3.6 KB` on commercial Nuvoton NUC131 boxes (`8 KB` physical SRAM).
* **In-Car Comfort Bus & Battery Safety:** Hardware Fail-Silent CAN startup (`CAN_TEST_SILENT` until valid bus traffic is observed), strict ignition-state TX gating, and `< 35 µA` silicon deep power-down prevent bus faults and starter-battery drain.
* **Bandwidth-Aware UART Dispatch:** Priority delta caching and rate limiting in [can_router.c](src/core/can_router.c) preserve `> 85%` link headroom at `38,400 8N1`.

---

## 5-Layer Architecture

```mermaid
flowchart LR
    L1["L1: HAL Drivers (hal_can, hal_uart, hal_gpio)"] --> L2["L2: Vehicle Profile (src/profiles/)"]
    L2 --> L3["L3: Router & State Cache (can_router.c)"]
    L3 --> L4["L4: Protocol Vtable (hu_protocol_driver_t)"]
    L4 --> L5["L5: Wire Adapters & Builders (src/protocols/)"]
    L5 --> U["Android Head Unit UART (38,400 / 115,200 8N1)"]
    L3 -.-> G["Discrete GPIO Triggers (ACC / ILL / REV)"]
```

---

## Vehicle & Protocol Support Matrix

### Vehicle Profiles

| Profile Macro / Enum | Vehicle / Platform | CAN Bus | Verification Status & Coverage |
| :--- | :--- | :--- | :--- |
| `CANBOX_PROFILE_PSA_407` (`VEHICLE_PROFILE_PSA_2004`) | **Peugeot 407 (2004–2011)** | PSA CAN2004 Comfort @ `125 kbps` | **In-Car & HIL Verified:** SWC/Stalk/Console keys, Dual-Zone HVAC + `0x1ED` control, Doors/Body/SAS, Parking Radar (`0x0E1`), Trip Computer + reset, TPMS, RD4 Radio/CD/CDC + Source Arbiter + MFD ISO-TP text, JBL DSP, BSI Personalization (`0x260`/`0x15B`), Virtual MDF & Clock Sync, Alerts (`0x120`/`0x1A1`), Delta CAN Sniffer (`0xD0`/`0xD1`) |
| `CANBOX_PROFILE_VAG_PQ35` (`VEHICLE_PROFILE_VAG_PQ35`) | VW Golf 5/6, Passat B6, Octavia 2 | VAG PQ35/46 Infotainment / Convenience | **Experimental Baseline:** SWC keys, door status, ignition, speed/RPM ([profile_vag.c](src/profiles/profile_vag.c)) |
| `VEHICLE_PROFILE_RENAULT` / `VEHICLE_PROFILE_TOYOTA_TNGA` | Renault CAN / Toyota TNGA | Multi-bus templates | **Scaffolded Enum Slots:** Ready for L2 rule tables ([vehicle_profile.h](include/core/vehicle_profile.h)) |

### Head Unit UART Protocols

| Protocol Macro / Enum | Framing | Default Baud | Status & Scope |
| :--- | :--- | :---: | :--- |
| `CANBOX_PROTO_HIWORLD` (`HU_PROTOCOL_HIWORLD`) | `0x5A 0xA5` | `38,400 8N1` | **Production Reference:** Full bidirectional Peugeot 407 uplink/downlink, `0xE0` UART/USB IAP bootloader handoff, and live delta CAN sniffer ([hiworld.md](doc/protocols/hiworld.md)) |
| `CANBOX_PROTO_RAISE` (`HU_PROTOCOL_RAISE`) | `0x2E` | `38,400 8N1` | **Verified Core Subset:** Bidirectional SWC, doors, HVAC, radar, trip, speed/SAS, and BSI settings ([raise.md](doc/protocols/raise.md)) |
| `CANBOX_PROTO_BAGOO` (`HU_PROTOCOL_BAGOO`) | `0xFD` / `0xD5` | `38,400 8N1` | **Baseline:** SWC keys, door state, and firmware version query ([proto_bagoo_adapter.c](src/protocols/proto_bagoo_adapter.c)) |

---

## Quickstart (Linux Host & `vcan0`)

OpenCanbox Core uses a **Linux-first** build, unit-test, and SocketCAN simulation workflow. Full host setup, `udev` rules, and compile-flag matrices are covered in [linux-build-and-vcan.md](doc/getting-started/linux-build-and-vcan.md).

```bash
# 1. Install Linux prerequisites & Python bench dependencies
sudo apt install build-essential can-utils openocd picocom
pip install -r tools/requirements.txt

# 2. Run fast Unity unit & integration tests, or the full multi-MCU verification gate
./tools/build/test_fast.sh
./tools/build/verify_all.sh

# 3. Launch local vcan0 simulator + virtual Head Unit PTY (/tmp/ttyCanbox)
./tools/bench/vcan_replay.py --iface vcan0 --auto-setup-vcan
```

To build and flash physical OEM CAN box hardware (Raise NUC131 with native Hiworld IAP bootloader, STM32F103, or STM32F105), follow [oem-canboxes-and-flashing.md](doc/hardware/oem-canboxes-and-flashing.md).

---

## Documentation & System Hierarchy

Both `doc/` and `tools/` share a 5-domain system hierarchy:

| Domain | Documentation | Matching Helper Scripts |
| :--- | :--- | :--- |
| **1. Getting Started & Build** | [doc/getting-started/linux-build-and-vcan.md](doc/getting-started/linux-build-and-vcan.md) | [tools/build/](tools/README.md#1-build-verification--code-navigation-toolsbuild) (`test_fast.sh`, `verify_all.sh`, `code_map.py`) |
| **2. Architecture & AI Workflow** | [doc/architecture/framework-and-adding-cars.md](doc/architecture/framework-and-adding-cars.md)<br>[doc/architecture/ai-workflow-and-knowledgebase.md](doc/architecture/ai-workflow-and-knowledgebase.md) | [AGENTS.md](AGENTS.md), [.agents/skills/](.agents/skills/), [tools/analysis/](tools/README.md#4-log-triage--protocol-diffing-toolsanalysis) |
| **3. OEM Hardware & Flashing** | [doc/hardware/oem-canboxes-and-flashing.md](doc/hardware/oem-canboxes-and-flashing.md) | [tools/flash/](tools/README.md#2-oem-can-box-flashing--swd-diagnostics-toolsflash) (`nuc131_flasher.py`, `nuc131_diag.py`, `flash_hiworld_serial.py`, `update_canbox_usb.py`) |
| **4. Head Unit Protocols** | [doc/protocols/hiworld.md](doc/protocols/hiworld.md)<br>[doc/protocols/raise.md](doc/protocols/raise.md) | [tools/bench/](tools/README.md#3-universal-linux-bench--socketcan-utilities-toolsbench) (`canbox_e2e_logger.py`, `probe_canbox_uart.py`, `diff_canbox_frames.py`) |
| **5. Vehicles (Peugeot 407)** | [doc/vehicles/peugeot-407/README.md](doc/vehicles/peugeot-407/README.md) (plus 5 subsystem specs & `alerts-0x1A1.csv`) | [tools/peugeot_407/](tools/README.md#5-peugeot-407-workbench-verifiers-toolspeugeot_407) (`bsi_workbench.py`, `hil_preinstall.py`, `rd4_workbench.py`, `hvac_workbench.py`) |

---

## Repository Map

```text
canbox-core/
├── platformio.ini                # Build & test environments (Linux native, NUC131, STM32, ESP32)
├── openocd_nuc131.cfg            # NUC131 ST-Link SWD config with Comfort CAN & buzzer isolation
├── AGENTS.md                     # AI agent fast-path rules, invariants & subsystem lookup map
├── .agents/skills/               # Domain-specific AI workflows (log triage, bench HIL, SVT, spec->code)
├── doc/                          # Zero-code system documentation (getting-started, architecture, hardware, protocols, vehicles)
├── ldscripts/                    # NUC131 IAP bootloader (8 KB @ 0x0000) & app (56 KB @ 0x2000) linker scripts
├── include/
│   ├── bootloader/               # Hiworld IAP bootloader constants (hiworld_iap_nuc131.h)
│   ├── core/                     # Compile config, state cache, router, sniffer & profile contracts
│   ├── hal/                      # MCU-agnostic HAL contracts (hal_can, hal_uart, hal_gpio, hal_system, hal_nvs)
│   ├── profiles/                 # Vehicle decoder interfaces (peugeot_407.h, psa_source_arbiter.h)
│   └── protocols/                # Protocol vtable, parser & wire builder declarations
├── src/
│   ├── main.c / main_esp32.c     # Superloop entry points
│   ├── core/                     # can_router.c, can_sniffer.c, ring_buffer.c, vehicle_profile.c
│   ├── profiles/                 # L2 vehicle decoders (profile_psa.c, psa_407_*.c, profile_vag.c)
│   ├── protocols/                # L4/L5 protocol drivers, parsers & PSA wire builders
│   ├── hal/                      # Platform HAL drivers (hal_native, hal_nuc131, hal_stm32, hal_esp32)
│   └── nuc131_hiworld_bootloader/# Standalone 8 KB Hiworld-compatible UART/USB IAP bootloader for NUC131
├── test/                         # Unity unit suites (test_protocol_parser/) & E2E scenarios (test_integration/)
└── tools/                        # 24 Linux helper scripts organized into build/, flash/, bench/, analysis/, peugeot_407/
```

## License

Dual-licensed under **MIT / Apache 2.0**.
