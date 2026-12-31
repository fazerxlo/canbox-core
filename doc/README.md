# OpenCanbox Core — Documentation Index

Master navigation index for the **OpenCanbox Core** documentation tree. Both `doc/` and [../tools/](../tools/README.md) share the same 5-domain system hierarchy, and every document links directly to C99 source functions, Unity tests, and matching helper scripts without duplicating embedded code.

---

## 1. Getting Started & Local Simulation

| Document | Scope |
| :--- | :--- |
| [getting-started/linux-build-and-vcan.md](getting-started/linux-build-and-vcan.md) | Linux toolchain setup, `udev` rules, compile-time selection (`canbox_config.h`), PlatformIO build/test targets, and local `vcan0` + PTY Head Unit simulation. |

---

## 2. Framework Architecture & AI Workflow

| Document | Scope |
| :--- | :--- |
| [architecture/framework-and-adding-cars.md](architecture/framework-and-adding-cars.md) | Universal 5-layer C99 framework (`HAL -> Profile -> Router -> Protocol -> Wire Builders`), zero-heap/SRAM constraints, and 6-step guide for adding new vehicle profiles. |
| [architecture/ai-workflow-and-knowledgebase.md](architecture/ai-workflow-and-knowledgebase.md) | Token-efficient AI engineering setup: [../AGENTS.md](../AGENTS.md) rules, `.agents/skills/` workflows, symbol lookup, single-pass log triage, and cross-repo knowledgebase integration. |

---

## 3. OEM CAN Box Hardware & Flashing

| Document | Scope |
| :--- | :--- |
| [hardware/oem-canboxes-and-flashing.md](hardware/oem-canboxes-and-flashing.md) | Nuvoton NUC131 (`8 KB` SRAM, GPIO map, Fail-Silent C-CAN, `< 35 µA` deep sleep, `8 KB` Hiworld IAP bootloader), STM32F103/F105 targets, and SWD / UART IAP / USB `.iap` flashing guides. |

---

## 4. Head Unit Serial Protocols

| Document | Scope |
| :--- | :--- |
| [protocols/hiworld.md](protocols/hiworld.md) | Hiworld `0x5A 0xA5` framing (`38,400 8N1`), handshake (`0x24`/`0x30`/`0xF0`), IAP jump (`0xE0`), live delta CAN sniffer (`0xD0`/`0xD1`), and OEM firmware differences / SVT compatibility notes. |
| [protocols/raise.md](protocols/raise.md) | Raise / RZC `0x2E` framing (`38,400 8N1`), bidirectional PSA Peugeot 407 command subset, and checksum rules. |

---

## 5. Vehicles — Peugeot 407 Reference Implementation

In-car and HIL verified implementation for **PSA CAN2004 Comfort (`125 kbps`)**:

| Document / Catalog | Subsystems & CAN / UART Coverage |
| :--- | :--- |
| [vehicles/peugeot-407/README.md](vehicles/peugeot-407/README.md) | Master 9-ECU matrix, CAN ID authority map, and complete Uplink/Downlink command status table. |
| [vehicles/peugeot-407/body-keys-and-doors.md](vehicles/peugeot-407/body-keys-and-doors.md) | Steering/stalk/console keys (`0x21F`, `0x221`, `0x3E5`), doors/body/lights (`0x220`, `0x036`, `0x0F6`, `0x128`), SAS (`0x10B`), and parking radar (`0x0E1`). |
| [vehicles/peugeot-407/hvac-climate.md](vehicles/peugeot-407/hvac-climate.md) | Dual-zone climate (`0x1E3`, `0x1D0`), rear-defrost authority (`0x227`/`0x12D`), and `0x1ED` Virtual MDF touchscreen control (`Cmd 0x31`, `0x3B`). |
| [vehicles/peugeot-407/audio-rd4-jbl-mfd.md](vehicles/peugeot-407/audio-rd4-jbl-mfd.md) | RD4 Tuner/CD/CDC (`0x165` authority), Source Arbiter (`0x21F` `MODE`), ISO-TP MFD text (`0x125`/`0x0A4`), and JBL DSP (`0x1E5`, `0x1A5`). |
| [vehicles/peugeot-407/telemetry-tpms-and-alerts.md](vehicles/peugeot-407/telemetry-tpms-and-alerts.md) | Trip computer & `0x167` reset (`0x2A1`, `0x261`, `0x221`), TPMS (`0x1E1`, `0x3A1`), and diagnostic alerts (`0x120`, `0x1A1` $\to$ `0x42`/`0xEA`). |
| [vehicles/peugeot-407/bsi-config-and-clock.md](vehicles/peugeot-407/bsi-config-and-clock.md) | BSI personalization (`0x361`, `0x260`, `0x15B`), Virtual MDF keepalives (`0x167`, `0x0DF`, `0x525`), and clock sync (`0x3F6`). |
| [vehicles/peugeot-407/alerts-0x1A1.csv](vehicles/peugeot-407/alerts-0x1A1.csv) | Machine-readable PSA CAN2004 15-bit alert ID, RT4 SW 8.31 severity, and Hiworld `0x42`/`0xEA` catalog. |

---

## Helper Scripts

Full CLI catalog in [../tools/README.md](../tools/README.md):

| Domain Folder | Primary Scripts |
| :--- | :--- |
| `tools/build/` | [test_fast.sh](../tools/build/test_fast.sh), [verify_all.sh](../tools/build/verify_all.sh), [code_map.py](../tools/build/code_map.py) |
| `tools/flash/` | [nuc131_flasher.py](../tools/flash/nuc131_flasher.py), [nuc131_diag.py](../tools/flash/nuc131_diag.py), [flash_hiworld_serial.py](../tools/flash/flash_hiworld_serial.py), [update_canbox_usb.py](../tools/flash/update_canbox_usb.py) |
| `tools/bench/` | [slcan.sh](../tools/bench/slcan.sh), [canbox_e2e_logger.py](../tools/bench/canbox_e2e_logger.py), [vcan_replay.py](../tools/bench/vcan_replay.py) |
| `tools/analysis/` | [triage_canbox_log.py](../tools/analysis/triage_canbox_log.py), [diff_canbox_frames.py](../tools/analysis/diff_canbox_frames.py), [triage_svt_failures.py](../tools/analysis/triage_svt_failures.py) |
| `tools/peugeot_407/` | [bsi_workbench.py](../tools/peugeot_407/bsi_workbench.py), [hil_preinstall.py](../tools/peugeot_407/hil_preinstall.py) |
