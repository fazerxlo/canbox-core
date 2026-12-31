# Hiworld (`0x5A 0xA5`) Head Unit Serial Protocol

Hiworld (`WC` / `0x5A 0xA5`, consumed by Android Head Unit services such as `com.qf.vehicle`) is the primary **production-verified** Head Unit wire dialect in OpenCanbox Core. Layer 4/5 decouples wire serialization ([proto_hiworld.c](../../src/protocols/proto_hiworld.c), [hiworld_connection.c](../../src/protocols/hiworld_connection.c), [proto_hiworld_adapter.c](../../src/protocols/proto_hiworld_adapter.c), [hiworld_psa_builders.c](../../src/protocols/hiworld_psa_builders.c)) from Layer 2 vehicle CAN decoders via `hu_protocol_driver_t` ([hu_protocol.c](../../src/protocols/hu_protocol.c)).

---

## 1. Physical Layer, Wire Framing & Checksum

* **UART Line Parameters:** `38,400 bps`, `8N1`, no hardware flow control (`~3,840 B/s` raw wire ceiling). Optional `115,200 bps` mode exists only on select newer OEM platforms; PSA CAN2004 platforms use `38,400 bps` for both runtime telemetry and `0xE0` IAP upgrades.
* **Host MCU Tunneling Note:** On Android Head Units, the mainboard MCU wraps raw CAN box UART frames inside an internal SoC-to-MCU envelope (`0xFF 0xFD 0xFE <TotalLen> 0x01 0x40/0x41 <0x5AA5 Frame> <XOR> 0xFF`). The physical CAN box UART wire carries **only** the inner `0x5A 0xA5` frame below.

| Byte Offset | Field | Width | Value / Rule | Implementation |
| :---: | :--- | :---: | :--- | :--- |
| `0..1` | `SOF` | `2 B` | Fixed preamble `0x5A 0xA5` | `HIWORLD_SOF1`, `HIWORLD_SOF2` in [hiworld_connection.h](../../include/protocols/hiworld_connection.h) |
| `2` | `LEN` | `1 B` | Payload byte count `N` (`0..64`; total wire frame = `N + 5` bytes) | `proto_hiworld_feed_byte()` in [proto_hiworld.c](../../src/protocols/proto_hiworld.c) |
| `3` | `CMD` | `1 B` | Uplink telemetry type or downlink control opcode | `proto_hiworld_serialize()` in [proto_hiworld.c](../../src/protocols/proto_hiworld.c) |
| `4..N+3` | `DATA` | `N B` | Command-specific payload bytes | Builders in [hiworld_psa_builders.c](../../src/protocols/hiworld_psa_builders.c) |
| `N+4` | `CS` | `1 B` | `((LEN + CMD + sum(DATA[0..N-1])) - 1) & 0xFF` | `hiworld_calc_checksum()` in [proto_hiworld.c](../../src/protocols/proto_hiworld.c) |

* **Parser Resynchronization:** If `LEN` exceeds buffer bounds or `CS` mismatches, `proto_hiworld_feed_byte()` immediately tests whether the offending byte equals `0x5A` so back-to-back frames recover without dropping the next header (verified in [test_hiworld_parser.c](../../test/test_protocol_parser/test_hiworld_parser.c)).

---

## 2. Connection Handshake, Resync & Injection Lock

```mermaid
sequenceDiagram
    participant HU as Android Head Unit
    participant CB as OpenCanbox Core (hiworld_connection.c)

    HU->>CB: 5A A5 02 24 <ModelID> <Opt> <CS> (Cmd 0x24 Car Model Select, e.g. 0x22 = Peugeot 407)
    CB->>HU: 5A A5 01 FF 24 23 (Universal ACK: Cmd 0xFF + echoed opcode)
    CB->>HU: Burst Resync (0xF0 Version, 0x71/0x72 Enables, 0xC1 Units, 0x76/0x79 Config, 0x31/0x12/0x56/0x84/0x97)
    HU->>CB: 5A A5 02 30 00 00 31 (Cmd 0x30 Version Query)
    CB->>HU: 5A A5 <Len> F0 "CANBOX-CORE-V..." <CS> (Cmd 0xF0 ASCII Version)
    HU->>CB: 5A A5 02 7D 25 01 <CS> (Unlock Downlink CAN Injection Gate)
    HU->>CB: 5A A5 01 6A <TargetCmd|0x00> <CS> (Single Packet or Full 25-Record Sweep Query)
    loop Every 1,000 ms (Idle Link Keep-Alive)
        CB->>HU: 5A A5 01 FF 01 00
    end
```

| Mechanism | Opcode / Trigger | Firmware Behavior & Safety Rule | Implementation |
| :--- | :--- | :--- | :--- |
| **Car Model Select** | `Cmd 0x24` (`LEN 2..3`) | Maps Hiworld model ID (`34` / `0x22` = Peugeot 407; table in [hiworld_car_mapping.c](../../src/protocols/hiworld_car_mapping.c)) via idempotent `vehicle_profile_set_active()`. Once booted on `125 kbps` Comfort CAN, `on_can_config_callback()` is an intentional no-op so periodic `0x24` keepalives never reset `CAN0`. | `hiworld_conn_handle_packet()` in [hiworld_connection.c](../../src/protocols/hiworld_connection.c) |
| **Universal ACK & Heartbeat** | `Cmd 0xFF` (`LEN 1`) | Dual-role opcode: `5A A5 01 FF <RxCmd> <CS>` acknowledges every valid downlink command; `5A A5 01 FF 01 00` is emitted at `1 Hz` (`hiworld_send_heartbeat()`) to prevent Android serial watchdog resets. | `hiworld_send_heartbeat()` in [proto_hiworld_adapter.c](../../src/protocols/proto_hiworld_adapter.c) |
| **Version Exchange** | `Cmd 0x30` -> `Cmd 0xF0` | Replies with build-stamped ASCII string (`canbox_get_version()` from [generate_version.py](../../tools/build/generate_version.py)). | `hiworld_connection.c`, [canbox_version.c](../../src/core/canbox_version.c) |
| **State Query & Silent Reboot Recovery** | `Cmd 0x6A`, `Cmd 0x24`, `60 s` timer | `0x6A 00` sweeps all cached state packets (`handle_hiworld_query()`); `0x6A <cmd>` immediately emits the requested record. Full state resync also runs on initial `0x24` handshake and every `60 s` (`can_router_trigger_full_state_push()`) so silent Android reboots recover without cycling ignition. | `handle_hiworld_query()` in [proto_hiworld_adapter.c](../../src/protocols/proto_hiworld_adapter.c), [can_router.c](../../src/core/can_router.c) |
| **Downlink Injection Gate** | `Cmd 0x7D 25 01` (or `5,000 ms` fallback) | Blocks simulated fascia/audio CAN TX (`0x21`, `0xA1..0xA4`) during early Android boot chatter until explicit `0x7D 25 01` unlock or `5.0 s` post-handshake timeout (`is_injection_allowed()`). | `proto_hiworld_set_injection_unlocked()` in [proto_hiworld_adapter.c](../../src/protocols/proto_hiworld_adapter.c) |
| **IAP Bootloader Jump** | `Cmd 0xE0` (`5A A5 03 E0 00 00 E2`) | Writes `0x55AA55AA` to reserved SRAM `0x20000000` (guarded by `PLATFORM_NUC131 && APP_BASE_OFFSET`) and resets into [hiworld_iap_nuc131.c](../../src/nuc131_hiworld_bootloader/hiworld_iap_nuc131.c). See [oem-canboxes-and-flashing.md](../hardware/oem-canboxes-and-flashing.md). | [proto_hiworld_adapter.c](../../src/protocols/proto_hiworld_adapter.c) |

---

## 3. On-Demand Delta CAN Sniffer (`Cmd 0xD0` / `Cmd 0xD1`)

When `CANBOX_ENABLE_SNIFFER=1` ([canbox_config.h](../../include/core/canbox_config.h)), [can_sniffer.c](../../src/core/can_sniffer.c) streams reconstructable Comfort CAN captures over the existing `38,400` baud link without overflowing NUC131's `16-byte` UART TX FIFO or `8 KB` SRAM (`SNIFFER_MAX_IDS = 48` on `PLATFORM_NUC131`, `80` on host).

### Control & Uplink Subtypes

| Direction & Cmd | Payload Layout | Pacing & Safety Behavior | Implementation |
| :--- | :--- | :--- | :--- |
| **Downlink `0xD0`** (`LEN 2`) | `B0 = MODE` (`0x00` Stop, `0x01` Start Delta), `B1 = DURATION_S` (`1..30 s`, clamped to `30 s`) | Immediately ACKed (`5A A5 01 FF D0 CF`). Auto-aborts early on `>= 5.0 s` CAN silence or `>= 15.0 s` UART inactivity (`can_sniffer_abort()`) so `PA.8` (`ACC`) can never stay latched forever. | `can_sniffer_start()`, `can_sniffer_stop()` in [can_sniffer.c](../../src/core/can_sniffer.c) |
| **Uplink `0xD1`** (`SUBTYPE 0x01`) | `[0x01] [RECORDS...]` (`LEN <= 52`, wire `<= 57 B`) | **Live Event Batch:** Token-bucket paced (`24 B / 10 ms` = `2,400 B/s`, max 1 frame per `10 ms` tick). Unsent first-seen `INIT` IDs drain at highest priority; high-churn cyclic IDs coalesce to `200 ms` (`5 Hz`), while bursty ISO-TP / `CAN_TX` events queue without coalescing. | `can_sniffer_on_can_frame()`, `can_sniffer_poll_10ms()` in [can_sniffer.c](../../src/core/can_sniffer.c) |
| **Uplink `0xD1`** (`SUBTYPE 0x02`) | `[0x02] [RECORDS...]` (`LEN <= 52`) | **End-of-Capture Summary:** Drips final payload, repeat count, and average period for every tracked ID in `s_id_table`. | `emit_sniffer_frame()` in [can_sniffer.c](../../src/core/can_sniffer.c) |
| **Uplink `0xD1`** (`SUBTYPE 0xFF`) | `[0xFF] [TOTAL_IDS] [DROPPED_LE16]` (`LEN 4`) | **Finished Marker:** Signals capture completion and restores normal Head Unit telemetry routing. | `emit_finished_and_idle()` in [can_sniffer.c](../../src/core/can_sniffer.c) |

### Packed Sniffer Record Layout (`7 + DLC` Bytes inside `0xD1` Subtypes `0x01` & `0x02`)

| Record Offset | Field | Type | Encoding |
| :---: | :--- | :---: | :--- |
| `0..1` | `dt_ms` | `uint16_t` LE | Milliseconds elapsed since `can_sniffer_start()` (`0..60,000 ms`) |
| `2..3` | `id_flags_dlc` | `uint16_t` LE | `Bits 10:0` = 11-bit CAN ID; `Bits 14:11` = `DLC` (`0..8`); `Bit 15` (`0x8000`) = `1` for firmware `CAN_TX`, `0` for bus `CAN_RX` |
| `4..5` | `prev_repeat_count` | `uint16_t` LE | Number of identical consecutive payloads observed on this CAN ID prior to this delta (`0` on `INIT` or `CAN_TX`) |
| `6` | `period_10ms` | `uint8_t` | Measured mean interval in `10 ms` units (`0` = aperiodic/first, `10` = `100 ms`, `50` = `500 ms`, `255` = `>= 2.55 s`) |
| `7..6+DLC` | `data` | `uint8_t[DLC]` | Raw CAN payload bytes (`0..8 B`) |

* **HU Action Isolation While Sniffing:** While `can_sniffer_is_active()` is `true`, [can_router.c](../../src/core/can_router.c) suppresses normal UI/overlay uplinks (`0x11`, `0x12`, `0x1A`, `0x21`, `0x31`, `0x41`, `0x42`, `0x56`, `0x84..0x98`, `0xEA`) and `0x24` resync bursts, locks `GPIO_PIN_HEADUNIT_POWER` (`ACC`) ON, and freezes `GPIO_PIN_ILL_OUT` / `GPIO_PIN_REVERSE_OUT` so bench log replay never triggers camera switches, backlight flicker, or popup floods (verified in [test_can_sniffer.c](../../test/test_protocol_parser/test_can_sniffer.c)).

---

## 4. OEM Commercial Firmware Comparison & Additive Extensions

Benchmarking against physical OEM Hiworld hardware (`H1H2PA123A-240717`, 156-scenario SVT suite) guided two design rules: **100% baseline wire parity** on standard commands (`0x11`–`0x15`, `0x1A`, `0x21`, `0x31`, `0x41`, `0x71`/`0x72`, `0x76`/`0x79`) and **strictly additive or opt-in extensions** that unmodified APKs safely ignore.

| Area | Commercial OEM Hiworld Dongle | OpenCanbox Core Enhancement | Key Functions & Guards |
| :--- | :--- | :--- | :--- |
| **UART Bandwidth** | Spams `0x12` and `0x13..0x15` on every raw CAN arrival (`> 60%` UART load) | Shadow-cached delta dispatch (`router_sent_shadow_t`) + per-tier rate caps (`0 ms` edge, `10 Hz` fast, `2 Hz` cached) | `can_router_process_can()`, `can_router_periodic_100ms()` in [can_router.c](../../src/core/can_router.c) |
| **Virtual MFD vs Physical MFD** | Passive listener only; cannot set clock, reset trips, or commit `0x15B` BSI settings when factory screen is removed | **Dual-Posture Auto-Detection:** Synthesizes Virtual MFD (`0x0DF`, `0x15B`, `0x167`, `0x1ED`, `0x3F6`, `0x525`) when factory MFD is absent; silences periodic Virtual MFD TX immediately upon seeing any physical MFD frame | `psa_car_config_notify_mdf_seen()`, `psa_car_config_is_mdf_present()` in [psa_407_car_config.c](../../src/profiles/psa_407_car_config.c) |
| **Alerts (`0x42` vs `0xEA`)** | Raw byte passthrough on `0x42` misfires on cluster-only frames (`B2 & 0x40`) and lacks `0x120` journal support | RT4 SW 8.31 table-gated `0x42` mapping + additive `Cmd 0xEA` (15-bit PSA Alarm ID, severity `0..3`, `0x120` 3-block journal, `0x2F` query). Compile flags `HIWORLD_ENABLE_ALERT_0XEA` / `HIWORLD_ENABLE_ALERT_0X42` prevent back-to-back UART FIFO concatenation | `psa_decode_alert_message_0x1a1()`, `psa_process_journal_0x120()` in [psa_407_alerts.c](../../src/profiles/psa_407_alerts.c) |
| **Powertrain & Fluids (`0x1A` / `0xEB`)** | `Cmd 0x1A` (`LEN 0x0C`) carries `0.1 km/h` speed, SAS, and RPM only | Matches OEM `Cmd 0x1A` layout (`build_hiworld_telemetry_1a()`) and adds `Cmd 0xEB` (`LEN 0x10`) for coolant/oil temp, fuel level, raw oil level (`0x161 B6`), and service interval (`0x3A7 B3..B4 * 20 km`) | `build_hiworld_telemetry_1a()`, `build_hiworld_telemetry_eb()` in [hiworld_psa_builders.c](../../src/protocols/hiworld_psa_builders.c) |
| **Audio, JBL DSP & TPMS** | No JBL DSP (`0x1E5`), no ISO-TP RDS/CD-Text (`0x0A4`/`0x125`), no closed-loop AUX source arbiter, no `0x1E1` synthetic Bar pressures | Full JBL/RD4 volume & EQ (`0x56`), RDS/CD-Text (`0x84..0x86`, `0x97..0x99`), closed-loop `0x21F` AUX arbiter (`psa_source_arbiter.c`), and two-tier TPMS (`0x18` + `0x66`) | [psa_407_rd4_audio.c](../../src/profiles/psa_407_rd4_audio.c), [psa_source_arbiter.c](../../src/profiles/psa_source_arbiter.c), [psa_407_telemetry.c](../../src/profiles/psa_407_telemetry.c) |

For complete Peugeot 407 command matrices and payload bitfields, see [vehicles/peugeot-407/README.md](../vehicles/peugeot-407/README.md).

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/bench/probe_canbox_uart.py](../../tools/bench/probe_canbox_uart.py) | Auto-probes serial baud rate and identifies Hiworld (`0x5A 0xA5`) vs Raise (`0x2E`) framing and `0xF0` version strings |
| [tools/bench/canbox_e2e_logger.py](../../tools/bench/canbox_e2e_logger.py) | Captures synchronized SocketCAN + Hiworld UART TX/RX logs (`dump_*.log`) against real hardware or native simulator |
| [tools/analysis/triage_canbox_log.py](../../tools/analysis/triage_canbox_log.py) | Single-pass CAN-to-Hiworld causality, timing, and anomaly analyzer for `dump_*.log` |
| [tools/analysis/diff_canbox_frames.py](../../tools/analysis/diff_canbox_frames.py) | Byte-level differential comparator between commercial OEM Hiworld captures and OpenCanbox Core |
| [tools/analysis/reconstruct_sniffer_dump.py](../../tools/analysis/reconstruct_sniffer_dump.py) | Reconstructs `Cmd 0xD1` `.csniff` captures into chronological bit-diff reports and SavvyCAN/GVRET replay CSVs |
| [tools/analysis/triage_svt_failures.py](../../tools/analysis/triage_svt_failures.py) | Summarizes SVT pass/fail regressions and generates multi-box OEM compatibility matrices |
