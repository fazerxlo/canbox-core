# OpenCanbox vs Original Hiworld Protocol Specification & Customization Guide

**Document File:** `doc/CANBOX_SPEC_HIWORLD_CUSTOMIZATIONS_AND_DIFFERENCES.md`  
**Document Version:** 1.0.0  
**Target Platform:** Automotive Android Infotainment SoC $\longleftrightarrow$ OpenCanbox Core (C99 MCU Firmware)  
**Vehicle Network:** PSA Peugeot 407 & PSA CAN 2004 Platform (Comfort & Body CAN @ 125 kbps)  
**Protocol Layer:** Hiworld (`0x5A 0xA5` Framing, UART 38,400 baud, 8N1)

---

## Table of Contents
1. [Overview & Purpose](#1-overview--purpose)
2. [Architectural Differences Summary](#2-architectural-differences-summary)
3. [Subsystem Customizations & Differences](#3-subsystem-customizations--differences)
   - 3.1 [Vehicle Health Alerts & Diagnostic Journal (`0x42` / `0x2F`)](#31-vehicle-health-alerts--diagnostic-journal-0x42--0x2f)
   - 3.2 [Dual-Zone Climate Control & Air Quality (`0x31`)](#32-dual-zone-climate-control--air-quality-0x31)
   - 3.3 [Trip Computer & Powertrain Telemetry (`0x13`, `0x14`, `0x15`, `0x1A`)](#33-trip-computer--powertrain-telemetry-0x13-0x14-0x15-0x1a)
   - 3.4 [Doors, Body & Safety Status (`0x12`)](#34-doors-body--safety-status-0x12)
   - 3.5 [Parking Radar & Distance Zone Mapping (`0x41`)](#35-parking-radar--distance-zone-mapping-0x41)
   - 3.6 [Steering Stalk & Remote Keys (`0x11`)](#36-steering-stalk--remote-keys-0x11)
4. [Serial Bus Management & Link Reliability](#4-serial-bus-management--link-reliability)
   - 4.1 [Delta Detection vs Continuous Spam](#41-delta-detection-vs-continuous-spam)
   - 4.2 [Head Unit Silent Reboot & State Resync](#42-head-unit-silent-reboot--state-resync)
   - 4.3 [Keep-Alive Heartbeat](#43-keep-alive-heartbeat)
5. [Tracking & Maintenance Workflow for Future Customizations](#5-tracking--maintenance-workflow-for-future-customizations)

---

## 1. Overview & Purpose

Commercial aftermarket CAN box adapters (e.g. factory Hiworld / Simple Soft / Raise dongles) were originally built using generic, one-size-fits-all firmware. When installed in PSA Peugeot 407 vehicles, the OEM adapter exhibits several critical bugs, protocol quirks, and missing features:

1. **Alert text corruption:** Real-time popups and diagnostic sequences show nonsensical warnings (e.g., "Seatbelts buckled" instead of "Diagnosis in progress", or "Bonnet open" instead of "Electronic anti-theft faulty").
2. **Climate control state glitches:** Adjusting fan speed or recirculation triggers unwanted toggles between manual recirculation and automatic Air Quality Sensor (AQS) mode.
3. **Serial bus saturation:** The OEM box spams full trip computer and door frames on every raw CAN arrival, starving the 38,400 baud serial connection and causing UI lag.
4. **Desynchronization upon Android reboot:** If the Android Head Unit silently restarts without cycling the car's ignition, the commercial box stops synchronizing state until the engine is power-cycled.

This document formally records all customizations, bug fixes, architectural enhancements, and wire protocol differences between **OpenCanbox Core** and the **Original Commercial Hiworld Adapter**.

---

## 2. Architectural Differences Summary

| Subsystem | Commercial Hiworld Adapter | OpenCanbox Core Implementation |
|---|---|---|
| **Alert IDs (`0x42`)** | Raw byte passthrough without context; false cluster-only triggers (`B2 & 0x40`) and inactive IDs | RT4 SW 8.31 table-driven filtering (`B2 & 0x80` MDF-only + `Alarm_Index_Active_Tab`), pictogram severity (`0..3`), and canonical Hiworld code translation (`PSA_HIWORLD_ALERT_*`) |
| **Custom Alerts (`0xEA`)** | Not supported | Full concurrent transmission of Custom Extended Protocol `Cmd 0xEA` (15-bit native CAN IDs, status byte $D2$, 5-byte records, empty clearance `5A A5 04 EA 00 00 00 00 ED`, CHECK debounce reset via `0x0000`) |
| **Alert Journal (`0x120`)** | Often omitted or imperfectly decoded | Full Mode A 3-block multiplexed reassembly (`0x7C`, `0xBC`, `0xFC`) + Mode B fallback ISO-TP; 168-bit zero-heap bitmap extractor |
| **Alert UI Flooding** | Periodic broadcast of 24-byte table triggers continuous floating overlay toasts on Android | Strict edge-triggered single alerts (0 &rarr; 1 transitions only); 24-byte summary sent only on change or `0x2F` query |
| **HVAC Air Quality (`0x31`)** | Collisions between `0x1D0` panel demand and `0x1E3` status; `0x1E3` bit 4 mistaken for AC compressor | Strict RT4 Demand-vs-Status separation: `0x1E3` is sole authority for all HVAC status (`fan_speed` in `data[6] & 0x0F`, `dual_mode` in `B0[0]`, `aqs_auto` in `B0[4]`); `0x1D0` only reads `rear_defrost` (`B4[6]`) |
| **Trip Telemetry (`0x13`-`0x15`)** | Unthrottled continuous broadcast on CAN arrival; no sentinel handling for uninitialized sensors | Delta-detection dispatch with rate-limiting; Motorola BE decoding; `0xFF` / `0xFFFF` sensor sentinels normalized |
| **Door Status (`0x12`)** | Rapid periodic flooding; boot/bonnet discrete bits frequently desynced | State-change dispatch with slow periodic heartbeat; precise individual door, boot, bonnet, and handbrake decoding |
| **Parking Radar (`0x41`)** | Fixed rear-only or erratic front sensor support on older firmware revisions | Bidirectional front & rear 4-sensor bar mapping (0..4); reverse gear interlock; non-blocking radar timeout clear |
| **Serial Bus Protection** | Continuous streaming saturating 38,400 baud bus | SPSC lock-free ring buffer with bitwise masking; cooldown timers per packet type |
| **Reboot Recovery** | No proactive resync; state remains blank if HU reboots while driving | Automatic burst resync on handshake (`0x90`, `0xCA`) + 60-second periodic full-state sync heartbeat |

---

## 3. Subsystem Customizations & Differences

### 3.1 Vehicle Health Alerts & Diagnostic Journal (`0x42` / `0xEA` / `0x2F`)

#### A. Diagnostic Cycle & Real-Time Alert Filtering (`0x1A1`)
- **Original Adapter & Android HU Limitation:**
  The commercial box and Android Head Unit (`PeugeotDataController.getWarningString()`) rely on a dedicated sparse-switch for Command `0x42`. Passing raw PSA CAN Alarm IDs (`0x0074`..`0x0085`) causes the Android app to fall back to `unknownInformation` or misfire as Auto Lights (`0x0081`). Furthermore, naive decoders trigger on Instrument Cluster-only frames (`B2 & 0x40`, e.g., `0x0065`) or inactive RT4 IDs (`0x0139`), and read `B2[6:4]` as severity instead of the RT4 pictogram lookup table.
- **OpenCanbox Core:**
  1. **RT4 SW 8.31 MDF-Only & Active-Table Gating:** Matches `Fp_Network_CAN.out get_alarm_index()`: requires `B2 & 0x80` (MDF target; ignores cluster-only `B2 & 0x40`), resolves the 15-bit CAN Alarm ID via `Alarm_IndexToPointer_Tab`, and drops unmapped or inactive entries (`Alarm_Index_Active_Tab[idx] == 0`).
  2. **RT4 Pictogram Severity:** Severity (`0=INFO`, `1=SERVICE`, `2=STOP`, `3=BELT`) is looked up directly from `Alarm_Index_Pictogram_Tab` (`mmi_alerts.out ms_uchPictogramLookupTable`), with `0x00F0`/`0x00F1` forced to `INFO (0)`.
  3. **Canonical Hiworld Code Translation (`Cmd 0x42`):** `psa_can_alarm_id_to_hiworld_code()` translates native PSA CAN Alarm IDs into canonical Hiworld codes (`PSA_HIWORLD_ALERT_*`) matching the Android APK switch table:
     - `0x006A` -> `PSA_HIWORLD_ALERT_ABS` (`0x0069`), `0x006B` -> `PSA_HIWORLD_ALERT_ESP` (`0x000F`), `0x006C` -> `PSA_HIWORLD_ALERT_SUSPENSION_SYSTEM` (`0x006C`), `0x0011` -> `PSA_HIWORLD_ALERT_SUSPENSION_90KMH` (`0x006B`)
     - `0x007E`/`0x007F`/`0x0080` -> `PSA_HIWORLD_ALERT_ANTIPOLLUTION` (`0x0068`), `0x0078` -> `PSA_HIWORLD_ALERT_AIRBAG` (`0x00F0`), `0x0083` -> `PSA_HIWORLD_ALERT_IMMOBILIZER` (`0x01FA`)
     - `0x00E0` -> `PSA_HIWORLD_ALERT_LOW_FUEL` (`0x0001`), `0x000D` -> `PSA_HIWORLD_ALERT_TPMS_PUNCTURE_*`, `0x00E5`/`0x008D`/`0x00E8` -> `PSA_HIWORLD_ALERT_TPMS_UNDER_*`
     - `0x012F`/`0x0130` -> `PSA_HIWORLD_ALERT_AUTO_WIPERS` (`0x0083`), `0x0131`/`0x0132` -> `PSA_HIWORLD_ALERT_AUTO_LIGHTS` (`0x0081`), `0x00D2` -> `PSA_HIWORLD_ALERT_SEATBELT_FL/FR`
  4. **Toggle-Safe Active Tracking:** `B0[7]` is treated strictly as a sequence toggle bit (never a dismissal flag). An alert is active when `(B2 & 0x80) != 0 && can_alarm_id != 0` and active in `Alarm_Index_Active_Tab`; inter-alert CHECK blanking (`can_alarm_id == 0 && (B2 != 0)`) resets the HU debounce filter.

#### B. Alert Journal Reassembly (`0x120`)
- **Original Adapter:** Often fails to parse the 3 multiplexed blocks on Peugeot 407.
- **OpenCanbox Core:** Implements zero-heap block reassembly:
  - Block 1 (`(data[0] >> 6) == 1`, `0x7C`): Bytes 0..6 of 21-byte alert bitfield.
  - Block 2 (`(data[0] >> 6) == 2`, `0xBC`): Bytes 7..13 of 21-byte alert bitfield.
  - Block 3 (`(data[0] >> 6) == 3`, `0xFC`): Bytes 14..20 of 21-byte alert bitfield.
  - Reverse-lookup mapping from bit index to CAN alarm ID via RT4 SW 8.31 `Alarm_BitToIndex_Tab`, `Alarm_Index_Active_Tab`, `Alarm_IndexToPointer_Tab`, and `Alarm_Index_Pictogram_Tab`.

#### C. Custom Extended Alert Protocol (`Cmd 0xEA`) & Independent Transmission Architecture
- **Motivation:**
  Stock Hiworld `Cmd 0x42` uses a compressed 16-bit code space that forces compromises (e.g. mapping different vehicle faults to the same sparse code) and mixes real-time popup toasts with persistent diagnostic lists. In a modified Android Head Unit app (`com.qf.vehicle` with `PsaExtendedAlertManager`), `Cmd 0xEA` provides native 15-bit PSA CAN alert identification, explicit severity categorization, and decoupling between floating popups and the diagnostic journal.
- **Buffer Separation & Compilation Parameter:**
  Transmitting both `0x42` and `0xEA` in the same tick causes both frames to be concatenated back-to-back in a single UART write buffer (`5A A5 02 42 ... 5A A5 05 EA ...`), which can overflow 32/64-byte receiver FIFOs on Android MCUs or cause UI toast collision.
  Therefore, alert frame transmission is controlled by compile-time configuration parameters:
  - `HIWORLD_ENABLE_ALERT_0XEA` (default: `1`): Transmits Custom Extended Protocol `Cmd 0xEA`.
  - `HIWORLD_ENABLE_ALERT_0X42` (default: `0`): Disabled by default so that only `0xEA` is transmitted without buffer concatenation. Set `-DHIWORLD_ENABLE_ALERT_0X42=1` when compiling for legacy head units requiring `0x42`.
- **Custom Extended `Cmd 0xEA` Features:**
  - **Single Toast Popups (`Len = 0x05`):** Carries the 15-bit PSA CAN alarm ID with control byte $D2$. $D2$ formats both Bit 7 (`0x80` Active) and Bit 6 (`0x40` Info / Confirmation requirement `mInfo`), ensuring the toast popup displays without polluting `activeAlerts`.
  - **Summary Tables (`Len = 4 + 5*N`):** Synthesized from CAN `0x120` with 5-byte records containing alert ID, RT4 pictogram severity (`INFO` 0, `SERVICE` 1, `STOP` 2, `BELT` 3), category, and detail parameters.
  - **Empty Clearance (`5A A5 04 EA 00 00 00 00 ED`):** Transmitted when all faults clear to blank the diagnostic journal.
  - **Cockpit CHECK Sequence:** Streams Step 1 (`0x00F0` start), rolling faults, Step 3 (`0x0000` inter-alert blanking to reset the Head Unit's debounce filter), and Step 4 (`0x00F1` completion).
  - **Downlink Query `Cmd 0x2F`:** Immediately replies with the cached summary table upon receiving `5A A5 01 2F 00 2F`.

---

### 3.2 Dual-Zone Climate Control & Air Quality (`0x31`)

#### Single-Authority `0x1E3` Status & AQS Air Intake Fix
- **Original Adapter Bug:**
  In the commercial firmware, both `0x1D0` (fascia panel demand) and `0x1E3` (Climate ECU display status) wrote to the same HVAC state fields, causing fan speed and mode oscillations when panel demands differed from ECU status (e.g. on bench or in Economy Mode). Additionally, `0x1E3` byte 0 bit 4 was mistakenly parsed as `ac_on`.
- **OpenCanbox Core Fix:**
  - **RT4 Demand-vs-Status Rule (`mmi_airc.out` / `Fp_Network_CAN.out`):** `0x1E3` is the sole authority for all HVAC display status (`power_on`, `ac_on`, `auto_mode`, `dual_mode` from `B0[0]`, `aqs_auto` from `B0[4]`, `recirculate` from `B0[7]`, `front_max_defrost` from `B1[7]`, setpoints from `B2..B3`, airflow from `B4..B5`, and `fan_speed` from `B6[3:0]`).
  - `0x1D0` (DLC 7) only updates `rear_defrost` (**Byte 0 Bit 6**, `0x40`, verified on physical 407 fascia panel via [`tools/workbench_defrost_live_test.py`](../tools/workbench_defrost_live_test.py): `0x29` idle $\to$ `0x69` active); `0x1E3` Byte 1 Bit 3 (`0x08`) can also latch `rear_defrost` ON. *(Pending final real-car log confirmation of the running-engine BSI/ECU LED handshake.)*

---

### 3.3 Trip Computer & Powertrain Telemetry (`0x13`, `0x14`, `0x15`, `0x1A`)

> [!NOTE]
> Detailed field-by-field wire layouts, bitfield breakdowns, and timing benchmarks comparing OEM firmware to OpenCanbox are documented in [CANBOX_SPEC_HIWORLD_OEM_DIFFERENCES_TELEMETRY.md](CANBOX_SPEC_HIWORLD_OEM_DIFFERENCES_TELEMETRY.md).

#### A. Trip Computer Uplink (`0x13`, `0x14`, `0x15`)
- **Original Adapter:**
  Transmits 0x13 (Instant), 0x14 (Trip 1), and 0x15 (Trip 2) back-to-back at high rates whenever any CAN frame triggers, consuming up to 60% of UART bandwidth.
- **OpenCanbox Core:**
  - **Delta Detection:** Only broadcasts trip packets when telemetry values change.
  - **Rate Limiting:** Enforces maximum update rates (1-2 Hz for slow metrics).
  - **Downlink Trip Reset:** Translates Android HU reset buttons into PSA Comfort CAN reset frames on `0x221` (or synthesizes Virtual MDF reset frames on CAN `0x167`).
  - **Sensor Sentinel Forwarding:** Preserves and standardizes raw sentinels (`0xFFFF` uncalculated / stationary) to prevent UI glitches and ensure Android displays `--.-`.

#### B. Powertrain Telemetry Alignment (`Cmd 0x1A`)
- **Original Commercial Firmware (`ref_0x22_uplink.c` / `payload.asm`):**
  - **Speed Resolution:** Encodes vehicle speed in **0.1 km/h resolution** at Bytes 3..4 (Big-Endian `0x0B6` raw speed divided by 10).
  - **Engine RPM:** Placed at Bytes 9..10 (`0x0B6` raw RPM shifted right by 3).
  - **Status & Validity Flags:** Byte 0 carries `0x21` / `0x35` validity bitmask; Byte 1 carries reverse and ignition flags; Byte 2 carries BSI gear latches; Byte 5 carries CAN `0x126` display mode; Bytes 6..7 carry CAN `0x10B` odometer.
- **OpenCanbox Implementation:**
  - Encodes vehicle speed in integer km/h at Bytes 2..3 and RPM at Bytes 4..5, followed by coolant and oil temperatures (Bytes 6..7), fuel level/percentage (Bytes 8..9), and instantaneous fuel (Bytes 10..11).
  - Test suites (`svt/lib/protocols/hiworld.py`) automatically detect both layouts using header signature and RPM position.

#### C. Maintenance Extension (`Cmd 0xEB` Bytes 12..15, payload 12 → 16 bytes)
Frame: `5A A5 10 EB <16 payload> <cs>` (21 bytes total, `cs = (0x10 + 0xEB + sum(payload) - 1) & 0xFF`).

| Byte | Field | Source | Notes |
| :--- | :--- | :--- | :--- |
| 12 | `oil_level_raw` | `0x161` B6 (DLC >= 7) | Forwarded RAW, `0xFF` = invalid. **Oil level scale unverified** (car observed `0x4D..0x51`, workbench `0xFF`); never converted to %. |
| 13..14 | `service_km` | `0x3A7` B3..B4 (BE u16) `* 20` km | `0xFFFF` = invalid; valid values clamped to `0xFFFE`. |
| 15 | flags | derived | bit0 `oil_level_valid` (raw != `0xFF`), bit1 `service_valid`, bits 7..2 reserved (0). |

`0x3A7` (DLC 8, 500 ms) real-car payload `10 00 80 03 DF 08 26 05` → raw `0x03DF` = 991 → `service_km = 19820` (`0x4D6C`). `B0/B1/B2/B5/B6/B7` meaning unknown (B5 increments with use): overdue/spanner flags are NOT decoded.

| Evidence (VIN VF36JRHRH21715383) | `0x3A7` B3..B4 raw | Odometer `0x0F6` B2..B4 delta |
| :--- | :--- | :--- |
| Start | 991 | — |
| After 194.2 km | 981 | +194.2 km → 10 units x 20 km = 200 km (≈ 1 unit / 20 km) |

Workbench BSI sends `24 A0 A0 1A 4F 44 C4 05` / `24 A0 00 1A 4F FF FF 05` (second form → raw `0xFFFF` → invalid).

---

### 3.4 Doors, Body & Safety Status (`0x12`)

- **Original Adapter:**
  Repeatedly floods packet `0x12` at 10 Hz even when no doors are changing, causing unnecessary CPU load on the Android SoC.
- **OpenCanbox Core:**
  - Dispatches `0x12` immediately upon state transition (door opened or closed, handbrake changed).
  - Isolates `0x220` (door switches only) from `0x036` (handbrake in Byte 1 Bit 0), and enforces `0x0F6` as primary authority over `0x036` for `ignition_on` and `reverse_gear`.
  - Low-priority background sync timer maintains a 500 ms refresh while any door is open without bus spam.

---

### 3.5 Parking Radar & Distance Zone Mapping (`0x41`)

- **Original Adapter:**
  Erratic front sensor support or delayed overlay dismissal on older firmware revisions.
- **OpenCanbox Core:**
  - Full support for PSA CAN2004 Parking Aid ECU (`0x0E1` AAS) with both Rear and Front 4-sensor zones (`0x260` is exclusively BSI personalization profiles, never radar).
  - Converts raw 3-bit vehicle distance steps into 4-bar Hiworld visualization (`0x01` farthest to `0x04` danger/critical, `0x00` clear).

---

### 3.6 Steering Stalk & Remote Keys (`0x11`)

- **Original Adapter:**
  Rotary encoder dials on the Peugeot stalk (e.g. scroll wheel) often skip steps or suffer from long debounce delays.
- **OpenCanbox Core:**
  - Edge-driven dispatch for press and release events on `0x21F` (remote stalk paddles & chorded Mute debounce) and `0x221` (stalk tip buttons). Frame `0x128` (`SIGNALISATION_COMBINES`) is isolated to dashboard lights (Byte 4) so it never clears held stalk buttons.
  - Immediate packet emission on `0x21F` Byte 1 rotary encoder step changes with zero delay.

---

## 4. Serial Bus Management & Link Reliability

The serial connection operates at **38,400 baud (3,840 bytes/second)**. An uncontrolled CANbox can easily saturate this bus.

### 4.1 Delta Detection vs Continuous Spam
OpenCanbox enforces a strict state-cache architecture (`can_router.c`):
- Core state is cached in `s_current_state` and compared against `s_last_sent_state`.
- Packets are serialized and dispatched **only when a delta is detected**.
- Periodic emissions are throttled:
  - Fast telemetry (speed, RPM, radar): 10–20 Hz max.
  - Slow telemetry (climate, trip, temperature): 1–2 Hz max.

### 4.2 Head Unit Silent Reboot & State Resync
If the Android Head Unit restarts without cutting vehicle power:
- **Handshake Response:** Receiving Command `0x90` (Handshake) or `0xCA` (Version Query) triggers an immediate full burst of all cached state packets (Doors, Climate, Trip, Alerts, Radar).
- **Slow 60-Second Periodic Resync:** A background timer (`can_router_periodic_100ms`) retransmits all cached state frames every 60 seconds.

### 4.3 Keep-Alive Heartbeat
Every 100 ms, OpenCanbox feeds the serial bus with standard keep-alive frames (`5A A5 01 FF 01 00`) when the bus is idle, preventing Android UART timeout disconnections.

---

## 5. Tracking & Maintenance Workflow for Future Customizations

When adding new customizations or protocol adaptations in the future, adhere to the following workflow:

1. **CAN Frame & APK Analysis:**
   - Record CAN logs on the physical car or simulator (`scenarios/log_canbox.py` or `dump_*.log`).
   - Compare with decompiled Head Unit code (`PeugeotDataParser`, `PeugeotDataController`).
2. **Document Specification:**
   - Add the feature or signal table to the relevant topic spec (`doc/CANBOX_SPEC_HIWORLD_407_*.md`).
   - Update this document (`doc/CANBOX_SPEC_HIWORLD_CUSTOMIZATIONS_AND_DIFFERENCES.md`) detailing the exact difference from the commercial adapter.
3. **C99 Core Implementation:**
   - Profile decoder: `src/profiles/peugeot_407.c` (Layer 2).
   - Canonical cache: `include/core/canbox_state.h`, `src/core/can_router.c` (Layer 3).
   - Hiworld adapter: `src/protocols/proto_hiworld_adapter.c` (Layer 5).
4. **Automated Verification:**
   - Transcribe proven vectors into `test/test_protocol_parser/test_peugeot_407.c` or `test/test_integration/`.
   - Run native host test runner: `pio test -e native_test_runner`.
   - Run integration tests: `pio test -e integration_test`.
   - Verify hardware builds: `pio run -e stm32_cbox` and `pio run -e esp32_cbox`.
5. **Issue & Progress Tracking:**
   - Log progress in `doc/TODO_PROGRESS.md` and `Issues.md`.
