# Peugeot 407 Trip Computer, Powertrain Telemetry, TPMS & Alerts

This document specifies the Peugeot 407 telemetry, tire pressure, and diagnostic alert subsystems across Comfort CAN (`125 kbps`) and Hiworld UART: **Trip Computer & Virtual MFD Reset** (`0x221`, `0x2A1`, `0x261`, `0x167` -> `0x13`–`0x15`, `0x1B`), **Powertrain, Fluids & Service Interval** (`0x0B6`, `0x0F6`, `0x161`, `0x3A7` -> `0x1A`, `0xEB`), **Two-Tier Hybrid TPMS** (`0x1E1`, `0x3A1` -> `0x18`, `0x66`), and **RT4 Alerts, `0x120` Journal & Silent DPF Tracking** (`0x1A1`, `0x120`, `0x227`/`0x24C`/`0x28C`/`0x12D` -> `0xEA`, `0x42`, `0x2F`).

* **L2 Decoders:** [profile_psa.c](../../../src/profiles/profile_psa.c), [psa_407_telemetry.c](../../../src/profiles/psa_407_telemetry.c), [psa_407_alerts.c](../../../src/profiles/psa_407_alerts.c), [psa_407_car_config.c](../../../src/profiles/psa_407_car_config.c)
* **L4/L5 Wire Builders:** [hiworld_psa_builders.c](../../../src/protocols/hiworld_psa_builders.c), [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c)
* **Unity Tests & Catalog:** [test_407_trip_doors.c](../../../test/test_protocol_parser/test_407_trip_doors.c), [test_407_tpms_extended.c](../../../test/test_protocol_parser/test_407_tpms_extended.c), [test_407_alerts.c](../../../test/test_protocol_parser/test_407_alerts.c), [alerts-0x1A1.csv](alerts-0x1A1.csv)

---

## 1. Trip Computer & Virtual MFD Reset (`Cmd 0x13`–`0x15` & `Cmd 0x1B`)

### Comfort CAN Trip Frames (`1,000 ms` BSI Broadcasts)

| CAN ID | DLC | Signals & Big-Endian Scaling (`psa_407_telemetry.c`) | Hiworld Uplink (`LEN 0x0A`, `<= 2 Hz` on delta) |
| :---: | :---: | :--- | :--- |
| `0x221` | `7` | `B1..B2` Instant fuel (`0.1 L/100km`, `0xFFFF` stationary sentinel preserved so HU shows `--.-`), `B3..B4` Range (`km`), `B5..B6` Dest distance (`km`) -> `psa_trip_process_can_0x221()` | `Cmd 0x13` (`build_hiworld_trip_instant()`): `D0..D1` instant fuel BE, `D2..D3` range BE, `D4..D5` dest BE, `D6..D9 = 0` |
| `0x2A1` | `7` | **Trip 1:** `B0..B1` Distance (`km`), `B2..B3` Avg fuel (`0.1 L/100km`), `B4` Avg speed (`km/h`) -> `psa_trip_process_can_0x2a1()` | `Cmd 0x14` (`build_hiworld_trip1()`): `D0..D1` avg fuel BE, `D2 = 0`, `D3` avg speed, `D4..D5` distance BE, `D6..D9 = 0` |
| `0x261` | `7` | **Trip 2:** Same layout as `0x2A1` (`B0..B1` Distance, `B2..B3` Avg fuel, `B4` Avg speed) -> `psa_trip_process_can_0x261()` | `Cmd 0x15` (`build_hiworld_trip2()`): Same 10-byte Big-Endian layout as `Cmd 0x14` |

### Stalk Tip Page Cycling & `0x167` Trip Reset (`Cmd 0x1B`)

When no physical MFD is detected (`!psa_car_config_is_mdf_present()`), OpenCanbox Core emulates RT4 Zone-3 trip page supervision on **`0x167`** (`100 ms` / `10 Hz` periodic in `psa_car_config_periodic_100ms()`):
* **Short Right-Stalk Tip Press (`0x221 B0[3] < 2.0 s`):** `psa_car_config_cycle_trip_page()` cycles `0x167 B0` across `0x09` (Instant) -> `0x0A` (Trip 1) -> `0x0C` (Trip 2) with a `7.0 s` (`70 x 100 ms`) inactivity return to `0x08` (Idle).
* **Long Stalk Press (`>= 2.0 s`) or Downlink `Cmd 0x1B`:** `on_hiworld_packet_received()` parses 4-byte (`D1 = 0x02` Trip 1, `0x03` Trip 2; `D1 = 0x00` tab switch ignored) and 2-byte `0x1B` variants, triggering `psa_car_config_set_trip_reset()`. Because the BSI requires `> 1.5 s` continuous assertion, `0x167 B1` holds `0x80` (Trip 1 reset) or `0x40` (Trip 2 reset) for **`20` consecutive `100 ms` frames (`2,000 ms`)** before releasing cleanly to `0x00`. Firmware **never** injects BSI-owned `0x221`.

---

## 2. Powertrain, Fluids & Service Telemetry (`Cmd 0x1A` & `Cmd 0xEB`)

`hiworld_send_telemetry_state()` emits two complementary `1 Hz` / delta-triggered frames: **`Cmd 0x1A`** (`LEN 0x0C`, 100% byte-identical to commercial OEM `H1H2PA123A-240717`) and **`Cmd 0xEB`** (`LEN 0x10`, additive fluids & maintenance extension).

| Source CAN ID | Field & Bit Slice | Physical Scaling & Sentinel Rules (`psa_407_telemetry.c`) | Destination Bytes |
| :---: | :--- | :--- | :--- |
| `0x0B6` (`50 ms`) | `B0..B1` RPM, `B2..B3` Speed | `rpm = BE16(B0..B1) >> 3` (`0xFFFF` -> `0`); `speed_kmh = (BE16(B2..B3) + 50) / 100` (`0xFFFF` preserved). Zeroed on ignition-ON edge (`psa_update_derived_power_state()`). | `0x1A D3..D4` (`speed * 10` BE), `0x1A D9..D10` (`rpm` BE); `0xEB D2..D5` |
| `0x0F6` (`500 ms`) | `B1` Coolant, `B6` `T_EXT_FILT` | `coolant_temp_c = (B1 == 0xFF) ? 0x7F : (B1 - 40)`. `B6` (`!= 0xFF`) updates `outdoor_temp_raw` (`B5` raw `T_EXT_BRUTE` ignored). | `0xEB D6` (`coolant_temp_c`); `0x31 D11` (`outdoor_temp_raw`) |
| `0x161` (`DLC 7`) | `B2` Oil temp, `B3` Fuel %, `B6` Oil level | `oil_temp_c = clamp(B2 - 40, <= 126)` (`0xFF` -> `0x7F`; negative values clamped to `0x00` in `0xEB D7` for unsigned APK reader). `fuel_percentage = B3`, `fuel_liters = (B3 * 66 + 50) / 100` (`66 L` tank, `0xFF` invalid). `oil_level_raw = B6` forwarded **raw** (`0xFF` invalid; scale unverified). | `0xEB D7` (oil C), `D8` (fuel L), `D9` (fuel %), `D12` (oil lvl raw), `D15[0]` valid |
| `0x3A7` (`500 ms`) | `B3..B4` Service counter | `service_km = min(BE16(B3..B4) * 20, 0xFFFE)` (`0xFFFF` = invalid, verified `20 km/LSB` against odometer delta; other `0x3A7` bytes not decoded). | `0xEB D13..D14` (`service_km` BE), `D15[1]` (`service_valid`) |

---

## 3. Two-Tier Hybrid TPMS (`0x1E1` & `0x3A1` -> `Cmd 0x18` & `Cmd 0x66`)

Peugeot 407 trims either broadcast discrete wheel status only (`0x1E1`) or add direct `0.05 Bar` sensor pressures (`0x3A1`). Note **rear byte swap**: both PSA CAN frames order wheels `[B0=FL, B1=FR, B2=RR, B3=RL]`, whereas Hiworld arrays order **`[0=FL, 1=FR, 2=RL, 3=RR]`**.

| Tier & CAN ID | Bitfield & RT4 SW 8.31 Sentinel Rules (`psa_407_telemetry.c`) | Uplink `Cmd 0x18` (`LEN 4`) & `Cmd 0x66` (`LEN 6`) |
| :--- | :--- | :--- |
| **Tier 1: `0x1E1`** (`psa_tpms_process_can_0x1e1()`) | **Master Gate `B5[7:5]` (`B5 & 0xE0`):** `0xE0` = Active; anything else (e.g. bench `0x20` or `0x80`) = Standby/Fault (ignored before first valid wake; forces all 4 wheels to `3` / `0xFF` afterward). **Per-wheel `Bits 7:3` (`(B >> 3) & 0x1F`, full 5-bit mask — never `& 0x07`):** `0x10` (`0x80`) -> `0` Normal (synth `2.4 Bar` front / `2.2 Bar` rear); `0x02` (`0x10`) -> `1` Low (`1.5 Bar`); `0x04` (`0x20`) -> `2` Puncture (`0.0 Bar`); `0x01` (`0x08`) or `0x08` (`0x40` unmonitored) -> `3` Missing/Offline (`0xFF` `--.-`). | `Cmd 0x18`: `[FL, FR, RL, RR]` discrete codes `0..3`. Synthesizes `Cmd 0x66` `[0x01, FL, FR, RL, RR, 0x00]` when no `0x3A1` seen within `3,000 ms` (`s_has_3a1_rx`). |
| **Tier 2: `0x3A1`** (`psa_tpms_process_can_0x3a1()`) | Direct wheel pressures in `0.05 Bar/LSB`: `deci_bar = (raw * 5 + 5) / 10` (`0.1 Bar` units, `0xFF` -> `0xFF` `--.-`), overriding synthetic `0x1E1` pressures for `3.0 s`. | `Cmd 0x66` (`build_hiworld_tpms_numeric()`): `D0 = 0x01` (live), `D1..D4 = [FL, FR, RL, RR]` in `0.1 Bar`, `D5 = 0x00` (Bar). |

---

## 4. RT4 Alerts, `0x120` Journal & Silent DPF Tracking (`Cmd 0xEA`, `0x42`, `0x2F`)

### Real-Time Popups (`0x1A1`) & 3-Block Journal (`0x120`)

`psa_407_alerts.c` embeds the exact RT4 SW 8.31 (`Fp_Network_CAN.out` / `mmi_alerts.out`) lookup tables (`Alarm_BitToIndex_Tab`, `Alarm_Index_Active_Tab`, `Alarm_IndexToPointer_Tab`, `Alarm_Index_Pictogram_Tab`), cross-referenced in [alerts-0x1A1.csv](alerts-0x1A1.csv):

1. **`0x1A1` Real-Time Popup Gating (`psa_decode_alert_message_0x1a1()`):**
   - `B0[7]` is a sequence toggle bit (**never** a dismissal flag); `((B0 & 0x7F) << 8) | B1` is the 15-bit PSA `can_alarm_id`.
   - Requires **`(B2 & 0x80) != 0`** (MDF display target; cluster-only `B2 & 0x40` frames such as `0x0065` are ignored) and `Alarm_Index_Active_Tab[idx] == 1`.
   - Severity (`0` = `INFO`, `1` = `SERVICE`, `2` = `STOP`, `3` = `BELT`) comes from `Alarm_Index_Pictogram_Tab` (`0x00F0`/`0x00F1` CHECK start/end forced to `0`); inter-alert CHECK blanking (`can_alarm_id == 0 && B2 != 0`) emits `0x0000` to reset Head Unit debounce.
2. **`0x120` Diagnostic Journal Reassembly (`psa_process_journal_0x120()`):**
   - Zero-heap 3-block multiplexer (`B0[7:6]`: `1` / `0x7C` -> bytes `0..6`, `2` / `0xBC` -> `7..13`, `3` / `0xFC` -> `14..20`). Once all 3 blocks (`0x07`) arrive, `psa_journal_extract_codes()` scans the `168-bit` bitmap into active 15-bit `can_alarm_id` entries.
3. **Silent DPF Regeneration Detection (`psa_dpf_periodic_100ms()` in [profile_psa.c](../../../src/profiles/profile_psa.c)):**
   - PSA HDi ECUs silently engage heavy electrical consumers (heated mirrors `0x24C`/`0x28C B4[5]` or rear defrost relay `0x12D B6[6]`) **without** lighting the fascia defrost LED (`0x227 B1[2] == 0`) during DPF regeneration. When `have_227 && !led_227 && (mirror_24c || mirror_28c || relay_12d) && ignition_on && rpm > 400` holds continuously for `3.0 s` (`30` ticks), firmware injects synthetic `PSA_SYNTH_ALERT_DPF_ACTIVE` into `Cmd 0xEA` and the active journal (emitting a completion toast if active `>= 60 s`).

### Uplink Serialization (`HIWORLD_ENABLE_ALERT_0XEA` vs `HIWORLD_ENABLE_ALERT_0X42`)

| Format | Payload Layout & Trigger | Builder / Query Handler |
| :--- | :--- | :--- |
| **`Cmd 0xEA` Single (`LEN 5`)** | `D0..D1 = can_alarm_id` BE; `D2 = 0xC0 \| (sev << 4) \| chime` when active (`0x40` / `0x00` dismiss); `D3 = door_mask`; `D4 = param_detail`. Default enabled (`HIWORLD_ENABLE_ALERT_0XEA=1`). | `build_hiworld_alert_single()` in [hiworld_psa_builders.c](../../../src/protocols/hiworld_psa_builders.c) |
| **`Cmd 0xEA` Summary (`LEN 4 + 5*N`)** | `D0..D2 = 0`, `D3 = count`, followed by `N` 5-byte records (`5A A5 04 EA 00 00 00 00 ED` when all clear). Sent on `0x120` change or `Cmd 0x2F` query. | `build_hiworld_alerts_summary()`, `can_router_query_alert_journal()` |
| **`Cmd 0x42` Legacy (`LEN 2` / `24`)** | Translates PSA IDs via `psa_can_alarm_id_to_hiworld_code()` for unmodified APKs (`HIWORLD_ENABLE_ALERT_0X42`, off by default to avoid single-tick UART FIFO concatenation). | `hiworld_send_alert_single()`, `hiworld_send_alerts_summary()` in [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c) |

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/peugeot_407/extract_alert_log.py](../../../tools/peugeot_407/extract_alert_log.py) | Extracts and decodes `0x120`, `0x1A1`, `0x42`, and `0xEA` alert timelines from `dump_*.log` using [alerts-0x1A1.csv](alerts-0x1A1.csv) |
| [tools/peugeot_407/hiworld_hu_emulator.py](../../../tools/peugeot_407/hiworld_hu_emulator.py) | Injects `tpms` (`0x18` / `0x66`) test patterns directly into an Android Head Unit over serial |
| [tools/peugeot_407/bsi_workbench.py](../../../tools/peugeot_407/bsi_workbench.py) | Verifies `0x221`/`0x2A1`/`0x261` trip decoding, `0x167` `2.0 s` reset bursts, and `0x120`/`0x1A1` alerts on live BSI hardware |
| [tools/analysis/triage_canbox_log.py](../../../tools/analysis/triage_canbox_log.py) | Single-pass log triage correlating CAN `0x0B6`/`0x161`/`0x3A7`/`0x1A1` changes against UART `0x1A`/`0xEB`/`0xEA` |
