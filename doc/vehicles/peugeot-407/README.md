# Peugeot 407 Reference Implementation (`CANBOX_PROFILE_PSA_407`)

The **Peugeot 407 (PSA CAN2004 / AEE2004 Comfort Bus @ `125 kbps`)** is the production-verified reference vehicle profile in OpenCanbox Core ([profile_psa.c](../../../src/profiles/profile_psa.c), [peugeot_407.h](../../../include/profiles/peugeot_407.h)), validated on physical in-car wiring, live 407 BSI/RD4/HVAC workbenches, and 156+ automated SVT and Unity test vectors.

---

## 1. Subsystem Documentation Map

| Document | Scope & Covered Subsystems | Primary CAN IDs (RX / TX) | Hiworld UART Cmds |
| :--- | :--- | :--- | :--- |
| [body-keys-and-doors.md](body-keys-and-doors.md) | Steering column stalk, stalk tips, RD4 fascia keys, doors/apertures, derived ignition/ACC power, steering angle (SAS), ultrasonic parking radar (AAS) | `0x21F`, `0x221`, `0x3E5`, `0x220`, `0x036`, `0x0F6`, `0x128`, `0x10B`, `0x0E1` | `0x11`, `0x12`, `0x21`, `0x41` |
| [hvac-climate.md](hvac-climate.md) | Dual-zone climate status (`0x1E3` authority), latched rear defrost (`0x227`/`0x12D`), Virtual MDF `0x1ED` climate downlink | `0x1E3`, `0x1D0`, `0x227`, `0x12D`, `0x24C`, `0x28C`, `0x1ED` (TX) | `0x31` (Uplink), `0x3B` (Downlink) |
| [audio-rd4-jbl-mfd.md](audio-rd4-jbl-mfd.md) | Blaupunkt RD4 tuner/CD/CDC, ISO-TP RDS & CD-Text (`0x0A4`/`0x125`), closed-loop `0x21F` AUX Source Arbiter, JBL DSP (`0x1E5`/`0x1A5`) | `0x165`, `0x1A5`, `0x1E5`, `0x225`, `0x265`, `0x2A5`, `0x0A4`, `0x125`, `0x325`–`0x3A6`, `0x09F`/`0x11F`/`0x21F` (TX) | `0x56`, `0x84`–`0x86`, `0x97`–`0x99`, `0x0F`, `0xA1`, `0xAD`, `0xF1` |
| [telemetry-tpms-and-alerts.md](telemetry-tpms-and-alerts.md) | Trip computer (`Instant`/`T1`/`T2`), `0x167` reset burst, powertrain/fluids/service (`0x1A`/`0xEB`), hybrid TPMS, RT4 alerts & `0x120` journal, DPF tracking | `0x221`, `0x2A1`, `0x261`, `0x0B6`, `0x0F6`, `0x161`, `0x3A7`, `0x1E1`, `0x3A1`, `0x120`, `0x1A1`, `0x167` (TX) | `0x13`–`0x15`, `0x18`, `0x1A`, `0x1B`, `0x2F`, `0x42`, `0x66`, `0xEA`, `0xEB` |
| [bsi-config-and-clock.md](bsi-config-and-clock.md) | BSI Profile 1 personalization (`0x260`/`0x361` <-> `0x15B`), Virtual MFD vs physical EMF-C exclusion (`6` IDs), GPS clock sync (`0x228`) | `0x260`, `0x361`, `0x0DF` (RX/TX), `0x15B` (RX/TX), `0x167` (RX/TX), `0x1ED` (RX/TX), `0x3F6` (RX/TX), `0x525` (RX/TX), `0x228` (TX) | `0x71`, `0x72`, `0x76`, `0x79`, `0x7B`, `0x7D`, `0xC1`, `0xCB` |
| [alerts-0x1A1.csv](alerts-0x1A1.csv) | Complete PSA CAN2004 15-bit Alarm ID, RT4 SW 8.31 pictogram severity, and Hiworld `0x42`/`0xEA` lookup catalog | `0x1A1`, `0x120` | `0x42`, `0xEA` |

---

## 2. PSA CAN2004 Comfort Bus ECU Matrix & MDF Exclusion Rule

On the Peugeot 407, the **BSI (Built-in Systems Interface)** bridges the `500 kbps` Powertrain/Chassis IS-CAN bus onto the `125 kbps` Comfort CAN bus available at Quadlock Pins `10` (`CAN_L`) and `13` (`CAN_H`). OpenCanbox Core strictly respects physical ECU frame ownership:

| Vehicle ECU | Owned Comfort CAN TX IDs | Coexistence & Bus-Safety Rule in OpenCanbox Core |
| :--- | :--- | :--- |
| **1. BSI (Master Gateway)** | `0x036, 0x0F6, 0x10B, 0x120, 0x128, 0x161, 0x1A1, 0x220, 0x221, 0x227, 0x260, 0x261, 0x2A1, 0x361, 0x3A7, 0x3B6` | **Read-only.** Firmware never transmits BSI-owned cyclic IDs (such as `0x221`). |
| **2. Engine Gateway (via BSI)** | `0x0B6` (`50 ms`), `0x161` (`DLC 7`), `0x168`, `0x1A8` | **Read-only.** Guard `0xFF`/`0xFFFF` uncalculated sentinels when engine is off. |
| **3. Dual-Zone HVAC ECU** | `0x1D0` (`DLC 7` demand), `0x1E3` (`DLC 7` status), `0x12D` | `0x1E3` is sole UI authority; `0x12D B6[6]` is fallback latched rear defrost. |
| **4. Door Modules (L / R)** | `0x24C` (`DLC 5`), `0x28C` (`DLC 5`) | `B4[5]` heated-mirror status feeds passive DPF regeneration detection (`psa_dpf_periodic_100ms()`). |
| **5. Blaupunkt RD4 Radio** | `0x165` (`DLC 4`), `0x1A5, 0x1E5, 0x225, 0x265, 0x2A5, 0x0A4, 0x125, 0x325, 0x365, 0x3A5` | `0x165` owns `present`/`sleep`/`power_status`/`source_mode` with a `3.0 s` disconnect watchdog (`psa_on_rd4_disconnect()`). |
| **6. Factory MFD (`EMF-C` / `RT4`)** | `0x0DF, 0x15B, 0x167, 0x1ED, 0x3F6, 0x525` | **MDF Exclusion Rule:** All 6 IDs are registered in `s_psa_rules[]` ([profile_psa.c](../../../src/profiles/profile_psa.c)) -> `psa_decode_mdf_presence_profile()`. Observing any of the 6 frames latches `psa_car_config_is_mdf_present() == true` and immediately halts Virtual MFD periodic/downlink TX. |
| **7. Parking Aid (`AAS`)** | `0x0E1` (`DLC >= 6`) | Decoded via RT4 ROM curves in `psa_radar_process_can_0x0e1()` (`0x260` is BSI profiles on CAN2004, never radar). |
| **8. Tire Pressure (`DSG`)** | `0x1E1` (status), `0x3A1` (direct `0.05 Bar`) | Two-tier hybrid decoder (`psa_tpms_decode_frame()`): upgrades seamlessly when `0x3A1` is equipped. |
| **9. CD Changer / JBL Amp** | `0x3A6`, `0x1A0` (CDC); `0x1E5` (JBL DSP) | Isolated by `0x165` `source_mode` (`0x31` CDC vs `0x20` internal CD). |

### Derived Ignition, Economy Mode & Battery-Sleep Safety

`psa_update_derived_power_state()` in [profile_psa.c](../../../src/profiles/profile_psa.c) computes `state->ignition_state` (`OFF`, `ACC`, `ON`), which gates **both** `GPIO_PIN_HEADUNIT_POWER` (`ACC`) and all Virtual MFD periodic CAN TX:

1. **Economy Mode Override (`0x036 B2[7]`):** Forces `VEHICLE_IGNITION_OFF` immediately so the Head Unit shuts down and zero Virtual MFD frames keep the BSI awake.
2. **Ignition `+APC` (`0x0F6` primary / `0x036` fallback):** Forces `VEHICLE_IGNITION_ON` regardless of RD4 radio state.
3. **Parked RD4 Accessory Mode (`VEHICLE_IGNITION_ACC`):** Latches `ACC` while ignition is OFF **only** after observing RD4 present and idle (`s_rd4_seen_idle == true`) followed by a rising power-knob edge, clearing immediately on ignition falling edge, RD4 power-off/sleep, or `3.0 s` `0x165` timeout.

---

## 3. Master Hiworld Command Implementation Matrix (`s_psa_rules[]` <-> UART)

Status legend: **Verified** = implemented in C99 + covered by Unity tests; **Partial** = uplink or core path active with optional equipment items pending; **Unscheduled** = equipment absent on target CAN2004 407 or superseded by another opcode.

### 3.1 Uplink Commands (CAN Box -> Android Head Unit)

| Status | `CMD` | `LEN` | Function | Source CAN IDs | Decoder & Builder Functions |
| :---: | :---: | :---: | :--- | :--- | :--- |
| **Verified** | `0x11` | `0x0A` | Stalk keys, stalk tips & SAS trajectory | `0x21F`, `0x221`, `0x10B`, `0x0F6` | `psa_decode_stalk_0x21f()`, `psa_stalk_process_tip_0x221()`, `psa_decode_steering_angle_0x10b_profile()` -> `hiworld_send_wheel_key()`, `hiworld_send_steering_angle()` |
| **Verified** | `0x12` | `0x0A` | Doors, trunk & body status | `0x220` | `psa_doors_process_can_0x220()` -> `hiworld_send_doors()`, `build_hiworld_doors_state()` |
| **Verified** | `0x13` | `0x0B` | Instantaneous fuel & range | `0x221` | `psa_trip_process_can_0x221()` -> `build_hiworld_trip_instant()` |
| **Verified** | `0x14` | `0x07` | Trip Computer Page 1 | `0x2A1` | `psa_trip_process_can_0x2a1()` -> `build_hiworld_trip1()` |
| **Verified** | `0x15` | `0x07` | Trip Computer Page 2 | `0x261` | `psa_trip_process_can_0x261()` -> `build_hiworld_trip2()` |
| **Verified** | `0x18` | `0x06` | TPMS discrete wheel warnings | `0x1E1`, `0x3A1` | `psa_tpms_decode_frame()` -> `build_hiworld_tpms_discrete()` |
| **Verified** | `0x1A` | `0x0C` | OEM-layout speed (`0.1 km/h`), SAS, RPM & flags | `0x0B6`, `0x0F6`, `0x10B`, `0x128` | `psa_engine_process_can_0x0b6()` -> `build_hiworld_telemetry_1a()` |
| **Verified** | `0x21` | `0x02` | RD4 center console fascia keys | `0x3E5` | `psa_decode_console_0x3e5()` -> `hiworld_send_panel_key()` |
| **Verified** | `0x31` | `0x0C` | Dual-zone HVAC & ambient temp | `0x1E3`, `0x227`, `0x12D`, `0x0F6` | `psa_hvac_process_can_0x1e3()`, `psa_hvac_process_can_0x227()` -> `hiworld_send_climate()` |
| **Verified** | `0x41` | `0x0C` | Front & rear 8-zone parking radar | `0x0E1` | `psa_radar_process_can_0x0e1()` -> `build_hiworld_radar()` |
| **Verified** | `0x42` | `0x02`/`0x18` | Legacy sparse vehicle alerts (opt-in) | `0x1A1`, `0x120` | `psa_decode_alert_message_0x1a1()` -> `hiworld_send_alert_single()` |
| **Verified** | `0x56` | `0x09` | RD4 / JBL volume HUD & DSP equalizer | `0x1A5`, `0x1E5` | `psa_decode_rd4_volume_0x1a5()`, `psa_decode_rd4_audio_settings_0x1e5()` -> `build_hiworld_audio_settings()` |
| **Verified** | `0x66` | `0x06` | TPMS numeric pressures (`0.1 Bar`) | `0x3A1`, `0x1E1` | `psa_tpms_process_can_0x3a1()`, `psa_tpms_process_can_0x1e1()` -> `build_hiworld_tpms_numeric()` |
| **Verified** | `0x71`/`0x72` | `0x02`/`0x08` | BSI personalization capability masks | `0x361` / Fixed | `psa_car_config_get_feature_enables()` -> `hiworld_send_feature_enables()` |
| **Verified** | `0x76`/`0x79` | `0x02`/`0x08` | Central Convenience States 1 & 2 | `0x260`, `0x361`, `0x036` | `psa_decode_config_0x260()` -> `build_hiworld_central_state1()`, `build_hiworld_central_state2()` |
| **Verified** | `0x84` | `0x0E` | RD4 tuner band, freq, flags & 8-char PS | `0x165`, `0x225`, `0x265`, `0x2A5` | `psa_rd4_decode_frame()` -> `build_hiworld_radio_state()` |
| **Verified** | `0x85` | `0x0D`/`0x31` | RD4 6-preset freqs & ISO-TP station names | `0x225`, `0x125` | `psa_rd4_process_can_0x125()` -> `build_hiworld_radio_preset_freqs()`, `build_hiworld_radio_preset_names()` |
| **Verified** | `0x86` | `1..64` | ISO-TP RDS RadioText marquee | `0x0A4` | `psa_rd4_process_can_0x0a4()` -> `build_hiworld_radio_text()` |
| **Verified** | `0x97` | `0x0B` | Internal CD & 6-disc CDC playback state | `0x325`, `0x365`, `0x3A5`, `0x3A6` | `psa_rd4_process_can_0x3a5()`, `psa_rd4_process_can_0x3a6()` -> `build_hiworld_media_state()` |
| **Verified** | `0x98`/`0x99` | Var | ISO-TP CD-Text active track & 4-row list | `0x0A4`, `0x125` | `psa_rd4_extract_cd_text_field()` -> `build_hiworld_cd_text()`, `build_hiworld_cd_list_row()` |
| **Verified** | `0xC1` | `0x03` | System measurement units (`km/h`, `L/100km`, `C`) | Fixed | `hiworld_connection.c` |
| **Verified** | `0xD1` | `4..52` | Reconstructable delta CAN sniffer batches | All RX/TX IDs | `can_sniffer_poll_10ms()` -> `hiworld_send_sniffer_packet()` |
| **Verified** | `0xEA` | `0x05`/Var | Extended 15-bit PSA alerts, CHECK & DPF | `0x1A1`, `0x120`, `0x227`/`0x24C` | `build_hiworld_alert_single()`, `build_hiworld_alerts_summary()` |
| **Verified** | `0xEB` | `0x10` | Extended fluids, temps, fuel L/% & service km | `0x0B6`, `0x0F6`, `0x161`, `0x221`, `0x3A7` | `psa_bsi_process_can_0x161()`, `psa_maint_process_can_0x3a7()` -> `build_hiworld_telemetry_eb()` |
| **Verified** | `0xF0`/`0xFF` | Var/`0x01` | Version string report & `1 Hz` heartbeat/ACK | Link layer | [hiworld_connection.c](../../../src/protocols/hiworld_connection.c), [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c) |
| **Partial** | `0x81`/`0x82` | `0x0A` | Speed limiter & cruise memory presets (`M1..M5`) | `0x1A8` / `0x39B` | `psa_decode_cruise_0x1a8()` (equipment-gated) |
| **Unscheduled** | `0x22`, `0x7D`, `0x8C`, `0xC2` | Var | Fascia rotary delta (covered by `0x56`), TPMS learn uplink, cluster clock echo | — | Superseded by active opcodes on CAN2004 407 |

### 3.2 Downlink Commands (Android Head Unit -> CAN Box -> Comfort CAN)

| Status | `CMD` | Function | Target CAN TX | Handler Function |
| :---: | :---: | :--- | :--- | :--- |
| **Verified** | `0x0F` / `0x6A` | Query RD4 radio state / single or full 25-record state sweep | None (UART burst) | `handle_hiworld_query()` in [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c) |
| **Verified** | `0x1B` | Trip 1 (`0x80`) or Trip 2 (`0x40`) reset | `0x167` (`2.0 s` @ `10 Hz`) | `psa_car_config_set_trip_reset()` in [psa_407_car_config.c](../../../src/profiles/psa_407_car_config.c) |
| **Verified** | `0x24` / `0x30` / `0x94` | Car model select (`0x22` = 407), version query, link ping | None | `hiworld_conn_handle_packet()` in [hiworld_connection.c](../../../src/protocols/hiworld_connection.c) |
| **Verified** | `0x2F` | Diagnostic alert journal query | UART `0xEA`/`0x42` replay | `can_router_query_alert_journal()` in [can_router.c](../../../src/core/can_router.c) |
| **Verified** | `0x3B` | Touchscreen A/C compressor (`0x02`) & Mono/Dual (`0x0F`) toggle | `0x1ED` (when Virtual MFD) | `psa_clim_send_1ed()` in [psa_407_car_config.c](../../../src/profiles/psa_407_car_config.c) |
| **Verified** | `0x71` / `0x7B` / `0x7D` | BSI personalization writes (DRL, FMH, rear wiper, unlock, ambiance) & `0x7D 25 01` injection unlock | `0x15B` (`500 ms`, `5.0 s` commit window) | `psa_car_config_apply_downlink()` in [psa_407_car_config.c](../../../src/profiles/psa_407_car_config.c) |
| **Verified** | `0xA1` / `0xAD` / `0xF1` | Host audio state sync, closed-loop RD4 AUX1/Tuner/CD source routing & RD4 seek/preset control | `0x21F` (gated on `radio.present`) | `psa_source_arbiter.c`, [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c) |
| **Verified** | `0xCB` | Android GPS date & time synchronization | `0x228` / `0x3F6` | [hiworld_connection.c](../../../src/protocols/hiworld_connection.c), [psa_407_car_config.c](../../../src/profiles/psa_407_car_config.c) |
| **Verified** | `0xD0` / `0xE0` | Delta CAN sniffer start/stop (`<= 30 s`) & NUC131 IAP firmware upgrade trigger | None (sniffer / reset) | `can_sniffer_start()`, [hiworld_iap_nuc131.c](../../../src/nuc131_hiworld_bootloader/hiworld_iap_nuc131.c) |
| **Unscheduled** | `0x79`, `0x8C`, `0xE1`/`0xE4` | Navigation arrows / ID3 text to physical `EMF-C` (`0x3B6`) & V6 AMVAR sport toggle | — | Not used when Android replaces factory display |

---

## 4. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/peugeot_407/bsi_workbench.py](../../../tools/peugeot_407/bsi_workbench.py) | Modular physical Peugeot 407 BSI + SLCAN (`can0`) verification suite across subsystems |
| [tools/peugeot_407/hil_preinstall.py](../../../tools/peugeot_407/hil_preinstall.py) | 8-scenario pre-car NUC131 Hardware-in-the-Loop safety, sleep, and bus-silence gate |
| [tools/peugeot_407/rd4_workbench.py](../../../tools/peugeot_407/rd4_workbench.py) | Live Blaupunkt RD4 tuner, CD, ISO-TP text, and Source Arbiter bench verifier |
| [tools/peugeot_407/hvac_workbench.py](../../../tools/peugeot_407/hvac_workbench.py) | Dual-zone HVAC, blower bar, and latched rear defrost bench verifier |
| [tools/peugeot_407/hiworld_hu_emulator.py](../../../tools/peugeot_407/hiworld_hu_emulator.py) | Injects `radar`, `doors`, and `tpms` Hiworld packets directly into an Android Head Unit |
| [tools/peugeot_407/extract_alert_log.py](../../../tools/peugeot_407/extract_alert_log.py) | Decodes `0x120`, `0x1A1`, `0x42`, and `0xEA` alert sequences from `dump_*.log` against [alerts-0x1A1.csv](alerts-0x1A1.csv) |
