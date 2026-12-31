# Peugeot 407 BSI Personalization, Virtual MFD & Clock Sync

This document specifies how OpenCanbox Core manages **BSI Profile 1 Personalization** (`0x361`, `0x260` <-> `0x15B`), **Dual-Posture Virtual MFD Emulation vs Physical EMF-C Exclusion** (`0x0DF`, `0x15B`, `0x167`, `0x1ED`, `0x3F6`, `0x525`), and **Android GPS Date/Time Synchronization** (`Cmd 0xCB` -> `0x228`).

* **L2 Implementation:** [psa_407_car_config.c](../../../src/profiles/psa_407_car_config.c), [profile_psa.c](../../../src/profiles/profile_psa.c)
* **L3/L5 Routing & Builders:** [can_router.c](../../../src/core/can_router.c), [hiworld_connection.c](../../../src/protocols/hiworld_connection.c), [hiworld_psa_builders.c](../../../src/protocols/hiworld_psa_builders.c), [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c)
* **Unity Tests:** [test_407_car_config.c](../../../test/test_protocol_parser/test_407_car_config.c), [test_hiworld_parser.c](../../../test/test_protocol_parser/test_hiworld_parser.c)

---

## 1. Dual-Posture MFD Architecture & 6-ID Exclusion Guard

When the factory Peugeot 407 center screen (`EMF-C` / `RT4` / `RT5`) is removed to install an Android Head Unit, the BSI loses its supervisory partner and rejects EEPROM personalization writes unless `0x167` is maintained at `10 Hz`. Conversely, if the user retains the factory screen alongside the CAN box, transmitting any MFD frame causes CAN bit-arbitration collisions.

```mermaid
stateDiagram-v2
    [*] --> VirtualMFD: Boot (s_last_mdf_seen_ms == 0)
    VirtualMFD --> CompanionPassive: Any RX on 0x0DF, 0x15B, 0x167, 0x1ED, 0x3F6, 0x525
    CompanionPassive --> CompanionPassive: Refresh 3,000 ms timer (psa_car_config_notify_mdf_seen)
    CompanionPassive --> VirtualMFD: > 3,000 ms without physical MFD frames
```

### Virtual MFD Periodic Schedule (`psa_car_config_periodic_100ms()`)

All 6 MFD CAN IDs remain registered in `s_psa_rules[]` ([profile_psa.c](../../../src/profiles/profile_psa.c)) so the `256-byte` `O(1)` router filter never drops physical MFD traffic. Firmware transmits the frames below **strictly when `!psa_car_config_is_mdf_present()` AND `state->ignition_state` is `VEHICLE_IGNITION_ON` or `VEHICLE_IGNITION_ACC`** (never in `OFF` or Economy Mode):

| CAN ID | DLC | Period | Virtual MFD Payload & BSI Role | Generator Function |
| :---: | :---: | :---: | :--- | :--- |
| `0x167` | `8` | `100 ms` (`10 Hz`) | `[page_mask, reset_mask, 0xFF, 0xFF, 0x7F, 0xFF, 0x00, 0x00]` (canonical idle `08 06 FF FF 7F FF 00 00` / active mask). **Mandatory `10 Hz` BSI supervision heartbeat** enabling `0x15B` EEPROM commits and `2.0 s` trip resets. | `psa_car_config_send_0x167()` |
| `0x0DF` | `3` | `500 ms` (`2 Hz`) | `10 00 50` idle; `10 00 70` (`B2[5] = 0x20`) while RD4 `0x1E5` audio DSP menu (`active_mode >= 2`) is open. Keeps HVAC `0x1E3` and RD4 menu sessions alive. | `psa_car_config_send_0x0df()` |
| `0x1ED` | `1` | `500 ms` (`2 Hz`) | `[s_mdf_1ed_state]` (`Bit 3` = `AC_OFF`, `Bit 4` = `DUAL`). Touchscreen climate A/C & Mono/Dual demand (see [hvac-climate.md](hvac-climate.md)). | `psa_clim_send_1ed()` |
| `0x15B` | `8` | `500 ms` (`2 Hz`) | Cold-boot sentinel `07 00 00 00 00 00 00 00` (`B0[2] = 1` read-only) until first valid `0x260` Profile 1 arrives; thereafter `01 <B1..B7>` tracking or committing Profile 1 settings. | `psa_car_config_periodic_100ms()`, `psa_car_config_apply_downlink()` |
| `0x525` | `8` | `1,000 ms` (`1 Hz`) | `05 00 01 00 00 00 00 00` Virtual MFD diagnostic presence frame. | `psa_car_config_periodic_100ms()` |
| `0x3F6` | `7` | `1,000 ms` (`1 Hz`) | `00 00 <rolling_cnt> 00 00 C0 01` MFD clock/trip supervisory counter. | `psa_car_config_periodic_100ms()` |

---

## 2. BSI Equipment Masks (`0x361`) & Profile 1 Status (`0x260`)

### Equipment Availability (`0x361` DLC 6 -> Hiworld `Cmd 0x71` & `Cmd 0x72`)

`0x361` reports **telecoded menu availability** (not current toggle states). `psa_decode_config_0x361()` maps `0x361` into `Cmd 0x71` (`LEN 2`: `B0` Ambiance `0x80`, AAS `0x20`, DRL `0x04`, FMH `0x03`; `B1` Rear Wiper `0x80`, Auto Lock `0x20`, Selective Unlock `0x08`) and `Cmd 0x72` (`LEN 8`: `B0` Boot Lock `0x80`, Directional Xenon `0x40`, TPMS `0x02`, Profile `0x01`; `B1 = 0x04` Dimmer; `B3` Auto Lights `0x10`; `B5 = 0x02` Zone Sync).
* **RT4 `INHIB_CHGT_PROFIL` Rule (`0x361 B0[3]` / `0x08`):** Gates **Driver Profile Switch (`0x7D 0x0B`) only** — individual setting toggles on Profile 1 remain writable.

### Confirmed Profile 1 Settings (`0x260` DLC 8 -> Hiworld `Cmd 0x76` & `Cmd 0x79`)

`psa_car_config_update_from_bsi()` and `psa_decode_config_0x260()` accept `0x260` **strictly when `(B0 & 0x07) == 0x01`** (`B0[2] == 0` valid, `B0[1:0] == 1` Profile 1) and set `cfg->active_profile_id = 1`. [can_router.c](../../../src/core/can_router.c) suppresses `dirty.config` (`0x76`/`0x79`) while `active_profile_id == 0` so early `0x036` dimmer frames at cold boot never emit an all-zero `0x76 00 00` packet.

| Setting | `0x260` / `0x15B` Bitfield | Uplink `Cmd 0x76` (`LEN 2`) / `Cmd 0x79` (`LEN 8`) | Downlink Write (`psa_car_config_apply_downlink()`) |
| :--- | :--- | :--- | :--- |
| **Selective Door Unlock** | `B1[7]` (`0x80`) | `0x76 D1[3]` (`0x08`) | `Cmd 0x7B`, `ID 0x04`, `val 0/1` |
| **Boot Permanent Lock** | `B1[5]` (`0x20`) | `0x79 D0[7]` (`0x80`) | `Cmd 0x7D`, `ID 0x01`, `val 0/1` |
| **Auto Door Lock Driving** | `B1[4]` (`0x10`) | `0x76 D1[5]` (`0x20`) | `Cmd 0x7B`, `ID 0x0C`, `val 0/1` |
| **Directional Headlights** | `B2[7]` (`0x80`) | `0x79 D0[6]` (`0x40`) & `D6[3]` (`0x08`) | `Cmd 0x7B ID 0x26` or `Cmd 0x7D ID 0x02` |
| **Follow-Me-Home Delay** | `B2[5]` (`0x20` en) + `B2[3:0]` (`1`=15s, `2`=30s, `3`=45s, `4`=60s) | `0x76 D1[1:0]` (`0`=Off, `1`=15s, `2`=30s, `3`=60s) | `Cmd 0x7B`, `ID 0x06`, `val 0..3` -> writes `0x00`, `0x21`, `0x22`, `0x24` (`B2 & ~0x2F`) |
| **Automatic Headlights** | `B2[4]` (`0x10`) | `0x76 D0[4]` (`0x10`) & `0x79 D3[4]` (`0x10`) | `Cmd 0x7D`, `ID 0x17`, `val 0/1` |
| **Ambiance Lighting** | `B3[7]` (`0x80`, 1-bit toggle; **never** touch `B2`) | `0x76 D0[3]` (`0x08`) | `Cmd 0x7B`, `ID 0x0A`, `val 0/!=0` |
| **Daytime Running Lights** | `B3[6]` (`0x40`) | `0x76 D1[2]` (`0x04`) | `Cmd 0x7B`, `ID 0x05`, `val 0/1` |
| **Parking Radar (`AAS`)** | `B5[7:6]` (`0xC0` visual + audible) | `0x76 D0[6]` (`0x40`) | `Cmd 0x7B`, `ID 0x0B`, `val 0/1` |
| **Rear Wiper in Reverse** | `B5[4]` (`0x10`) | `0x76 D1[7]` (`0x80`) | `Cmd 0x7B`, `ID 0x01`, `val 0/1` |
| **Cluster Dimmer & Sync** | `0x036 B3[3:0]` (`0..15`); `!climate.dual_mode` | `0x79 D2 = (dimmer << 2)`; `0x79 D6[1]` (`0x02` Mono) | `Cmd 0x7D`, `ID 0x24` -> `0x1ED` Mono/Dual; `ID 0x0B` -> `0x15B B0 = 0x05/0x06` profile switch |

### `5.0 s` Closed-Loop BSI EEPROM Commit & Rollback Window

When a `0x7B`/`0x7D` downlink modifies `s_desired_15b_raw` (`B0 = 0x01`), `s_downlink_pending_ticks` arms for **`50 x 100 ms = 5.0 s`** (accommodating physical BSI `selective_unlock` commit latencies up to `3.46 s` with pure `0x167` @ `10 Hz` + `0x15B` @ `500 ms` — no `0x0DF`/`0x3E5` menu handshake required). Once `0x260` echoes matching bytes, `s_downlink_pending_ticks` clears to `0`; if the BSI rejects a non-telecoded option and `5.0 s` expires, `psa_car_config_periodic_100ms()` rolls `s_desired_15b_raw` back to `s_bsi_profile1_raw` and pushes a corrective `0x76`/`0x79` update to the Head Unit.

---

## 3. System Units & GPS Clock Synchronization (`Cmd 0xC1` & `Cmd 0xCB` -> `0x228`)

* **Units Broadcast (`Cmd 0xC1`, `LEN 3`):** Emitted during handshake discovery (`hiworld_conn_send_feature_enables()` in [hiworld_connection.c](../../../src/protocols/hiworld_connection.c)) reporting metric PSA defaults (`0x28, 0x20, 0x00`: `km`, `L/100km`, `deg C`).
* **GPS Date & Time Downlink (`Cmd 0xCB`, `LEN >= 6` -> CAN `0x228`, `DLC 8`):** When the bus is awake (`!can_router_is_bus_sleeping()`), `hiworld_conn_handle_packet()` translates Android `[Year_offset_2000, Month, Day, Hour, Minute, Format]` into Comfort CAN **`0x228`**: `B0 = Hour`, `B1 = Minute`, `B2 = Day`, `B3 = Month`, `B4 = Year_from_2000`, `B5..B7 = 0x00`.

---

## 4. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/peugeot_407/bsi_workbench.py](../../../tools/peugeot_407/bsi_workbench.py) | End-to-end physical BSI `0x260`/`0x361` <-> `0x15B` + `0x167` (`10 Hz`) EEPROM commit and MDF exclusion verifier |
| [tools/peugeot_407/hil_preinstall.py](../../../tools/peugeot_407/hil_preinstall.py) | Verifies cold-boot `0x15B = 07 00..00` hold, Economy Mode TX cutoff, and physical MFD auto-companion silence |
| [tools/analysis/diff_canbox_frames.py](../../../tools/analysis/diff_canbox_frames.py) | Compares `0x71`, `0x72`, `0x76`, and `0x79` payloads against commercial OEM Hiworld captures |
| [tools/build/code_map.py](../../../tools/build/code_map.py) | Locates `0x260`, `0x361`, `0x15B`, `0x167`, `0x0DF`, `0x228`, `0x76`, `0x79`, `0x7B`, `0x7D`, and `0xCB` across C and test files |
