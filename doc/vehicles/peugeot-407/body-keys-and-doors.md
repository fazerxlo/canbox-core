# Peugeot 407 Body, Keys, Doors, Steering Angle & Parking Radar

This document consolidates the four driver-control and body-perimeter subsystems on the Peugeot 407 Comfort CAN bus (`125 kbps`): **Steering Stalk & Console Keys** (`0x21F`, `0x221`, `0x3E5`), **Doors, Body & Lighting** (`0x220`, `0x036`, `0x0F6`, `0x128`), **Steering Wheel Angle Sensor (`SAS`)** (`0x10B`), and **Ultrasonic Parking Radar (`AAS`)** (`0x0E1`).

* **L2 Decoders:** [profile_psa.c](../../../src/profiles/profile_psa.c), [psa_407_hvac_body.c](../../../src/profiles/psa_407_hvac_body.c), [psa_407_telemetry.c](../../../src/profiles/psa_407_telemetry.c)
* **L4/L5 Wire Builders:** [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c), [hiworld_psa_builders.c](../../../src/protocols/hiworld_psa_builders.c), [raise_psa_builders.c](../../../src/protocols/raise_psa_builders.c)
* **Unity Tests:** [test_407_swc_hvac_radar.c](../../../test/test_protocol_parser/test_407_swc_hvac_radar.c), [test_407_trip_doors.c](../../../test/test_protocol_parser/test_407_trip_doors.c)

---

## 1. Steering Column Stalk, Stalk Tips & RD4 Fascia Keys (`Cmd 0x11` & `Cmd 0x21`)

### Multi-Frame Key Isolation Rules

1. **Dedicated Key Frames Only (`0x21F`, `0x221`, `0x3E5`):** `0x128` (`SIGNALISATION_COMBINES`) updates **only** `handbrake`, `fuel_low_warning`, and `state->lights` (`psa_decode_wheel_keys_0x128()`), never `state->wheel`, so `100 ms` cluster lamp frames cannot clear held stalk buttons. `0x167` and `0x0DF` are MFD frames, never key sources.
2. **Edge-Triggered Stalk Tips (`0x221`):** Because `0x221` repeats every `1,000 ms` for instantaneous trip telemetry, `psa_stalk_process_tip_0x221()` modifies `state->wheel` strictly on `0 -> 1` or `1 -> 0` transitions of `B0[3]` (`0x08` Trip ODB) and `B0[0]` (`0x01` Left Tip).
3. **RD4 Tuner/CD Media Key Isolation:** When `psa_source_arbiter_get_context()->actual_rd4_source` is `TUNER` or `CD`, `stalk_key_cb()` in [profile_psa.c](../../../src/profiles/profile_psa.c) suppresses forwarding `NEXT`, `PREV`, and rotary scroll to Android so physical stalk seeks control only the factory RD4 without skipping Android background tracks.
4. **Stuck-Key Safety Watchdog:** [can_router.c](../../../src/core/can_router.c) auto-releases held `0x3E5` fascia keys after `2.0 s` if a release frame is missed.

### Steering Stalk & Tip Mapping (`0x21F` DLC 3 / `0x221` DLC 7 -> Hiworld `Cmd 0x11`, `LEN 0x0A`)

`hiworld_send_wheel_key()` in [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c) emits `[0x23, 0x00, KeyCode, PressState, 0x00, 0x0A, AngleHi, AngleLo, 0x5E, 0x22]` (`KeyCode = 0x00, PressState = 0x00` on release):

| Physical Control | CAN ID & Bitfield (`psa_decode_stalk_0x21f_ex()`) | Internal `psa_stalk_key_id_t` | Hiworld `Cmd 0x11` `D2` | Raise `Cmd 0x01` / `0x02` |
| :--- | :--- | :---: | :---: | :---: |
| **Volume Up (`VOL+`)** | `0x21F B0[3]` (`0x08`, debounced against chorded Mute) | `0x14` | `0x01` | `0x01` / `0x14` |
| **Volume Down (`VOL-`)** | `0x21F B0[2]` (`0x04`, debounced against chorded Mute) | `0x15` | `0x02` | `0x02` / `0x15` |
| **Chorded Mute** | `0x21F B0[3:2] == 0x0C` (`VOL+` and `VOL-` pulled together) | `0x12` | `0x03` | `0x09` / `0x16` |
| **Source (`SRC`)** | `0x21F B0[1]` (`0x02`) | `0x11` | `0x0B` | `0x07` / `0x11` |
| **Seek Up / Next** | `0x21F B0[7]` (`0x80`) | `0x18` | `0x08` | `0x03` / `0x18` |
| **Seek Down / Prev** | `0x21F B0[6]` (`0x40`) | `0x17` | `0x09` | `0x04` / `0x17` |
| **Thumbwheel Scroll Up** | `0x21F B1` 8-bit wrap-around counter `+delta` | `0x42` | `0x12` (pulse) | `0x42` |
| **Thumbwheel Scroll Down** | `0x21F B1` 8-bit wrap-around counter `-delta` | `0x43` | `0x11` (pulse) | `0x43` |
| **Right Stalk Tip (`TRIP`)** | `0x221 B0[3]` (`0x08`, edge-triggered) | `0x07` | `0x14` | — |
| **Left Stalk Tip** | `0x221 B0[0]` (`0x01`, edge-triggered) | `0x40` | `0x40` | — |

### RD4 Center Console Fascia Keys (`0x3E5` DLC 6 -> Hiworld `Cmd 0x21`, `LEN 0x02`)

Every button on `0x3E5` occupies a 2-bit field (`!= 0` when pressed). `psa_decode_console_0x3e5_ex()` in [psa_407_hvac_body.c](../../../src/profiles/psa_407_hvac_body.c) decodes `k_console_map[]` and `hiworld_send_panel_key()` emits `[KeyID, PressState]`:

| Fascia Button | `0x3E5` Byte & Mask | Hiworld `Cmd 0x21` `D0` (`psa_panel_key_id_t`) | Fascia Button | `0x3E5` Byte & Mask | Hiworld `Cmd 0x21` `D0` (`psa_panel_key_id_t`) |
| :--- | :---: | :---: | :--- | :---: | :---: |
| **`MENU`** | `B0 & 0xC0` | `0x2E` | **`OK`** | `B2 & 0xC0` | `0x24` |
| **`TEL`** | `B0 & 0x30` | `0x2B` | **`ESC`** | `B2 & 0x30` | `0x25` |
| **`CLIM`** | `B0 & 0x03` | `0x28` | **`DARK`** | `B2 & 0x0C` | `0x07` |
| **`TRIP`** | `B1 & 0xC0` | `0x40` | **`UP` / `DOWN`** | `B5 & 0xC0` / `0x30` | `0x17` / `0x18` |
| **`AUDIO`** | `B1 & 0x03` | `0x31` | **`RIGHT` / `LEFT`** | `B5 & 0x0C` / `0x03` | `0x1A` / `0x19` |

---

## 2. Doors, Body Status, Reverse, Dimmer & Lights (`Cmd 0x12` & GPIO)

### Single-Authority Body Signal Ownership

| Normalized Signal | Authoritative CAN Source | Fallback / Excluded Frames & In-Car Notes | Decoder Function |
| :--- | :--- | :--- | :--- |
| **Door & Trunk Contacts** | `0x220 B0[7:3]` (`0x80` Driver/FL, `0x40` Pass/FR, `0x20` RL, `0x10` RR, `0x08` Trunk) | **Never** invert FL/FR polarity (verified in-car). `0x220 B0[2]` (`0x04`) is a body-bus active flag, **not** hood (`doors->hood = false`). | `psa_doors_process_can_0x220()` in [psa_407_hvac_body.c](../../../src/profiles/psa_407_hvac_body.c) |
| **Ignition `+APC` & Reverse Gear** | `0x0F6` (`DLC 8`: `B0` ignition, `B7[7]` reverse; latches `s_have_0f6 = true`) | `0x036` (`B1[7]` reverse, `B4` phase de vie) used **only** until first `0x0F6` arrives. Reverse asserts `GPIO_PIN_REVERSE_OUT` with zero latency. | `psa_decode_bsi_slow_0x0f6()`, `psa_decode_ignition_reverse_0x036()` in [profile_psa.c](../../../src/profiles/profile_psa.c) |
| **Economy Mode & Cluster Dimmer** | `0x036 B2[7]` (`0x80` Economy Mode), `B3[5]` (`0x20` ILL), `B3[3:0]` (`0..15` dimmer) | Economy Mode immediately drops `ignition_state` to `OFF` (`PA.8` LOW). `ILL` drives `GPIO_PIN_ILL_OUT`; dimmer updates `Cmd 0x79` once profile is active. | `psa_decode_ignition_reverse_0x036()` in [profile_psa.c](../../../src/profiles/profile_psa.c) |
| **Handbrake & Exterior Lamps** | `0x128 B0[5]` (`0x20` handbrake), `B0[4]` (`0x10` low fuel), `B4[7:3]` (side, dipped, high, front/rear fog) | Handbrake is **never** read from `0x036` (`B1` is `0x00` on 407) or `0x220` (`NULL` passed in `psa_doors_decode_frame()`). | `psa_decode_wheel_keys_0x128()` in [profile_psa.c](../../../src/profiles/profile_psa.c) |

### Hiworld Door & Window Packet (`Cmd 0x12`, `LEN 0x0A`)

Serialized by `hiworld_send_doors()` ([proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c)) and `build_hiworld_doors_state()` ([hiworld_psa_builders.c](../../../src/protocols/hiworld_psa_builders.c)) immediately on door delta:

| Payload Byte | Value / Bitmask | Meaning |
| :---: | :--- | :--- |
| `D0..D1` | `0x00, 0x04` | Fixed PSA `DoorWindowState` header |
| `D2` | `0x04 \| [7]Driver \| [6]Pass \| [5]RL \| [4]RR \| [3]Trunk` | `0x04` base valid flag (`all closed = 0x04`); open contacts ORed into bits `7..3` |
| `D3..D8` | `0x00` | Window / sunroof padding |
| `D9` | `0x03` | PSA 407 model subtype trailer |

---

## 3. Steering Wheel Angle Sensor (`SAS`) (`0x10B` -> `Cmd 0x11` & `Cmd 0x1A`)

The BSI routes IS-CAN steering angle (`0x305`) onto Comfort CAN **`0x10B`** (`DLC >= 4`, `100 ms`):

| `0x10B` Bytes | Signal | Scaling, Polarity & Fault Filtering (`psa_decode_steering_angle_0x10B_profile()`) |
| :---: | :--- | :--- |
| `B0..B1` | `ANGLE_VOLANT` (`int16_t` Big-Endian) | Resolution `0.1 deg`, **PSA positive = Left (CCW)**, negative = Right (CW). Sentinel `0x7FFF` = invalid (ignored). Integer degrees cached as `raw_deci_deg / 10`. |
| `B2` | Angular speed | Rotation velocity (informational) |
| `B3` | `ETAT_CAPT_VOL` | `Bit 7` (`0x80`) rotation sign; **`Bits 6:3` (`0x78`) 4-bit fault code** (reject frame iff `(B3 & 0x78) != 0`); `Bits 2:0` (`0x07` calibrated on real car, `0x00` on synthetic bench — both accepted). |

* **Hiworld Polarity Inversion:** Hiworld dynamic camera guidelines expect **negative = Left, positive = Right** (`u_angle = (uint16_t)(int16_t)(-angle_deg)`), placed Big-Endian in `Cmd 0x11` `D6..D7` (`[0x27, 0x00, KeyCode, PressState, 0x00, 0x00, AngleHi, AngleLo, 0x5E, 0x22]`, preserving any held key in `D2..D3`) and in `Cmd 0x1A` `D6..D7`. Rate-limited to `<= 10 Hz` while reversing.

---

## 4. Ultrasonic Parking Radar (`AAS`) (`0x0E1` -> `Cmd 0x41`)

On CAN2004 Peugeot 407, parking radar lives exclusively on **`0x0E1`** (`DLC >= 6`; `0x260` is BSI personalization profiles, never radar). `psa_radar_process_can_0x0e1()` in [psa_407_hvac_body.c](../../../src/profiles/psa_407_hvac_body.c) mirrors RT4 SW 8.31 `C_ParkingMMI::UpdateParkingStatus`:

| `0x0E1` Field | Bit Slice | Decoding & Audio-Assisted Corner Fallback |
| :--- | :---: | :--- |
| **Rear / Front Status** | `B0[7:5]` (Rear), `B0[4:2]` (Front) | `4` = Active, `5` = Standby, `6` = Idle/Off, `3` (Rear) / `1` (Front) = Fault. `display_active` requires `(B5 & 0x02) != 0 && (rear_active \|\| front_active)`; otherwise all 8 zones clear to `0xFF` (`PSA_RADAR_DIST_INACTIVE`, covering quiescent `FC FC FE`). |
| **Rear 3-Bit Zones** | `RL = B3[7:5]`, `RC = B3[4:2]`, `RR = B4[7:5]` | Raw `0` (closest/STOP) .. `6` (far), `7` -> `0xFF` (clear). Center (`RC`) maps to both `rear_left_center` and `rear_right_center` via `s_rom_radar_curves[8] = {0,1,2,3,4,5,6,7}`; corners (`RL`, `RR`) use `s_rom_radar_side_curves[8] = {0,2,4,5,6,6,6,7}`. |
| **Front 3-Bit Zones** | `FL = B4[4:2]`, `FC = B5[7:5]`, `FR = B5[4:2]` | Mapped via the same center/corner ROM curves when `front_active` is true; otherwise `0xFF`. |
| **Audio Pause Fallback** | `B1[7:6]` side (`1`=L, `2`=R, `3`=Both), `B1[5]` (`1`=Front), `B1[4]` beep_en, `B2[5:0]` pause (`* 8 ms`, `0x3F`=off) | When a corner beep (`spk_side == 1` or `2`) is active while that corner's visual zone still reads `0xFF`, `psa_radar_map_audio_pause()` synthesizes bar `0..6` from `B2[5:0]` so tight corner obstacles render immediately. |

* **Hiworld `Cmd 0x41` (`LEN 0x0C`, `build_hiworld_radar()`):** `D0..D3 = [RL_outer, RL_center, RR_center, RR_outer]`, `D4..D7 = [FL_outer, FL_center, FR_center, FR_outer]`, `D8..D11 = [0x01, 0x00, 0x3F, 0x05]`.
* **Head Unit Reverse Overlay Note:** Displaying the PDC overlay on an Android Head Unit requires `ACC/IGN + Reverse + Cmd 0x41` plus the physical `GPIO_PIN_REVERSE_OUT` (`BACK`) wire (or `--adb-trigger` in bench emulation).

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/peugeot_407/hiworld_hu_emulator.py](../../../tools/peugeot_407/hiworld_hu_emulator.py) | Emulates `radar` (including `--adb-trigger` reverse overlay) and `doors` packets directly to an Android Head Unit |
| [tools/peugeot_407/bsi_workbench.py](../../../tools/peugeot_407/bsi_workbench.py) | Verifies live `0x220`, `0x036`, `0x0F6`, `0x128`, `0x21F`, and `0x3E5` decoding on physical 407 BSI hardware |
| [tools/peugeot_407/hil_preinstall.py](../../../tools/peugeot_407/hil_preinstall.py) | Validates Economy Mode power-off, `ACC`/`REV`/`ILL` GPIO synthesis, and stuck-key safety timeouts on NUC131 |
| [tools/build/code_map.py](../../../tools/build/code_map.py) | Locates exact C line spans for `0x21F`, `0x3E5`, `0x220`, `0x10B`, `0x0E1`, `0x11`, `0x12`, `0x21`, and `0x41` |
