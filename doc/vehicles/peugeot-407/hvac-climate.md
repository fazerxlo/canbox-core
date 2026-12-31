# Peugeot 407 Dual-Zone Climate Control (HVAC)

This document specifies the Peugeot 407 Dual-Zone Climate Control (`CLIMAV`) subsystem across Comfort CAN (`125 kbps`) and Hiworld UART (`Cmd 0x31` uplink / `Cmd 0x3B` downlink), including single-authority status arbitration, latched rear defrost detection, and Virtual MFD `0x1ED` touchscreen overrides.

* **L2 Decoders & Downlink:** [psa_407_hvac_body.c](../../../src/profiles/psa_407_hvac_body.c), [psa_407_car_config.c](../../../src/profiles/psa_407_car_config.c)
* **L4/L5 Wire Builders:** [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c), [raise_psa_builders.c](../../../src/protocols/raise_psa_builders.c)
* **Unity Tests:** [test_407_swc_hvac_radar.c](../../../test/test_protocol_parser/test_407_swc_hvac_radar.c), [test_407_car_config.c](../../../test/test_protocol_parser/test_407_car_config.c)

---

## 1. Single-Authority Multi-Frame HVAC Architecture

On the Peugeot 407, five Comfort CAN frames carry climate-related signals. Mixing fascia button demand frames (`0x1D0`) with Climate ECU display status frames (`0x1E3`) causes UI oscillations in Economy Mode or on test benches. OpenCanbox Core enforces strict RT4 SW 8.31 (`mmi_airc.out`) signal isolation in `psa_hvac_decode_frame()`:

| CAN ID | DLC / Period | Physical Sender | Authority Role in OpenCanbox Core | Handler Function |
| :---: | :---: | :--- | :--- | :--- |
| `0x1E3` | `7` / `200 ms` | Climate ECU (`MSG_ETAT_CLIMAV_EMF`) | **Sole authority** for all climate display fields (`power_on`, `ac_on`, `auto_mode`, `dual_mode`, `recirculate`, `aqs_auto`, `front_max_defrost`, L/R temperatures, L/R airflow, `fan_speed`). | `psa_hvac_process_can_0x1e3()` |
| `0x227` | `>= 2` / `500 ms` | BSI Switch Bank LEDs | **Primary authority** for latched `rear_defrost` (`B1[2]` / `0x04`); latches `s_have_rear_defrost_227 = true`. | `psa_hvac_process_can_0x227()` |
| `0x12D` | `>= 7` / `500 ms` | BSI Climate Loop Status | **Fallback authority** for latched `rear_defrost` (`B6[6]` / `0x40`) used only when `0x227` has not been seen; also feeds DPF relay tracking. | `psa_hvac_process_can_0x12d()` |
| `0x1D0` | `7` / `200 ms` | Fascia Climate Panel (`MSG_CDE_CLIMAV`) | **Ignored for live UI state** (`psa_hvac_process_can_0x1d0()` is an intentional no-op; `B0[6]` and `0x1E3 B1[3]` are `~210–930 ms` momentary toggle pulses, not latched heater state). | `psa_hvac_process_can_0x1d0()` |
| `0x24C` / `0x28C` | `>= 5` / `100 ms` | Left / Right Door ECUs | `B4[5]` (`0x20`) heated-mirror power feed read passively for silent DPF regeneration detection (`psa_hvac_get_dpf_signals()`). | `psa_hvac_decode_frame()` |
| `0x0F6` | `8` / `500 ms` | BSI Slow Data | `B6` ambient exterior temperature (`raw * 0.5 - 40 deg C`), forwarded in `Cmd 0x31` `D11`. | `psa_bsi_process_can_0x0f6()` |

> [!NOTE]
> On a physical 407 BSI workbench, the BSI inhibits Rear Defrost and Heated Mirrors unless a running engine (`0x0B6` > `400 RPM`, e.g. `900 RPM`) and compressor authorization (`0x12D B7 = 0x80`) are present on `can0`.

---

## 2. Authoritative Climate Status Frame (`0x1E3`, DLC 7)

### Bitfield & Scaling Map (`psa_hvac_process_can_0x1e3()`)

| Byte | Bits / Mask | Signal | Decoding Rule & Edge Cases |
| :---: | :---: | :--- | :--- |
| `B0` | `Bit 7` (`0x80`) | `RECIRC_STATUS` | `1` = Cabin recirculation active (cleared when `front_max_defrost` overrides intake) |
| `B0` | `Bit 6` (`0x40`) | `AC_OFF` | **Inverted polarity:** `0` = A/C compressor authorized (`ac_on = true`), `1` = ECO / A/C OFF |
| `B0` | `Bit 5` (`0x20`) | `CLIM_OFF` | **Inverted polarity:** `0` = HVAC ON (`power_on = true`), `1` = Full HVAC OFF (`fan_speed` forced to `0`) |
| `B0` | `Bit 4` (`0x10`) | `AQS_AUTO_INTAKE` | `1` = Automatic air quality intake (`aqs_auto = true` when `recirculate == false`) |
| `B0` | `Bits 3:2` (`0x0C`) | `AUTO_BLOWER` + `HIDE_BARS` | `auto_mode = ((B0 & 0x0C) == 0x0C)` |
| `B0` | `Bit 0` (`0x01`) | `DUAL_ACTIVE` | `1` = Independent L/R zones (`dual_mode = true`), `0` = Mono / SYNC |
| `B1` | `Bit 7` (`0x80`) | `UNFROST_FRONT` | `1` = Rapid windshield demist / max defrost (`front_max_defrost = true`) |
| `B1` | `Bits 6:4` (`0x70`) | `TEMP_OFFSET` | Calibration offset (`0x3` = factory neutral); `Bit 3` (`0x08`) momentary rear defrost pulse ignored |
| `B2`, `B3` | `7:0` (`0..22`) | `DISPLAY_TEMP_L` / `R` | `peugeot_temp_map[0..22]`: `0` -> `0xFE` (`LO`), `1..5` -> `14.0..18.0 C` (`1.0 C` steps, `28..36`), `6..17` -> `18.5..24.0 C` (`0.5 C` steps, `37..48`), `18..21` -> `25.0..28.0 C` (`1.0 C` steps, `50..56`), `22` -> `0xFF` (`HI`) |
| `B4`, `B5` | `Bits 7:4` (`0xF0`) | `AIR_FLOW_L` / `R` | `psa_wind_to_hiworld[]`: `0x0` Auto -> `0`, `0x1` Windshield -> `11`, `0x2` Face -> `6`, `0x3` Floor -> `3`, `0x4` Windshield+Floor -> `12`, `0x5` Face+Floor -> `5` |
| `B6` | `Bits 3:0` (`0x0F`) | `DISPLAY_FAN_BARS` | Raw `0..7` -> `fan_speed = 1..8`; raw `>= 8` or `0x0F` (or `!power_on`) -> **`0` (OFF, never max)** |

---

## 3. Hiworld HVAC Uplink (`Cmd 0x31`, `LEN 0x0C`)

Serialized by `hiworld_send_climate()` in [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c) (state-cached dispatch capped at `<= 2 Hz` on delta, plus `60 s` / handshake resync):

| Payload Byte | Bitmask / Encoding | Source `vehicle_climate_t` Fields |
| :---: | :--- | :--- |
| `D0` | `[6]power_on (0x40) \| [5]ac_max (0x20) \| [3]auto_mode (0x08) \| [2]dual_mode (0x04) \| [0]ac_on (0x01)` | System power, A/C, Auto, and Dual/Mono flags |
| `D1` | `0x10` if `recirculate`, else `0x08` if `aqs_auto`, else `0x00` | Mutually exclusive cabin intake state |
| `D2` | `[5]rear_defrost (0x20) \| [4]front_max_defrost (0x10)` | Latched rear window heater & front max demist |
| `D3` | `0x03` | Fixed OEM auto-blower program intensity |
| `D4` | `((pass_wind_mode & 0x0F) << 4) \| (driver_wind_mode & 0x0F)` | Packed passenger (high nibble) & driver (low nibble) vent targets |
| `D5` | `fan_speed` (`0..8`) | `0` = Off, `1..8` = active blower bars |
| `D6..D7` | `temp_driver`, `temp_passenger` | `0xFE` = `LO`, `28..56` = `Temp_C * 2`, `0xFF` = `HI` |
| `D8..D10` | `0x00, 0x00, 0x00` | Rear-zone padding (unused on 407) |
| `D11` | `outdoor_temp_raw` (`0xFF` if uninitialized `0x00`) | Exterior ambient temperature byte from `0x0F6` |

*(For Raise `0x2E` `Cmd 0x21` (`LEN 0x07`) byte packing in `build_raise_hvac_packet()`, see [protocols/raise.md](../../protocols/raise.md).)*

---

## 4. Virtual MFD Climate Downlink (`Cmd 0x3B` -> CAN `0x1ED`, DLC 1)

On factory Peugeot 407 vehicles, the physical fascia controls setpoints, blower speed, vents, and recirculation directly, while **A/C Compressor Cutoff (`AC OFF`)** and **Mono / Dual Zone Sync** live inside the factory MFD (`EMF-C` / `RT4`) `CLIM` menu and are broadcast by the MFD on **`0x1ED`** (`DLC 1`, `500 ms` periodic + immediate on change):

| `Cmd 0x3B` Downlink (`D0`, `D1`) | `0x1ED B0` Bit Updated (`s_mdf_1ed_state`) | Coexistence & Cold-Boot Sync Rules (`psa_407_car_config.c`) |
| :--- | :--- | :--- |
| `D0 = 0x02` (A/C Switch), `D1 = 1` (ON) / `0` (OFF) | `Bit 3` (`0x08`): `0` = A/C ON, `1` = `AC_OFF` (ECO) | `psa_clim_sync_1ed_from_1e3()` initializes `s_mdf_1ed_state` from the first `0x1E3` frame (defaulting to Mono `Bit 4 = 0` when L/R temps & airflows match). |
| `D0 = 0x0F` (Dual/Mono), `D1 = 1` (Dual) / `0` (Mono) | `Bit 4` (`0x10`): `1` = Dual independent, `0` = Mono/Sync | **MDF Exclusion + Ignition Gate:** Periodic `psa_clim_send_1ed()` (`500 ms`) and `0x3B` downlink writes transmit **only** when `!psa_car_config_is_mdf_present()` and `state->ignition_state != VEHICLE_IGNITION_OFF`. |

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/peugeot_407/hvac_workbench.py](../../../tools/peugeot_407/hvac_workbench.py) | Sweeps `0x1E3` setpoints, blower bars (`0..7` / `0x0F`), intake modes, and `0x227`/`0x12D` latched rear defrost |
| [tools/peugeot_407/bsi_workbench.py](../../../tools/peugeot_407/bsi_workbench.py) | Runs live BSI + Climate panel scenarios with `900 RPM` (`0x0B6`) high-power consumer interlocks |
| [tools/analysis/analyze_can_state_changes.py](../../../tools/analysis/analyze_can_state_changes.py) | Streaming bitfield transition detector used to isolate momentary `0x1D0` pulses from latched `0x227`/`0x12D` flags |
| [tools/build/code_map.py](../../../tools/build/code_map.py) | Locates `0x1E3`, `0x1D0`, `0x227`, `0x12D`, `0x1ED`, `0x31`, and `0x3B` across decoders, builders, and Unity tests |
