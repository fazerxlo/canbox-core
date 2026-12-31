# Peugeot 407 RD4 Audio, ISO-TP Media Text, Source Arbiter & JBL DSP

This document specifies the Peugeot 407 audio and infotainment integration when pairing an Android Head Unit with a retained factory **Blaupunkt RD4** head unit and optional **JBL Digital Sound Processor (`DSP`)** amplifier: **RD4 State Authority & `3.0 s` Disconnect Watchdog** (`0x165`), **Tuner, CD, 6-Disc CDC & ISO-TP RDS/CD-Text** (`0x225`, `0x265`, `0x2A5`, `0x0A4`/`0x09F`, `0x125`/`0x11F`, `0x325`–`0x3A6` -> `0x84`–`0x86`, `0x97`–`0x99`), **Closed-Loop `0x21F` AUX Source Arbiter** (`psa_source_arbiter.c`), and **RD4 / JBL Volume & Equalizer HUD** (`0x1A5`, `0x1E5` -> `0x56`).

* **L2 Decoders & Arbiter:** [psa_407_rd4_audio.c](../../../src/profiles/psa_407_rd4_audio.c), [psa_source_arbiter.c](../../../src/profiles/psa_source_arbiter.c), [profile_psa.c](../../../src/profiles/profile_psa.c)
* **L4/L5 Wire Builders:** [hiworld_psa_builders.c](../../../src/protocols/hiworld_psa_builders.c), [proto_hiworld_adapter.c](../../../src/protocols/proto_hiworld_adapter.c)
* **Unity Tests:** [test_407_rd4_media.c](../../../test/test_protocol_parser/test_407_rd4_media.c), [test_407_source_arbiter.c](../../../test/test_protocol_parser/test_407_source_arbiter.c)

---

## 1. RD4 `0x165` Authority, Sub-Frame Isolation & `3.0 s` Watchdog

1. **`0x165` Sole Power & Source Authority (`psa_rd4_process_can_0x165()`):**
   - Owns `radio->present`, `radio->sleep` (`(B0 & 0xC0) == 0`), `radio->power_status` (`0` = Off, `1` = Playing, `2` = Seeking, `3` = Transition Mute `B0=0x48` + `B1=0xC0/0xD0` up to `1.0 s`), and `radio->source_mode` (`B2[7:4]`: `0x1` -> `band < 0x20` Tuner, `0x2` -> `0x20` Internal CD, `0x3` -> `0x31` CDC, `0x4` -> `0x40` AUX1, `0x5` -> `0x41` AUX2, Off -> `0xFF`). Warm-reset `00 00 00 00` frames are ignored.
   - Sub-frames (`0x225`, `0x265`, `0x2A5`, `0x0A4`, `0x125`, `0x325`–`0x3A6`) update cached metadata **without** powering the radio ON or overwriting `source_mode >= 0x20`.
2. **`3.0 s` Disconnect Watchdog (`psa_on_rd4_disconnect()`):**
   - If `3,000 ms` elapse without `0x165` while the Comfort bus is awake, [can_router.c](../../../src/core/can_router.c) clears `radio.present = false`, resets `psa_rd4_reset_isotp()`, aborts `psa_source_arbiter_abort_on_rd4_disconnect()` to `SRC_SYNC_IDLE`, and drops `s_rd4_seen_idle` / `VEHICLE_IGNITION_ACC`.
   - **TX Gate:** Every RD4 CAN TX (`0x09F`, `0x11F`, `0x21F`) checks `radio.present && !can_router_is_bus_sleeping()`. ISO-TP Flow Control (`0x09F`/`0x11F`) additionally yields whenever `psa_car_config_is_mdf_present()` is `true`.

---

## 2. Tuner, ISO-TP RDS/CD-Text & CD/CDC Telemetry

### Comfort CAN Audio Frames -> Hiworld Uplinks

| CAN ID | Role & Sub-Frame Isolation Rules (`psa_407_rd4_audio.c`) | Hiworld Uplink Packet (`hiworld_psa_builders.c`) |
| :---: | :--- | :--- |
| `0x225` / `0x265` / `0x2A5` | `0x225`: band (`FM1`/`FM2`/`FMAST`/`AM`), frequency (`(raw * 5 + 5000) / 10` in `0.1 MHz` FM or `kHz` AM), preset slot `1..6`, RDS/SCAN flags. **`0x265` Authority:** When `0x265` is present (`s_have_0x265`), it owns `TA` (`0x80`) and Stereo `ST` (`0x40`); `0x225 B0[2]` is `TA` fallback only. `0x2A5`: 8-char ASCII RDS PS name. | **`Cmd 0x84` (`LEN 14`, `build_hiworld_radio_state()`):** `D0` band or `source_mode` (`0x20`/`0x31`/`0x40`), `D1..D2` freq LE (`0` when `>= 0x20`), `D3` preset, `D4` indicators, `D5` `power_status`, `D6..D13` 8-byte space-padded PS name. |
| `0x125` (`FC 0x11F`) | ISO-TP First/Consecutive reassembly (`psa_rd4_send_isotp_fc()` sends `30 00 0A` on `0x11F`). Prefix `0x70` = 4-row CD-Text track list; tuner mode = 6x8-char preset station names (`psa_rd4_process_can_0x125_media()`). | **`Cmd 0x85` (`build_hiworld_radio_preset_freqs()` `LEN 13` + `build_hiworld_radio_preset_names()` `LEN 49`)** or **`Cmd 0x99` (`LEN 6..46`, `build_hiworld_cd_list_row()`):** `row_index 0..3`, active highlight (`0x01`) & batch-end (`0x02`) flags. |
| `0x0A4` (`FC 0x09F`) | ISO-TP reassembly (`FC` on `0x09F`). Strips RDS header (`10 00 00 00`, up to `64` chars) in Tuner mode; parses `0x20` prefix Artist/Title (`<= 20 B` each) in CD mode (`psa_rd4_process_can_0x0a4_media()`). | **`Cmd 0x86` (`LEN 1..64`, `build_hiworld_radio_text()`)** for RDS RadioText marquee; **`Cmd 0x98` (`LEN 4..44`, `build_hiworld_cd_text()`)** for length-prefixed CD-Text Artist & Title. |
| `0x325` / `0x365` / `0x3A5` | **Internal CD** (isolated to `source_mode == 0x20` / `0x30`): `0x325` tray/loading status, `0x365` total tracks & disc format, `0x3A5` active track, elapsed `min:sec`, repeat/random/intro flags. | **`Cmd 0x97` (`LEN 0x0B`, `build_hiworld_media_state()`):** `D0` active disc, `D1` loaded mask, `D2` format, `D3..D4` track LE16, `D5..D6` `min:sec`, `D7` play modes, `D8` status. |
| `0x3A6` | **External 6-Disc CDC** (isolated to `source_mode == 0x31`): active disc `1..6`, loaded slot mask, track, `min:sec`, and play status (`psa_rd4_process_can_0x3a6()`). | **`Cmd 0x97` (`LEN 0x0B`):** Same unified media packet as internal CD. |

---

## 3. Closed-Loop RD4 AUX Source Arbiter & Downlink Controls

Because the RD4 lacks a direct CAN "select source X" command, [psa_source_arbiter.c](../../../src/profiles/psa_source_arbiter.c) drives the RD4's cyclic `SRC` ring (`Tuner -> Internal CD -> AUX1`) in closed loop by injecting virtual `0x21F` stalk `SRC` pulses (`B0 = 0x02`) and verifying feedback on `0x165`:

```mermaid
stateDiagram-v2
    [*] --> SRC_SYNC_IDLE
    SRC_SYNC_IDLE --> SRC_SYNC_WAIT_CONFIRM: Cmd 0xAD target != actual_rd4_source (pulse 0x21F SRC)
    SRC_SYNC_WAIT_CONFIRM --> SRC_SYNC_IDLE: 0x165 reaches target_source (settle guard)
    SRC_SYNC_WAIT_CONFIRM --> SRC_SYNC_SEEKING: Intermediate source (e.g. CD/AUX step) or 350 ms retry
    SRC_SYNC_SEEKING --> SRC_SYNC_WAIT_CONFIRM: Next non-blocking 0x21F SRC pulse
    SRC_SYNC_IDLE --> SRC_SYNC_PHYSICAL_DEBOUNCE: Physical user SRC button / override latches user_override_non_hu
```

* **Physical User Override Protection:** If the driver manually switches the RD4 to `TUNER` or `CD` via the physical fascia/stalk, `user_override_non_hu` blocks periodic Android `0xAD 02 01` ("audio start") heartbeats from yanking the RD4 back to `AUX1` until an explicit `0xAD 03 <src>` user selection or `0xAD 02 00` stop arrives.
* **Non-Blocking Poll Timers (`psa_source_arbiter_poll()`):** Stalk key press/release durations, `350 ms` confirm timeouts, post-target settle guards, and shortest-path rotary preset stepping (`psa_source_arbiter_select_preset()` across the 6-preset ring) run strictly off `can_router_poll_10ms(now_ms)`.

### Audio Downlink Commands (`proto_hiworld_adapter.c` -> `psa_source_arbiter.c`)

| Downlink `CMD` | Payload & Trigger | Firmware Action & Coexistence Guards |
| :---: | :--- | :--- |
| `0x0F` | Radio UI resume query (`LEN 1`) | Immediately pushes `0x84`, `0x85`, `0x56` (plus `0x97`/`0x98` if `source_mode >= 0x20`) and triggers `psa_source_arbiter_trigger_station_list()` rotary scroll to populate RD4 preset names. |
| `0xA1` | `00 01 ...` Host audio sync | Replies with `0x84`/`0x85` **only** when RD4 is actively in Tuner mode (`source_mode < 0x20 && power_status != 0`) and not mid-switch, preventing `0x84 <-> 0xA1` feedback loops. |
| `0xAD` | `02 01` (HU Audio Start), `02 00` (Stop), `03 01` (Tuner), `03 02` (CD), `03 03`/`04` (AUX1) | `psa_source_arbiter_handle_hu_cmd()` routes RD4 audio source in closed loop (`03 02` also re-pushes cached `0x98` CD-Text). |
| `0xF1` / `0xA2` / `0xA4` | `0xF1`: `01/03/05/11` Prev, `02/04/06/10` Next, `07 <1..6>` Preset, `09` Band, `12` Play/Pause | `psa_source_arbiter_handle_f1_cmd()` pulses `0x21F` (`0x40` Prev, `0x80` Next, `0x02` Src, `0x0C` Mute, or rotary steps `1..6`). `0xA2`/`0xA4` additionally require `is_injection_allowed()`. |
| `0x21` | Simulated stalk (`0x01..0x12`) or fascia (`MENU`/`OK`/`ESC`/arrows) key | `psa_source_arbiter_handle_downlink_key()` (gated by `is_injection_allowed()`): stalk codes pulse `0x21F`; `0x3E5` fascia frames transmit **only** when `psa_car_config_is_mdf_present()` is `true` (`2.0 s` auto-release). |

---

## 4. RD4 Volume & JBL Amplifier DSP (`0x1A5` & `0x1E5` -> `Cmd 0x56`)

1. **Master Volume & Knob Rotation (`0x1A5` DLC >= 1, `psa_decode_rd4_volume_0x1a5()`):**
   - `B0[4:0]` = volume `0..30` (transient `0x00` rejected when previous volume `> 2`).
   - `B0[7:5]`: `0x00` = knob actively rotating (`active_mode = 1` opens Android Volume OSD), `0x80` = Muted (`is_muted = true`, `active_mode = 1`), `0xE0` = stationary (`active_mode` returns `1 -> 0` to dismiss OSD while preserving `>= 2` DSP menu modes).
2. **Audio Settings & JBL DSP Menu (`0x1E5` DLC >= 7, `psa_decode_rd4_audio_settings_0x1e5()`):**
   - Balance (`B0`), Fader (`B1`), Bass (`B2`), and Treble (`B4`) map `(raw & 0x7F) - 63 + 9` clamped to `0..18` (`9` = center `0 dB`). `B5[6]` = Loudness, `(B5 & 0x07) == 0x07` = Speed-dependent volume, `B6 & 0xBF` = EQ preset (`0x07` Classical=`1`, `0x0B` Jazz=`2`, `0x0F` Pop-Rock=`3`, `0x13` Vocals=`4`, `0x17` Techno=`5`).
   - High-bit edit flags (`B2[7]` Bass=`2`, `B4[7]` Treble=`3`, `B0[7]` Bal=`4`, `B1[7]` Fad=`5`, `B5[7]` Loud=`6`, `B5[4]` SpeedVol=`7`, `B6[6]` EQ=`8`) drive `active_mode` and set Virtual MFD `0x0DF B2[5] = 0x20` (`10 00 70`) while open.
3. **Hiworld `Cmd 0x56` (`LEN 0x08`, `build_hiworld_audio_settings()`):** `D0 = (is_muted ? 0x80 : 0) | (active_mode & 0x0F)`, `D1` bass, `D2` treble, `D3` balance, `D4` fader, `D5` `eq_preset`, `D6 = (loudness ? 0x10 : 0) | (speed_volume ? 0x01 : 0)`, `D7` `master_volume`.

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/peugeot_407/rd4_workbench.py](../../../tools/peugeot_407/rd4_workbench.py) | Validates RD4 tuner/CD/CDC decoding, `0x09F`/`0x11F` ISO-TP text reassembly, and closed-loop `0xAD` Source Arbiter switching |
| [tools/peugeot_407/hil_preinstall.py](../../../tools/peugeot_407/hil_preinstall.py) | Tests `3.0 s` RD4 disconnect watchdog, cold-plug `s_rd4_seen_idle` ACC guard, and physical MFD `0x09F`/`0x11F` yield |
| [tools/analysis/triage_canbox_log.py](../../../tools/analysis/triage_canbox_log.py) | Traces `0x165` source transitions against `0x21F` arbiter pulses and `0x84`/`0x97`/`0x56` UART frames in `dump_*.log` |
| [tools/build/code_map.py](../../../tools/build/code_map.py) | Locates `0x165`, `0x1A5`, `0x1E5`, `0x0A4`, `0x125`, `0x3A5`, `0x56`, `0x84`, `0x97`, and `0xAD` across C and test files |
