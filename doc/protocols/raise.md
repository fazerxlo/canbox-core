# Raise (`RZC` / `0x2E`) Head Unit Serial Protocol

Raise (`RZC` / `RZ-PSA15`, `0x2E` sync byte) is the secondary Head Unit wire protocol implemented in Layer 4/5 ([proto_raise.h](../../src/protocols/proto_raise.h), [proto_raise.c](../../src/protocols/proto_raise.c), [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c), [raise_car_mapping.c](../../src/protocols/raise_car_mapping.c), [raise_psa_builders.c](../../src/protocols/raise_psa_builders.c)). Select it at compile time with `-DCANBOX_PROTOCOL=CANBOX_PROTO_RAISE` (or `CANBOX_PROTOCOL_ALL` on host builds in [canbox_config.h](../../include/core/canbox_config.h)).

> [!NOTE]
> Physical **Raise `RZ-PSA15` (`NUC131`)** hardware boxes flashed with OpenCanbox Core typically run `CANBOX_PROTO_HIWORLD` (`raise_nuc131` target in [platformio.ini](../../platformio.ini)) because the Hiworld Android app stack exposes richer PSA CAN2004 menus, RD4 CD/RDS text, JBL DSP, and 15-bit diagnostic journals. Enable `CANBOX_PROTO_RAISE` only when pairing with an Android Head Unit locked to a Raise (`RZC`) MCU profile.

---

## 1. Physical Layer, Wire Framing & Checksum

* **UART Line Parameters:** `38,400 bps`, `8N1`, no flow control (`3.3V` / `5V`-tolerant TTL on standard 16-pin / 20-pin aftermarket CAN harnesses).
* **Byte Order Note:** Unlike Hiworld (`0x5A 0xA5 <LEN> <CMD>`), Raise places **`CMD` before `LEN`** (`0x2E <CMD> <LEN>`) and uses a bitwise one's-complement checksum (`^ 0xFF`).

| Byte Offset | Field | Width | Value / Rule | Implementation |
| :---: | :--- | :---: | :--- | :--- |
| `0` | `SYNC` | `1 B` | Fixed start-of-frame `0x2E` | `RAISE_SYNC_BYTE` in [proto_raise.h](../../src/protocols/proto_raise.h) |
| `1` | `CMD` | `1 B` | Data type / command identifier | `proto_raise_feed_byte()` in [proto_raise.c](../../src/protocols/proto_raise.c) |
| `2` | `LEN` | `1 B` | Payload byte count `N` (`0..64`; total wire frame = `N + 4` bytes) | `RAISE_MAX_PAYLOAD_LEN` (`64`) in [proto_raise.h](../../src/protocols/proto_raise.h) |
| `3..N+2` | `DATA` | `N B` | Command-specific payload (`0 B` allowed) | [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c), [raise_psa_builders.c](../../src/protocols/raise_psa_builders.c) |
| `N+3` | `CS` | `1 B` | `~((CMD + LEN + sum(DATA[0..N-1])) & 0xFF) & 0xFF` (equivalent to `sum ^ 0xFF`) | `calc_checksum()`, `proto_raise_serialize()` in [proto_raise.c](../../src/protocols/proto_raise.c) |

* **Parser Recovery:** On invalid `LEN > 64` or checksum mismatch, `proto_raise_feed_byte()` checks whether the current byte is `0x2E` and transitions directly to `STATE_WAIT_CMD` so adjacent valid packets are never lost (verified in [test_raise_parser.c](../../test/test_protocol_parser/test_raise_parser.c)).

---

## 2. Uplink Command Reference (CAN Box -> Head Unit)

Active `hu_protocol_driver_t` hooks live in [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c), backed by PSA packet serializers in [raise_psa_builders.c](../../src/protocols/raise_psa_builders.c) ([raise_psa_builders.h](../../include/protocols/raise_psa_builders.h)):

| `CMD` | Domain | `LEN` | Payload Byte Layout (`D0..Dn`) | Builder / Adapter Function |
| :---: | :--- | :---: | :--- | :--- |
| `0x01` | Steering Wheel Key (Generic) | `0x02` | `D0`: Key code (`0x00` Release, `0x01` Vol+, `0x02` Vol-, `0x03` Next, `0x04` Prev, `0x05` Answer, `0x06` Hangup, `0x07` Src, `0x09` Mute, `0x42` Scroll+, `0x43` Scroll-); `D1 = 0x00` | `raise_send_wheel_key()` in [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c) |
| `0x02` | PSA Stalk & Console Key | `0x02` | `D0`: PSA Raise key ID (`0x14` Vol+, `0x15` Vol-, `0x16` Mute, `0x17` Prev, `0x18` Next, `0x11` Mode, `0x19` OK, `0x20` Dark, `0x54` Menu, `0x60` Esc); `D1`: state (`1`/`0`) | `build_raise_stalk_key()` in [raise_psa_builders.c](../../src/protocols/raise_psa_builders.c) |
| `0x18` | TPMS Discrete Alarms | `0x04` | `D0..D3`: Wheel alarm status `[FL, FR, RL, RR]` | `build_raise_tpms_discrete()` |
| `0x21` | Dual-Zone HVAC | `0x07` | `D0`: `[7]Pwr [6]AC [5]Recirc [4]AQS [3]Auto [2]Dual [0]RearDef`; `D1`: `[7]Up [6]Face [5]Down [3:0]Fan`; `D2..D3`: Driver/Pass raw temp; `D4`: `[7]MaxDef [3]ACMax`; `D5 = 0`; `D6`: Pass airflow bits `[7:5]` | `build_raise_hvac_packet()` |
| `0x24` | Basic Door Status | `0x01` | `D0`: `[7]Hood [6]Trunk [3]RR [2]RL [1]Pass [0]Driver` | `raise_send_doors()` in [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c) |
| `0x26` | Steering Angle (Adapter) | `0x02` | `D0..D1`: Signed 16-bit steering angle (Little-Endian) | `raise_send_telemetry()` in [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c) |
| `0x29` | Steering Angle (PSA SAS) | `0x02` | `D0..D1`: Signed `int16_t` angle in `0.1 deg` (Little-Endian) | `build_raise_steering_angle()` |
| `0x30` | Front Parking Radar | `0x04` | `D0 = 0x00` flag; `D1..D3`: `[FL, FC, FR]` distance zones | `build_raise_front_radar()`, `raise_send_radar()` |
| `0x32` | Rear / Combined Radar | `0x07` | `D0 = 0x00` flag; `D1..D3`: `[RL, RC, RR]`; `D4..D6`: `[FL, FC, FR]` | `build_raise_rear_radar()`, `raise_send_radar()` |
| `0x33` | Instantaneous Trip | `0x06` | `D0..D1`: Instant fuel (`0.1 L/100km` BE); `D2..D3`: Range (`km` BE); `D4..D5`: Dest distance (`km` BE) | `build_raise_instant_fuel()` |
| `0x34` | Trip Computer Page 1 | `0x06` | `D0..D1`: Avg fuel (`0.1 L/100km` BE); `D2..D3`: Avg speed (`km/h` BE); `D4..D5`: Distance (`0.1 km` BE) | `build_raise_trip1()` |
| `0x35` | Trip Computer Page 2 | `0x06` | Same 6-byte Big-Endian layout as `Cmd 0x34` for Trip 2 | `build_raise_trip2()` |
| `0x36` | Outside Temperature | `0x01` | `D0`: Encoded ambient temperature byte | `build_raise_outside_temp()` |
| `0x38` | Extended Doors & Body | `0x08` | `D0`: `[7]Drv [6]Pass [5]RL [4]RR [3]Trunk [2]Hood`; `D1`: `[0]Handbrake`; `D2..D7`: BSI setting flags / reserved | `build_raise_doors()` |
| `0x40` | Reverse Camera Trigger | `0x01` | `D0`: `0x80` = Reverse active, `0x00` = Forward/Neutral | `build_raise_reverse_state()`, `raise_send_reverse()` |
| `0x54` | CD / Changer Status | `0x07` | `D0 = 0x02` (CD mode), `D1` disc, `D2` track, `D3` total tracks, `D4` min, `D5` sec, `D6` play flags | `build_raise_cd_changer()` |
| `0x55` | RDS Station Name | `0x08` | `D0..D7`: 8-character space-padded ASCII RDS PS name | `build_raise_rds_name()` |
| `0x56` | JBL Amplifier / DSP | `0x08` | `D0 = 0`, `D1` bass, `D2` treble, `D3` bal, `D4` fad, `D5` EQ (`0..7`), `D6` `[4]Loudness | [3:0]SpeedVol`, `D7` master vol (`0..31`) | `build_raise_amplifier()` |
| `0x66` | TPMS Numeric Pressures | `0x06` | `D0 = 0x01` (live), `D1..D4`: `[FL, FR, RL, RR]` in `0.1 Bar`, `D5 = 0x00` (Bar unit) | `build_raise_tpms_numeric()` |
| `0x68` | TPMS Temps & Alarms | `0x08` | `D0..D3`: `[FL..RR]` temp (`deg C + 40`, clamped `0..255`); `D4..D7`: per-wheel alarm codes | `build_raise_tpms_temp_alarms()` |
| `0x70` | ADAS Status | `0x06` | `D0` blind-spot (`0x80`), `D1` fatigue (`0x80`), `D2` lane state, `D3` TSR speed limit, `D4` ESP (`0x01`), `D5` AEB level | `build_raise_adas()` |
| `0x71` | Stop & Start Timer | `0x05` | `D0`: active (`0x01`/`0x00`); `D1..D4`: `uint32_t` cumulative stop seconds (Big-Endian) | `build_raise_start_stop()` |
| `0x72` | Cruise Memory Presets | `0x07` | `D0` active, `D1` target speed (`km/h`), `D2..D6`: 5 memory slots `M1..M5` | `build_raise_cruise_memory()` |
| `0x7F` | Version / Heartbeat | `0x05`/`0x01` | Replies `"SW001"` (`5 B`) to `0x7F` query; `raise_send_heartbeat()` emits `2E 7F 01 00 7F` | `on_raise_packet_received()`, `raise_send_heartbeat()` |

---

## 3. Downlink Control Reference (Head Unit -> CAN Box)

Downlink packets parsed by `on_raise_packet_received()` in [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c):

| `CMD` | Function | `LEN` | Payload & Firmware Action | Target Handler |
| :---: | :--- | :---: | :--- | :--- |
| `0x7F` | Firmware Version Query | `0x00`/`0x01` | Immediately echoes `2E 7F 05 'S' 'W' '0' '0' '1' <CS>` | `on_raise_packet_received()` in [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c) |
| `0x82` | Trip Computer Reset | `0x01` | `D0 = 0x41` resets Trip 1 (`can_router_reset_trip(1)`); `D0 = 0x22` resets Trip 2 (`can_router_reset_trip(2)`) -> emits `2.0 s` `0x167` reset burst on PSA Comfort CAN | `can_router_reset_trip()` in [can_router.c](../../src/core/can_router.c) |
| `0x8A` | BSI Vehicle Setting Write | `>= 0x02` | `D0 = param_id`, `D1 = value` -> forwards to `can_router_set_car_config(0x8A, D0, D1)` | `psa_set_car_config()` in [profile_psa.c](../../src/profiles/profile_psa.c) |
| `0xCA` | Brand & Car Model Select | `>= 0x02` | `D0 = Brand`, `D1 = Model` (for example PSA Peugeot 407 in [raise_car_mapping.c](../../src/protocols/raise_car_mapping.c)) -> activates profile and replies `2E CA 03 <Brand> <Model> 01 <CS>` | `raise_car_mapping_get_profile()` in [raise_car_mapping.c](../../src/protocols/raise_car_mapping.c) |

### Hiworld vs Raise Wire Comparison Summary

| Property | Hiworld (`CANBOX_PROTO_HIWORLD`) | Raise (`CANBOX_PROTO_RAISE`) |
| :--- | :--- | :--- |
| **Header & Order** | `0x5A 0xA5 <LEN> <CMD> <DATA...>` | `0x2E <CMD> <LEN> <DATA...>` |
| **Checksum Formula** | `((LEN + CMD + sum(DATA)) - 1) & 0xFF` | `((CMD + LEN + sum(DATA)) ^ 0xFF) & 0xFF` |
| **Downlink ACK** | Universal `5A A5 01 FF <RxCmd> <CS>` | Selective (`0xCA` echoes `[Brand, Model, 0x01]`; `0x7F` echoes `"SW001"`) |
| **Unit Test Suite** | [test_hiworld_parser.c](../../test/test_protocol_parser/test_hiworld_parser.c) | [test_raise_parser.c](../../test/test_protocol_parser/test_raise_parser.c) |

---

## 4. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/bench/probe_canbox_uart.py](../../tools/bench/probe_canbox_uart.py) | Auto-detects Raise `0x2E` framing and queries `Cmd 0x7F` firmware version on physical boxes |
| [tools/bench/svt_oem_preflight.py](../../tools/bench/svt_oem_preflight.py) | Validates `can0` + `/dev/ttyRealCanbox` readiness before running OEM Raise or Hiworld SVT suites |
| [tools/analysis/diff_canbox_frames.py](../../tools/analysis/diff_canbox_frames.py) | Compares captured OEM UART frames against OpenCanbox Core output |
| [tools/analysis/triage_svt_failures.py](../../tools/analysis/triage_svt_failures.py) | Audits SVT `report.md`, `can.log`, and `uart.jsonl` across Raise, Hiworld, and OpenCanbox runs |
| [tools/build/test_fast.sh](../../tools/build/test_fast.sh) | Executes host Unity parser and builder assertions (`test_raise_parser.c`) |
