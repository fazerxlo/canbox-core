# Universal 5-Layer C99 Framework & Adding New Vehicles

OpenCanbox Core decouples vehicle CAN reverse-engineering from both MCU silicon (`NUC131`, `STM32`, `ESP32`, `Linux`) and aftermarket Head Unit UART dialects (`Hiworld`, `Raise`, `Bagoo`). Adding a new vehicle requires writing only a **Layer 2 Vehicle Profile**; adding a new Head Unit brand requires writing only a **Layer 4/5 Protocol Adapter**.

---

## 1. Five-Layer Dataflow & Module Map

```mermaid
flowchart TD
    subgraph L1["L1: Hardware Abstraction (include/hal/ & src/hal/)"]
        CAN["hal_can.h (ISR -> SPSC ring_buffer_t)"]
        UART["hal_uart.h (38,400 / 115,200 8N1)"]
        GPIO["hal_gpio.h (ACC, ILL, REV, CAN_STBY)"]
        SYS["hal_system.h (1 ms tick, Deep Sleep, IAP reset)"]
    end

    subgraph L2["L2: Vehicle Profiles (include/core/vehicle_profile.h & src/profiles/)"]
        RULES["profile_can_rule_t[] (Declarative CAN ID -> Decoder Table)"]
        DEC["Normalized Unpackers (Big/Little-Endian -> vehicle_state_t)"]
        ARB["Downlink Controllers (Trip Reset, Config TX, Source Arbiter)"]
    end

    subgraph L3["L3: Router & State Cache (include/core/can_router.h & src/core/can_router.c)"]
        MASK["256-Byte O(1) CAN ID Bitmask (.rodata in single-profile builds)"]
        STATE["vehicle_state_t + router_sent_shadow_t Delta Cache"]
        SCHED["10 ms Fast Poll + 100 ms Rate Limiter + 60 s Full Resync"]
        SNIFF["can_sniffer.c (Optional Delta CAN Sniffer)"]
    end

    subgraph L4L5["L4/L5: Protocol Vtable & Wire Builders (include/protocols/ & src/protocols/)"]
        VT["hu_protocol_driver_t Vtable (hu_protocol.c)"]
        BLD["Wire Framing & Checksum Builders (hiworld_*, raise_*, proto_bagoo*)"]
    end

    CAN --> MASK --> RULES --> DEC --> STATE
    STATE --> SCHED --> VT --> BLD --> UART
    STATE -.-> GPIO
    UART --> BLD --> ARB --> CAN
```

| Layer | Contract Headers | Core Implementation Files | Responsibility |
| :--- | :--- | :--- | :--- |
| **L1: HAL** | [hal_can.h](../../include/hal/hal_can.h), [hal_uart.h](../../include/hal/hal_uart.h), [hal_gpio.h](../../include/hal/hal_gpio.h), [hal_system.h](../../include/hal/hal_system.h) | `src/hal/hal_{native,nuc131,stm32,esp32}/` | Vendor register isolation, non-blocking ISR SPSC queues, fail-silent CAN startup, and silicon deep power-down. Zero MCU headers may appear outside `src/hal/`. |
| **L2: Profile** | [vehicle_profile.h](../../include/core/vehicle_profile.h), [peugeot_407.h](../../include/profiles/peugeot_407.h) | [vehicle_profile.c](../../src/core/vehicle_profile.c), [profile_psa.c](../../src/profiles/profile_psa.c), `src/profiles/psa_407_*.c`, [profile_vag.c](../../src/profiles/profile_vag.c) | Maps raw `can_frame_t` IDs via `profile_can_rule_t[]` into normalized SI/logical fields on `vehicle_state_t`, and translates normalized downlink hooks into vehicle CAN TX frames. |
| **L3: Router** | [canbox_config.h](../../include/core/canbox_config.h), [can_router.h](../../include/core/can_router.h), [can_sniffer.h](../../include/core/can_sniffer.h) | [can_router.c](../../src/core/can_router.c), [ring_buffer.c](../../src/core/ring_buffer.c), [can_sniffer.c](../../src/core/can_sniffer.c) | `O(1)` 11-bit CAN ID pre-filtering, `vehicle_state_t` ownership, `dirty.*` / `router_sent_shadow_t` delta detection, UART bandwidth throttling, GPIO synthesis, and sleep supervision. |
| **L4: Vtable** | [hu_protocol.h](../../include/protocols/hu_protocol.h), [hu_protocol_driver.h](../../include/protocols/hu_protocol_driver.h) | [hu_protocol.c](../../src/protocols/hu_protocol.c) | Dispatches semantic events (`hu_protocol_send_climate()`, `hu_protocol_send_doors()`, etc.) to the active Head Unit driver without leaking wire framing into L2/L3. |
| **L5: Wire** | [hiworld_psa_builders.h](../../include/protocols/hiworld_psa_builders.h), [raise_psa_builders.h](../../include/protocols/raise_psa_builders.h), [canbox_parser.h](../../include/protocols/canbox_parser.h) | [proto_hiworld_adapter.c](../../src/protocols/proto_hiworld_adapter.c), [hiworld_psa_builders.c](../../src/protocols/hiworld_psa_builders.c), [proto_raise_adapter.c](../../src/protocols/proto_raise_adapter.c), [proto_bagoo_adapter.c](../../src/protocols/proto_bagoo_adapter.c) | Byte-level UART packet framing, checksum verification, handshake state machines, and downlink command parsing. |

---

## 2. Non-Negotiable Engineering Invariants

1. **Pure C99, Zero Heap & Non-Blocking Superloop:** All code compiles under `-std=c99 -Wall -Wextra -Werror` with zero `malloc`/`calloc`/`free` and **no `hal_delay_ms()`** inside L2–L5. Sub-100 ms state machines run from `can_router_poll_10ms(now_ms)` in [can_router.c](../../src/core/can_router.c) using wrap-safe signed subtraction `(int32_t)(now_ms - due_ms) >= 0` and explicit `bool` validity latches (`s_has_*_rx`) rather than `now == 0` sentinels.
2. **Lock-Free SPSC Queues & Bounds-Checked Endian Unpacking:** ISR-to-main communication uses power-of-two `ring_buffer_t` ([ring_buffer.c](../../src/core/ring_buffer.c)) with zero RTOS/mutex dependencies. Every L2 decoder validates `frame->dlc` before indexing `frame->data[]`, uses explicit `read_be16()` / `read_le16()` helpers, and filters hardware sentinels (`0xFF`, `0xFFFF`, offline bit patterns) instead of synthesizing fake normal values.
3. **8 KB SRAM Discipline:** Stack buffers must stay `<= 128 B`, large lookup tables must be `static const` (Flash `.rodata`), and `raise_nuc131` static `.data + .bss` must remain `<= 6,400 B` (enforced by [verify_all.sh](../../tools/build/verify_all.sh)).
4. **Single-Authority Signal Ownership:** When multiple CAN frames carry overlapping vehicle hints (for example ignition, defrost, or audio mode), designate a single primary authority CAN ID and gate fallback frames strictly behind a presence latch so periodic secondary frames never cause UI oscillation.
5. **Comfort Bus & Starter-Battery Safety:** Never transmit periodic emulated ECU frames when derived `state->ignition_state` is `VEHICLE_IGNITION_OFF`, and always honor `hal_can_is_silent()` until valid bus traffic proves baud-rate and bus activity.

---

## 3. UART Bandwidth & Dispatch Classes (`38,400 8N1`)

At `38,400 8N1` (`~3,840 B/s` raw capacity), forwarding cyclic CAN traffic unfiltered would saturate the serial link. [can_router.c](../../src/core/can_router.c) categorizes state updates into four deterministic tiers:

| Tier | Latency / Rate Cap | Representative Subsystems | Router Mechanism |
| :--- | :---: | :--- | :--- |
| **Immediate Edge** | `0 ms` (on delta) | SWC/Stalk/Panel keys, Doors, Reverse/Radar, Alerts, Audio/DSP | `dirty.*` flags + `router_sent_shadow_t` comparison in `can_router_process()` |
| **Fast Telemetry** | `<= 10 Hz` (`100 ms`) | Steering Angle (SAS in reverse), Speed, RPM | Rate-limited in `can_router_periodic_100ms()` |
| **State-Cached** | `<= 2 Hz` (on delta) | Dual-Zone HVAC, Trip Computer, TPMS, BSI Config | Shadow delta check + cooldown timer |
| **Link Supervision** | `1 Hz` / `60 s` | Heartbeat ping (`1 Hz`), full state resync (`60 s` & handshake) | Periodic scheduler in `can_router_periodic_100ms()` |

---

## 4. Six-Step Guide: Adding a New Vehicle Profile

Follow this checklist when adding a new vehicle platform (for example `CANBOX_PROFILE_RENAULT_CAN` or expanding `CANBOX_PROFILE_VAG_PQ35`):

1. **Register Compile-Time & Runtime Profile IDs:**
   - Add `CANBOX_PROFILE_<CAR>` and `CANBOX_HAS_PROFILE_<CAR>` macros in [canbox_config.h](../../include/core/canbox_config.h).
   - Ensure a matching enum exists in `vehicle_profile_id_t` ([vehicle_profile.h](../../include/core/vehicle_profile.h)) and register its `vehicle_profile_t` descriptor in [vehicle_profile.c](../../src/core/vehicle_profile.c).
2. **Audit `vehicle_state_t` Normalization:**
   - Inspect [can_router.h](../../include/core/can_router.h) and reuse existing normalized structs (`vehicle_doors_t`, `vehicle_climate_t`, `vehicle_wheel_t`, `vehicle_radar_t`, `vehicle_trip_t`, `vehicle_tpms_t`). Add new fields only when genuinely absent, keeping struct alignment compact for the `8 KB` SRAM budget.
3. **Implement L2 Decoders & Declarative Rule Table:**
   - Create `src/profiles/profile_<car>.c` (and subsystem files `src/profiles/<car>_*.c` if needed) and register new `.c` files in [src/CMakeLists.txt](../../src/CMakeLists.txt).
   - Populate `static const profile_can_rule_t s_<car>_rules[]` mapping each 11-bit CAN ID to its `profile_can_decoder_t` handler. `can_router.c` automatically compiles this table into the `256-byte` `O(1)` CAN ID filter bitmask.
4. **Wire Optional Downlink & Lifecycle Hooks:**
   - Populate `.init`, `.on_bus_sleep` (resetting edge/presence latches on sleep), `.reset_trip`, `.query_alerts`, and `.set_car_config` on `vehicle_profile_t` as supported by the vehicle bus.
5. **Verify Protocol Mapping (L4/L5):**
   - Existing `hu_protocol_send_*()` hooks in [hu_protocol.c](../../src/protocols/hu_protocol.c) work out of the box for standard domains (SWC, doors, speed, SAS, radar, climate). Add car-specific config mappings in `src/protocols/*_car_mapping.c` only if OEM Head Unit menus use vehicle-specific setting IDs.
6. **Add Unity Unit & Integration Tests + Gate Check:**
   - Add deterministic frame-to-UART tests under [test/test_protocol_parser/](../../test/test_protocol_parser/) (resetting any static latches in `setUp()` inside [test_protocol_parser.c](../../test/test_protocol_parser/test_protocol_parser.c) and [test_integration.c](../../test/test_integration/test_integration.c)).
   - Run `./tools/build/test_fast.sh` during iteration and `./tools/build/verify_all.sh` once at completion to confirm all host suites and MCU SRAM budgets pass.

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/build/code_map.py](../../tools/build/code_map.py) | Maps CAN IDs, UART opcodes, and C symbols to exact file and line spans across all 5 layers |
| [tools/build/test_fast.sh](../../tools/build/test_fast.sh) | Fast host Unity unit and integration test runner |
| [tools/build/verify_all.sh](../../tools/build/verify_all.sh) | Full multi-target compile, test, and NUC131 `8 KB` SRAM budget gate |
| [tools/analysis/analyze_can_state_changes.py](../../tools/analysis/analyze_can_state_changes.py) | Discovers candidate CAN IDs and bitfield transitions from raw vehicle logs when authoring a new profile |
| [tools/bench/vcan_replay.py](../../tools/bench/vcan_replay.py) | Replays captured vehicle CSV logs into `vcan0` against the new profile |
