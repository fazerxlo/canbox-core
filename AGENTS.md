# AI Agent Workflow Guidelines: OpenCanbox Core

Embedded C99 CAN-to-UART bridge for **Peugeot 407 (PSA CAN2004 Comfort @ 125 kbps)** $\leftrightarrow$ **Hiworld Android HU (`0x5A 0xA5`, 38,400 8N1)**.

---

## 1. Fast-Path Token Efficiency Rules

1. **Parallel Batching & Hard 120-Line Read Cap:**
   - **NEVER** issue sequential single-tool turns when reads, greps, or edits can be batched (3–6 parallel calls/turn).
   - **NEVER** call `read_file` without `StartLine`/`EndLine` or with a span $>120$ lines on `.c`, `.h`, or `doc/**/*.md`.
   - When reading a `SKILL.md` $>120$ lines, batch parallel `1..120` + `121..240` reads in Turn 1 so late sections are never missed.
   - Never re-read identical line ranges across turns or after `/compact`; rely on `<CONTEXT_SUMMARY>` and thought cache.
   - For Python SVT suites (`svt/**/*.py`, `svt/duts/*.yaml`), batch all file locate/read operations into Turn 1 and never read `report.json` or `uart.jsonl` directly (`read_file` `report.md` lines `1..80` or run `python3 tools/analysis/triage_svt_failures.py --latest`).
2. **3-Turn Fast Path (Specs, Diagnosed Bugs & Post-`/compact`):**
   - Treat `doc/vehicles/peugeot-407/*.md`, `doc/protocols/*.md`, and user RCAs as ground truth (zero exploratory greps or subagent audits on documented bitfields).
   - **Turn 1 (Locate & Read):** Parallel batch `./tools/build/code_map.py <symbol|CAN_ID|Cmd>` (or `grep -rn "typedef struct <sym>"`), `grep -rn <fn> test/`, and surgical `read_file` spans. Never chain `find`/`grep` across turns.
   - **Turn 2 (Batch Edits):** Prefer `edit_file` over `write_file` (on files $>200$ lines). Use Python/shell one-liners via `run_command` when refactoring $3+$ files or pruning $>30\%$ of a file. Register any new `src/**/*.c` in `src/CMakeLists.txt` and reset any new `hal_*` static latches inside `setUp()` (`test_protocol_parser.c` & `test_integration.c`) in the same turn.
   - **Turn 3 (Test Fast, Gate Once):** Iterate with `./tools/build/test_fast.sh` (`WaitMsBeforeAsync=10000`) or `./tools/build/test_fast.sh -e integration_test`. Run `./tools/build/verify_all.sh` **strictly once** at task completion. Always pass `-s` to PlatformIO (`~/.platformio/penv/bin/pio run -s -e stm32_cbox`). **NEVER** run `.pio/build/native_test/program` (infinite SocketCAN daemon; unit tests live in `native_test_runner`). Skip C builds after `.md`-only edits.
3. **Capped Outputs, Safe Python One-Liners & Single-Call Log Triage:**
   - Cap all search/script outputs (`| head -n 40`, `-m 20`, `-c`) to avoid the 10 KB truncation ceiling. Never run unconstrained greps on `.log` or build dirs.
   - In `python3 -c '...'`, never nest or escape quotes (`\"`) inside f-string `{...}`; bind local variables first or use `%` / `.format()`.
   - For multi-MB logs, never `cat`/view raw files. Run `./tools/analysis/triage_canbox_log.py <dump.log>` **once** (covers CAN transitions, `[APP_UART_RX]`, `[APP_UART_TX]`, and timelines; note `[APP_UART_TX]` reflects the binary flashed at capture time) or slice $\pm 1\text{ s}$ around events.
4. **Silent Daemons & Zero Polling:**
   - Start background daemons (`openocd`, loggers) silently (`-d0` or redirect stdout/stderr to file).
   - **NEVER** poll `manage_task status` on daemons or `verify_all.sh`; stop calling tools and await reactive wakeup.
5. **HU Triage Pipeline & External Binary Audits (`research` Subagent):**
   - Trace HU events (`Cmd 0x56`, `0x84`, `0x31`) locally: (1) `doc/vehicles/peugeot-407/*.md` & `doc/protocols/hiworld.md` $\to$ (2) `src/protocols/hiworld_psa_builders.c` (`vehicle_state_t` field) $\to$ (3) `src/core/can_router.c` (`dirty.*`/heartbeat) $\to$ (4) `src/profiles/psa_407_*.c`. **NEVER** grep/decompile `../QF_Canbus_system` unless a packet is undocumented in `canbox-core`.
   - For external decompiled/ASM audits $>300$ lines (`hiworld-canbus-PSA/`, `payload.asm`, `payload.bin`, `QF_Canbus_system/`), delegate to `invoke_subagent(TypeName="research")`. Never dump `.asm` to `/tmp/*.txt` to page with `read_file`/`sed`.
6. **RT4 PowerPC / IDA / Ghidra Disassembly Rules:**
   - **Jump Tables ($4\times$ offset):** PPC `slwi r, 2` / `rlwinm` indexes 4-byte words; table offsets `0x00, 0x04, 0x08, 0x0C, 0x10` correspond to logical enums `0, 1, 2, 3, 4`.
   - **Bitfield Widths:** `Bits 7:3` = 5 bits (mask `0x1F`, $0\dots 31$). Never truncate with `& 0x07` (turns unmonitored `0x40 >> 3 = 0x08` into false normal `0x00`).
   - **Sentinels:** `Invalid / Default` values (e.g., `0x8` in bits 7:3 $\to$ raw `0x40`, or `0x10` $\to$ `0x80`) mean offline/unmonitored/fault—never decode as normal or synthesize values.
7. **Live Hardware, `can0` (`tools/bench/slcan.sh`) & 2-Turn Ablation:**
   - **Mandatory Skill:** Read [.agents/skills/debug-canbox-firmware-live/SKILL.md](.agents/skills/debug-canbox-firmware-live/SKILL.md) before any live testing across HU (`../QF_Canbus_system`), MCU (`openocd_nuc131.cfg`), and `can0` (BSI or `../simulator`).
   - **No Unapproved Resets:** **NEVER** flash/reset MCU (`openocd`/`tools/flash/nuc131_flasher.py`) or deploy/restart HU app (`build_and_deploy.sh`/`adb_upload.sh`/`am force-stop`) without explicit user approval (wipes live state).
   - **Manage `can0` Strictly via `tools/bench/slcan.sh`** (or `tools/bench/slcan.sh -k` to stop). Never run raw `slcand` or `ip link` manually.
   - **Hard 2-Turn Live Hardware Circuit Breaker:** On unexpected bench `TEC`/`LEC`, SLCAN, or SWD anomalies, run **at most 1** consolidated diagnostic check (`tools/flash/nuc131_diag.py` + `ip -s link show can0` + `ps` for competing `slcand`/`SavvyCAN`). If unresolved, **STOP immediately**, report exact register/bus evidence, and ask the user (or split Firmware vs Live-Bench into separate chats)—**NEVER** loop ad-hoc `python3 -c` sweeps.
   - **2-Turn `can0` Ablation:** When diagnosing missing-ECU frame dependencies (e.g., `0x15B`, `0x1ED`), **NEVER** run interactive one-off `python3 -c` injections across multiple turns:
     1. *Turn 1:* Run one script on `dump_*.log` to extract all CAN IDs, payloads, and exact periods (`100/200/500/1000 ms`).
     2. *Turn 2:* Run one self-contained Python ablation script on `can0` (using `can_filters=[...]`) performing automated leave-one-out/binary search and printing only the minimal winning subset.

---

## 2. Architecture, Subsystem & Spec Map

| Layer | Files | Responsibility |
| :--- | :--- | :--- |
| **L1: HAL** | `include/hal/*.h`, `src/hal/` | `hal_can`, `hal_uart`, `hal_gpio`, `hal_system`. Zero MCU headers outside `src/hal/`. |
| **L2: Profile** | `src/profiles/profile_psa.c`, `psa_407_*.c`, `psa_source_arbiter.c` | `s_psa_rules[]` table, CAN2004 decoders (`rd4_audio`, `hvac_body`, `telemetry`, `alerts`, `car_config`), Source Arbiter. |
| **L3: Router** | `include/core/canbox_config.h`, `include/core/can_router.h`, `src/core/can_router.c` | Compile-time profile/protocol/sniffer selection (`CANBOX_PROFILE`, `CANBOX_PROTOCOL`, `CANBOX_ENABLE_SNIFFER`), $O(1)$ 256-byte ID bitmask filter (in Flash `.rodata` when single-profile), `vehicle_state_t` cache, slim `router_sent_shadow_t` delta dispatch, 60s full resync. |
| **L4/L5: Proto** | `src/protocols/proto_hiworld*.c`, `hiworld_*.c` | Framing (`0x5A 0xA5 <len> <cmd> <payload> <cs>`, `cs = ((len + cmd + sum) - 1) & 0xFF`), `hiworld_psa_builders.c`, `hiworld_connection.c`. |

### Subsystem Lookup (`src/profiles/`, `test/test_protocol_parser/`, `doc/`, `tools/`)

| Subsystem | CAN IDs (RX / TX) | UART Cmds | Source & Unit Test Files | System Spec & Workbench Tools |
| :--- | :--- | :--- | :--- | :--- |
| **Keys / Stalk / Console** | `0x21F`, `0x221`, `0x3E5` | `0x11`, `0x21` | `psa_407_hvac_body.c`, `test_407_swc_hvac_radar.c` | [body-keys-and-doors.md](doc/vehicles/peugeot-407/body-keys-and-doors.md) |
| **HVAC / Climate** | `0x1E3`, `0x1D0`, `0x0F6`, `0x1ED` (TX) | `0x31`, `0x3B` | `psa_407_hvac_body.c`, `test_407_swc_hvac_radar.c` | [hvac-climate.md](doc/vehicles/peugeot-407/hvac-climate.md), `tools/peugeot_407/hvac_workbench.py` |
| **TPMS** | `0x1E1`, `0x3A1` | `0x18`, `0x66`, `0x65` | `psa_407_telemetry.c`, `test_407_tpms_extended.c` | [telemetry-tpms-and-alerts.md](doc/vehicles/peugeot-407/telemetry-tpms-and-alerts.md), `tools/peugeot_407/hiworld_hu_emulator.py` |
| **Parking Radar (AAS)** | `0x0E1` | `0x41`, `0x43` | `psa_407_hvac_body.c`, `test_407_swc_hvac_radar.c` | [body-keys-and-doors.md](doc/vehicles/peugeot-407/body-keys-and-doors.md), `tools/peugeot_407/hiworld_hu_emulator.py` |
| **Steering Angle (SAS)** | `0x10B` (`DLC 6`, real-car `B3=0x07`) | `0x11` (B6–7), `0x1A` (B6–7) | `profile_psa.c`, `test_407_swc_hvac_radar.c` | [body-keys-and-doors.md](doc/vehicles/peugeot-407/body-keys-and-doors.md) |
| **Trip Computer** | `0x2A1` (T1), `0x261` (T2), `0x221`, `0x167` (TX) | `0x13`–`0x15`, `0x1B` | `psa_407_telemetry.c`, `psa_407_car_config.c`, `test_407_trip_doors.c` | [telemetry-tpms-and-alerts.md](doc/vehicles/peugeot-407/telemetry-tpms-and-alerts.md), `tools/peugeot_407/bsi_workbench.py` |
| **Doors / Body / Speed** | `0x220`, `0x036`, `0x0F6`, `0x128`, `0x0B6` | `0x11`, `0x12`, `0x79` | `psa_407_telemetry.c`, `test_407_trip_doors.c` | [body-keys-and-doors.md](doc/vehicles/peugeot-407/body-keys-and-doors.md), `tools/peugeot_407/hiworld_hu_emulator.py` |
| **JBL Amplifier / DSP** | `0x1E5`, `0x1A5` | `0x56`, `0x86`, `0xAD` | `psa_407_rd4_audio.c`, `test_407_rd4_media.c` | [audio-rd4-jbl-mfd.md](doc/vehicles/peugeot-407/audio-rd4-jbl-mfd.md) |
| **RD4 Audio & Arbiter** | `0x165`, `0x225`, `0x265`, `0x2A5`, `0x0A4`, `0x09F`/`0x11F` (TX), `0x325`–`0x3A6` | `0x84`, `0x85`, `0x97`, `0x98`, `0x60` | `psa_407_rd4_audio.c`, `psa_source_arbiter.c`, `test_407_rd4_media.c`, `test_407_source_arbiter.c` | [audio-rd4-jbl-mfd.md](doc/vehicles/peugeot-407/audio-rd4-jbl-mfd.md), `tools/peugeot_407/rd4_workbench.py` |
| **Clock / MFD Emulation** | `0x3F6` (TX), `0x0DF` (TX), `0x167` (TX), `0x525` | `0xCB`, `0xA6`, `0x9A`, `0xCA` | `psa_407_car_config.c`, `test_407_car_config.c` | [bsi-config-and-clock.md](doc/vehicles/peugeot-407/bsi-config-and-clock.md) |
| **Car Config (BSI)** | `0x361`, `0x260`, `0x15B` (TX) | `0x71`, `0x72`, `0x76`, `0x79`, `0x7B`, `0x7D` | `psa_407_car_config.c`, `test_407_car_config.c` | [bsi-config-and-clock.md](doc/vehicles/peugeot-407/bsi-config-and-clock.md), `tools/peugeot_407/bsi_workbench.py` |
| **Alerts & Diagnostics** | `0x120`, `0x1A1` | `0x42`, `0xEA`, `0xFA` | `psa_407_alerts.c`, `test_407_alerts.c` | [telemetry-tpms-and-alerts.md](doc/vehicles/peugeot-407/telemetry-tpms-and-alerts.md), [alerts-0x1A1.csv](doc/vehicles/peugeot-407/alerts-0x1A1.csv), `tools/peugeot_407/extract_alert_log.py` |
| **CAN Sniffer** | All 407 IDs (RX / TX) | `0xD0`, `0xD1` | `can_sniffer.c`, `test_can_sniffer.c` | [hiworld.md](doc/protocols/hiworld.md), `tools/analysis/reconstruct_sniffer_dump.py` |
| **Handshake / Link / IAP** | — | `0x24`, `0x30`, `0xE0`, `0xFE`, `0xFF`, `0xF0` | `hiworld_connection.c`, `proto_hiworld.c`, `test_hiworld_parser.c` | [hiworld.md](doc/protocols/hiworld.md), [oem-canboxes-and-flashing.md](doc/hardware/oem-canboxes-and-flashing.md) |
| **OEM Diffs & Raise Proto** | All 407 IDs | All 407 Cmds | `profile_psa.c`, `hiworld_psa_builders.c`, `proto_raise*.c` | [hiworld.md](doc/protocols/hiworld.md), [raise.md](doc/protocols/raise.md), [peugeot-407/README.md](doc/vehicles/peugeot-407/README.md) |

### Key State-Machine & Timing Rules
* **RD4 (`0x165` Authority):** `0x165` owns `present`, `sleep`, `power_status`, and `source_mode` (`<0x20` Tuner, `0x20` CD, `0x31` CDC, `0x40..0x41` AUX, `0xFF` OFF). Sub-frames (`0x225`, `0x2A5`, `0x0A4`, `0x3A5`, etc.) update cached fields without powering radio ON or overwriting `source_mode >= 0x20`. `0x265` owns `TA` (`0x80`) when present (`0x225` fallback only). CD (`0x325`/`0x365`/`0x3A5`) and CDC (`0x3A6`) are isolated by `source_mode`.
* **Single-Authority Multi-Frame Isolation:**
  - **HVAC:** `0x1E3` owns climate UI fields (`B6[3:0]` blower `0..7` -> `1..8`, `>=8` / `0x0F` -> `0` OFF). Latched `rear_defrost` comes strictly from `0x227 B1[2]` (primary) / `0x12D B6[6]` (fallback); `0x1D0 B0[6]` and `0x1E3 B1[3]` are momentary pulses.
  - **Keys vs Lights:** SWC/stalk keys come strictly from edge-triggered `0x21F`/`0x221`; `0x128` updates **only** `state->lights` (B4).
  - **Body:** Once `0x0F6` is seen, it owns `ignition_on` and `reverse_gear` (`0x036` fallback only). Handbrake comes strictly from `0x128` B0[5] (`0x20`) (never `0x036` or `0x220`). `0x220` door bit mapping is verified working in-car — do not invert FL/FR polarity.
  - **BSI Personalization (`0x260`/`0x15B`):** Gate `0x260` on `(B0 & 0x07) == 0x01`, hold cold-boot `0x15B = 07 00 00 00 00 00 00 00` until first valid `0x260`, gate `dirty.config` `0x76`/`0x79` on `active_profile_id != 0` (prevents early `0x036` dimmer updates from emitting all-zero `0x76 00 00`), and keep `vehicle_profile_set_active()` idempotent when profile is unchanged.
* **Serial Dispatch Classes (38,400 baud):**
  - **Immediate (0 ms, on change):** Keys (`0x11`, `0x21`), Doors (`0x12`), Radar (`0x41`), Alerts (`0x42`, `0xEA`), Audio/DSP (`0x56`, `0x84`–`0x86`, `0x97`).
  - **Fast Telemetry ($\le 10\text{ Hz}$):** SAS (`0x11` in reverse), speed/RPM.
  - **State-Cached ($\le 2\text{ Hz}$ on change):** HVAC (`0x31`), Trip (`0x13`–`0x15`), TPMS (`0x66`).
  - **Heartbeat & Resync:** `0xFF` ping at $1\text{ Hz}$; full state resync on `0x24`/`0x30` handshake and every $60\text{ s}$.

---

## 3. Strict Engineering Boundaries

* **Pure C99, Zero Heap & Non-Blocking Timers:** `-std=c99 -Wall -Wextra -Werror`. No `malloc`/`calloc`/`free`, no blocking loops, and **no `hal_delay_ms()`** in `src/profiles/` or `src/protocols/`. Drive sub-100 ms deadlines from `can_router_poll_10ms(now_ms)` using wrap-safe `(int32_t)(now_ms - due_ms) >= 0`. Never encode "never seen" by clamping `now == 0 ? 1 : now` in `uint32_t` elapsed checks (`(uint32_t)(0 - 1)` underflows at cold boot / fast native tests); always use an explicit `bool` valid flag (`s_has_*_rx`).
* **NUC131 8 KB Physical SRAM Ceiling & Headroom:** Commercial Raise/Hiworld NUC131 MCUs have **8 KB (`8,192 B`) SRAM** (`7,936 B` usable in `ldscripts/nuc131_app.ld` after `0x20000000..0x200000FF` IAP token reserve), despite PlatformIO's board manifest reporting `16 KB`. With MCU targets in `platformio.ini` pinned via `include/core/canbox_config.h` (`CANBOX_PROFILE=CANBOX_PROFILE_PSA_407`, `CANBOX_PROTOCOL=CANBOX_PROTO_HIWORLD`, `CANBOX_ENABLE_SNIFFER=1`, `SNIFFER_MAX_IDS=48` on `PLATFORM_NUC131` vs `80` on host), current `.data + .bss` is **`~3,632 B`** (**`~4,304 B` free stack/feature headroom**; `2,688 B` reclaimed in `e377967`). Always verify real `.data + .bss <= 6,400 B` via `arm-none-eabi-size .pio/build/raise_nuc131/program` (`>= 1.5 KB` stack headroom for nested `CAN0`/`UART02` ISRs), keep stack arrays `<= 128 B`, and guard `0x20000000` IAP token writes with `#if defined(PLATFORM_NUC131) && defined(APP_BASE_OFFSET)`.
* **In-Car Comfort Bus & Battery-Sleep Safety:**
  - Gate all periodic Virtual MDF CAN TX (`0x167`, `0x0DF`, `0x1ED`, `0x15B`, `0x525`, `0x3F6`) strictly on derived `state->ignition_state` (`VEHICLE_IGNITION_ON` / `VEHICLE_IGNITION_ACC`), never raw `ignition_on || radio.power_status != 0` (prevents Economy Mode / key-off `0x167` keep-awake deadlocks).
  - **RD4 Cold-Plug & 3s Disconnect Watchdog:** Require observing RD4 present and idle (`s_rd4_seen_idle`) before a rising edge to powered latches `VEHICLE_IGNITION_ACC` (reset on `psa_init()`, `on_bus_sleep()`, and `0x165` timeout). Expire `radio.present` after `3.0 s` without `0x165` while the bus is awake—aborting `psa_source_arbiter` to `IDLE`, resetting RD4 ISO-TP contexts, and gating all RD4 CAN TX (`0x21F`, `0x09F`, `0x11F`) on `radio.present == true`.
  - **HU Disconnect & Sleep Guards:** Auto-stop `can_sniffer` on `>= 5.0 s` CAN silence or `>= 15.0 s` UART inactivity (never hold `PA8` ACC ON forever), auto-release held `0x3E5` fascia keys after `2.0 s`, and arm `PB.0` (`UART0_RXD`) falling-edge sleep wake only when `PB.0` is idle HIGH.
  - Keep all 6 MDF IDs (`0x0DF, 0x15B, 0x167, 0x1ED, 0x3F6, 0x525`) registered in `s_psa_rules[]` so `can_router_is_id_allowed()` never drops physical-MDF frames before `psa_car_config_notify_mdf_seen()`.
  - **NUC131 Comfort CAN Fail-Silent (`CAN_TEST_SILENT`), Hot-Plug & Fault Isolation:** Keep `on_can_config_callback()` a no-op once booted at `125 kbps` (`CAN0->BTIME = 0x2B97`, `SJW = 3 tq`), and never transmit BSI-owned cyclic IDs (`0x221`). Start `CAN0` (`0x40180000`) in Bosch C-CAN **Hardware Silent Mode** (`CAN_CON_TEST_Msk` + `CAN_TEST_SILENT_Msk`) on boot, wake, and `BOFF` recovery until `>= 2` valid Comfort CAN frames are received (never toggle `CAN_TEST_SILENT_Msk` mid-frame without `INIT`, and do not re-lock `SILENT` on `EPASS` since Error-Passive already suppresses Active Error Frames in hardware without inducing `Bit0Error`). Block `hal_can_send()` while silent or `PC.3 == 1`, and abort TX objects `0..5` (`hal_can_abort_pending_tx()`) on `BOFF` and deep sleep. Enforce double pin isolation (`SYS_GPD_MFP[7:6] = 0`, `PC.3 = 1`, `PD.7 = 1` recessive) in `hal_can_init()`, `Reset_Handler`, `Default_Handler`, and OpenOCD `halted`/`reset-init`. *(Note: STM32 `hal_system_stm32.c` `IWDG` cannot pause during `__WFI()` and needs periodic wake-feed + `PA11` EXTI before permanent `+12V` car use.)*
* **Lock-Free SPSC:** Power-of-two `ring_buffer_t` only; no mutexes/RTOS primitives in core.
* **Safe Unpacking:** Verify `frame->dlc` before indexing `data[]`. Use `read_be16()`/`read_le16()` (PSA CAN is Big-Endian; guard against signed-byte casts and `0xFF`/`0xFFFF` sentinels).
* **CAN2004 Ground Truth Only:** Zero unverified placeholders (radar is `0x0E1`; `0x260` is BSI profiles, not radar).
* **Modular Car ECU Matrix & Physical BSI Rules:** See [.agents/skills/test-bsi-workbench/SKILL.md](.agents/skills/test-bsi-workbench/SKILL.md) §0.1 (9 ECUs incl. **MDF Exclusion** on `0x0DF, 0x15B, 0x167, 0x1ED, 0x3F6, 0x525`). Physical BSI commits `0x15B` (`01 <B1..B7>` @ 500 ms, 5.0 s pending timeout) with pure `0x167` (`08 06 FF FF 7F FF 00 00` @ 10 Hz, no `0x0DF`/`0x3E5` menu handshake needed); bench PDC (`tools/peugeot_407/hiworld_hu_emulator.py radar`) requires `ACC/IGN + Reverse + 0x41` (`RPM > 0` optional) + `BACK` wire or `--adb-trigger`; physical bench BSI broadcasts car VIN on `0x336`/`0x3B6`/`0x2B6` (synthetic simulator VIN = `VF7SWYHYSJT721649`).
* **Docs & Privacy:** Zero local user-home filesystem paths, zero file-URI links, and zero real car VINs in `*.md`; zero embedded C/Python source blocks in `doc/` (enforced automatically by `tools/build/verify_all.sh`). Update `doc/vehicles/peugeot-407/*.md` on subsystem spec changes and `doc/vehicles/peugeot-407/README.md` only when command status or command IDs change. Cross-repo runbooks live in `../psa-ai-knowledge/runbooks/01..09_*.md`.
* **Lifecycle:** Ingest spec $\to$ clarify if blocked $\to$ implement Uplink (L1–L5) $\to$ add Unity tests (`test_407_*.c`) $\to$ update spec $\to$ ask user before implementing Downlink.
