---
name: analyze-canbox-svt-failures
description: >-
  Run, triage, diagnose, and fix SVT test suites and failures on physical
  OpenCanbox Core (NUC131/STM32) hardware connected via ST-Link, can0 (SLCAN),
  and UART (/dev/ttyRealCanbox @ 38,400 8N1) in <= 3 turns.
---

# Run, Diagnose & Fix OpenCanbox Core SVT Failures (ST-Link + `can0` + UART)

Fast-path runbook for running SVT suites (`--dut opencanbox_hiworld`) on physical **OpenCanbox Core** hardware (`canbox-core` C99 firmware on NUC131/STM32), diagnosing failures via `triage_svt_failures.py` + non-destructive ST-Link inspection, and fixing either **C99 firmware** or **SVT tests**.

*(For closed-source OEM boxes — Raise, Hiworld OEM, SimpleSoft — use `.agents/skills/test-oem-canbox-svt/SKILL.md` and `.agents/skills/analyze-oem-svt-failures/SKILL.md` instead.)*

---

## 0. HARD EXECUTION GUARDRAILS

1. **ZERO SINGLE-TOOL READ TURNS:** Batch 3–6 parallel tool calls (`read_file`, `grep`, `tools/build/code_map.py`, `run_command`) into **one turn**. Keep every `read_file` span $\le 120$ lines.
2. **NO UNAPPROVED ST-LINK FLASH OR RESET:** Never flash (`tools/flash/nuc131_flasher.py`) or reset/halt the MCU via OpenOCD without explicit user approval (wipes live runtime/fault state). Passive SWD reads (`tools/bench/check_nuc131_bench.py`, `tools/flash/nuc131_diag.py`) are non-destructive and safe.
3. **NEVER PARSE `report.json` OR RAW LOGS:**
   - Always use `python3 tools/analysis/triage_svt_failures.py --latest` (or pass an explicit `<run_dir>` path).
   - Never write ad-hoc `python3 -c` scripts to inspect `report.json`, and never dump `can.log` or `uart.jsonl` without `| head -n 30`.
4. **USE SYSTEM `python3` WITH `--persist-baseline`:** `psa-can-lab` uses pure stdlib SocketCAN (no `python-can` / `.venv`). Invoke `python3 svt/run_svt.py --interface can0 --dut opencanbox_hiworld ... --persist-baseline`.
5. **OPENOCD & SLEEP INTERACTION:** Starting a new `openocd` resets `s_can_inactivity_ticks` (3.0 s sleep timer). Keep `openocd` persistent during debug sessions, and **stop it** (`python3 tools/flash/nuc131_diag.py --stop-openocd`) before running `power_management` sleep/wake tests or final standalone SVT sign-off.
6. **MANAGE `can0` STRICTLY VIA `tools/bench/slcan.sh`:** Never run raw `slcand` or `ip link` manually. On unexpected `TEC`/`LEC`, SLCAN, or SWD anomalies, run **at most 1** consolidated check (`tools/flash/nuc131_diag.py` + `ip -s link show can0` + `ps` for competing `slcand`/`SavvyCAN`); if unresolved, **STOP and ask the user**.
7. **SINGLE COMPOSITE VERIFY:** Chain all post-edit build, unit test, SRAM size, `py_compile`, and `git status` checks into **one** command.

---

## 1. Hardware Topology & 2-Step SVT Execution

* **CAN Bus (`can0` @ 125 kbps):** CH340 SLCAN (`1A86:7523`, `/dev/ttyCANShield`), managed via `./tools/bench/slcan.sh`. Must be isolated from Physical BSI during SVT injection (preflight auto-detects BSI cyclic frames `0x036`/`0x0F6`/`0x260`).
* **UART (`/dev/ttyRealCanbox` @ 38,400 8N1):** FTDI (`0403:6001`) carrying Hiworld `0x5A 0xA5` frames.
* **ST-Link V2 (`0483:3748` / `0483:374b`):** SWD access to NUC131 (`openocd_nuc131.cfg`, `CAN0_BASE = 0x40180000`).

### Step 1: 1-Call Bench Preflight (Mandatory First Step)
Verifies USB (`ST-Link`, `CH340`, `FTDI`, `/dev/ttyRealCanbox`), `can0` state & absence of Physical BSI, end-to-end CAN wake (`0x0F6`/`0x036`) + `0x220 -> 0x12` UART decode, `0x30`/`0x24` UART probe, and non-destructive ST-Link `CAN0` (`TEC`/`REC`/`BOFF`/`SILENT`):
```bash
python3 tools/bench/check_nuc131_bench.py
```
*(If `FAIL` due to Physical BSI traffic, missing USB device, or `BOFF`/`TEC > 0`, stop and resolve hardware state before running SVT. Use `--skip-stlink` only if ST-Link is detached.)*

### Step 2: Run SVT Suite(s) on `opencanbox_hiworld`
Stop OpenOCD if running `power_management` or full sign-off, then invoke SVT (`WaitMsBeforeAsync=10000`, await reactive completion):
```bash
python3 tools/flash/nuc131_diag.py --stop-openocd >/dev/null 2>&1 || true
python3 svt/run_svt.py --interface can0 --dut opencanbox_hiworld -s <suite_or_all> --persist-baseline
```
*(To re-run specific failed test IDs after a fix: add `--test <ID1,ID2>`.)*

---

## 2. Mandatory 3-Turn Triage & Fix Workflow

### Case A: Uninvestigated SVT Failure (Turn 1 Triage)
Run deterministic triage (and optional non-destructive ST-Link state check if UART went silent or CAN errors are suspected) in **1 turn**:
```bash
python3 tools/analysis/triage_svt_failures.py --latest   # or pass explicit <run_dir>
# For a single test deep-dive:
# python3 tools/analysis/triage_svt_failures.py --latest --test <TEST_ID>
# If DUT went silent / bus error suspected, add in parallel:
# python3 tools/flash/nuc131_diag.py
```
* **Fast `vcan0` vs `can0` Isolation:** Before attributing a `can0` failure to NUC131 firmware, re-run only the failing IDs on `vcan0` (`python3 svt/run_svt.py --interface vcan0 --dut opencanbox_native --test <ID1,ID2> --persist-baseline`). Failures that pass on `vcan0` but flake on `can0` point to CH340 SLCAN one-shot drops or `can0` timing races; failures that reproduce on `vcan0` are deterministic SVT or shared C99 logic bugs.

### Case B: Root-Cause Locate, Edit & Verify (Turns 1–3)
* **Turn 1 (Parallel Locate & Read — Batch 3–6 Calls in ONE Turn):**
  Use exact file/line spans from `triage_svt_failures.py` and `AGENTS.md` Subsystem Lookup Table:
  - **If Firmware Bug (`DUT_REAL_FAILURE`):** Batch `./tools/build/code_map.py <CAN_ID|Cmd|symbol>` + surgical `read_file` ($\le 120$ lines) on:
    - `src/profiles/psa_407_<subsystem>.c` (CAN2004 decoder / TX scheduler)
    - `src/core/can_router.c` (`dirty.*` / poll / resync)
    - `src/protocols/hiworld_psa_builders.c` (UART frame builder)
    - `test/test_protocol_parser/test_407_<subsystem>.c` (Unity unit tests)
  - **If SVT Harness/Test Bug (`INVALID_TEST_DESIGN` / `INVALID_CAN_STIMULUS`):** Batch `read_file` on:
    - `svt/subsystem-<name>.py`
    - `svt/lib/protocols/hiworld.py`
    - `svt/duts/opencanbox_hiworld.yaml`
* **Turn 2 (Parallel Batch Edit):**
  Apply all C99 firmware + Unity test edits (or SVT Python edits) in parallel in **one turn**.
* **Turn 3 (Single Composite Verification — 1 Tool Call Only):**
  - **After C99 firmware edits** (verifies native unit tests, NUC131 build, and `.data + .bss <= 6,400 B` SRAM ceiling; current baseline `~3,632 B` / `~4,304 B` free headroom):
    ```bash
    ./tools/build/test_fast.sh && ~/.platformio/penv/bin/pio run -s -e raise_nuc131 && arm-none-eabi-size .pio/build/raise_nuc131/program && git status -s
    ```
  - **After SVT Python edits:**
    ```bash
    python3 -m py_compile svt/lib/protocols/hiworld.py svt/subsystem-*.py && git -C svt status -s && git status -s
    ```
  - **Flash & Hardware Re-Verify (ONLY after explicit user approval):**
    ```bash
    (pgrep -x openocd >/dev/null || (openocd -f openocd_nuc131.cfg -d0 >/tmp/openocd.log 2>&1 & sleep 0.5)) && \
    python3 tools/flash/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000 && \
    python3 tools/flash/nuc131_diag.py --stop-openocd && \
    python3 svt/run_svt.py --interface can0 --dut opencanbox_hiworld --test <TEST_ID> --persist-baseline
    ```

---

## 3. Failure Classification & Remediation Matrix (`opencanbox_hiworld`)

| Category | Diagnostic Signature | Remediation Target |
| :--- | :--- | :--- |
| **`DUT_REAL_FAILURE`** | Valid CAN stimulus, DUT awake (`TEC=0`, `SILENT=0`), UART/CAN output violates `doc/vehicles/peugeot-407/*.md`. | Fix C99 firmware (`src/profiles/`, `src/core/`, `src/protocols/`) + add Unity regression test in `test/test_protocol_parser/`; request user approval to flash & re-run SVT. |
| **`MCU_FAULT_OR_CAN_ERROR`** | UART silent, `nuc131_diag.py` shows `BOFF=1`, `TEC>0`, stuck `SILENT=1`, `PC.3=1` (sleep), or halted HardFault (`PC=0xFFFFFFFE`). | Capture crash evidence (`debug-canbox-firmware-live` §4.5) before any reset; fix HAL/sleep/arbiter bug in `src/hal/hal_can_nuc131.c` or `src/profiles/`. |
| **`INVALID_TEST_DESIGN`** | Firmware matches `doc/vehicles/peugeot-407/*.md`, but SVT asserts wrong cmd/field, timing window, or decoder mapping. | Fix `svt/subsystem-*.py` or `svt/lib/protocols/hiworld.py`. |
| **`INVALID_CAN_STIMULUS`** | Injected CAN frame clears awake bit (`0x04` in `0x220`), misses `0x0F6`/`0x036` ignition state, or triggers RD4 cold-plug guard (`s_rd4_seen_idle`). | Fix CAN stimulus sequence in `svt/subsystem-*.py`. |
| **`BENCH_ENV_HAZARD`** | Physical BSI/EMF/RD4 leaking onto `can0`, duplicate `slcand`, or active `openocd` blocking sleep timer. | Stop competing `slcand`/`openocd` or isolate `can0` from physical ECUs; re-run `tools/bench/check_nuc131_bench.py`. |

---

## 4. OpenCanbox Core (`opencanbox_hiworld`) Bench Gotchas

* **Hardware Fail-Silent Boot (`CAN_TEST_SILENT`):** `CAN0` starts in Hardware Silent Mode on boot, wake, and `BOFF` recovery until $\ge 2$ valid Comfort CAN frames are received. Wait for baseline frames before expecting CAN TX (`0x167`, `0x15B`, `0x21F`).
* **3.0 s Sleep & RD4 Watchdog:** `canbox-core` enters deep sleep (`PC.3 = 1`, `PA8 = 0`) after `3.0 s` of CAN silence, and expires `radio.present` after `3.0 s` without `0x165` (gating all RD4 TX `0x21F`/`0x09F`/`0x11F`). Always run SVT with `--persist-baseline`.
* **RD4 Cold-Plug Guard:** `VEHICLE_IGNITION_ACC` manual radio wake requires observing `0x165` idle (`power=0`) before rising edge to `power=1`.
* **Virtual MDF Gating:** Periodic MDF TX (`0x167`, `0x0DF`, `0x1ED`, `0x15B`, `0x525`, `0x3F6`) is gated on derived `ignition_state` (`ON`/`ACC`) and suppressed if a physical MDF is detected on `can0`.
* **CH340 SLCAN One-Shot Drops (`can0`):** Under 66-frame `BsiEmulator` cyclic load, the USB-SLCAN adapter can silently drop single one-shot `send_frame()` calls (e.g., ISO-TP `0x125`/`0x0A4` or single `0x0F6` clear) while Linux `ip -s link show can0` still reports `0 dropped`. Confirm via `can.log` FC responses (`0x09F`/`0x11F`) and use 1× retry or repeated clears in SVT.
* **`--persist-baseline` Cross-Suite Carryover:**
  - Injecting physical MDF `0x525` latches `psa_car_config_is_mdf_present()` for `3.0 s`, suppressing Virtual MDF (`0x11F`/`0x15B`) in subsequent suites unless the test waits for `0x525`/`0x167` resumption.
  - Baseline `0x120` latches `s_initial_alerts_scanned` in earlier suites; later empty `0x120` scans are legitimately deduplicated unless queried with `Cmd 0x2F [0x00]`.
  - `canbox-core` emits a 1 Hz keepalive `5AA501FF0100` (`ack=0x01`); negative `ack` assertions must filter by `e.value == <target_cmd>`.
* **8 KB Physical SRAM Ceiling & Headroom:** NUC131 has `8,192 B` physical SRAM (`7,936 B` usable). Post-`e377967` baseline is `~3,632 B` `.data + .bss` (`~4,304 B` free headroom with pinned `PSA_407` + `HIWORLD`, `SNIFFER_MAX_IDS=48`). Always confirm `.data + .bss <= 6,400 B` before flashing.
