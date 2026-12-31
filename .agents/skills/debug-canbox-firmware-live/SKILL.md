---
name: debug-canbox-firmware-live
description: >-
  Debug, flash, verify, and trace OpenCanbox firmware (NUC131/STM32 via ST-Link), PSA Comfort CAN bus
  (can0 connected to Physical BSI or Simulator, including switching between them), and Android Head Unit
  (com.qf.vehicle over ADB). Enforces non-destructive live diagnosis before any flash or restart.
---

# Live Hardware Debugging: HU (ADB) $\leftrightarrow$ Canbox (ST-Link) $\leftrightarrow$ BSI / Simulator (`can0`)

End-to-end runbook for live debugging, multi-stream capture, firmware/APK deployment, and verification across:
1. **CAN Bus (`can0` @ 125 kbps):** Connected to either a **Physical Peugeot 407 BSI** or the **CAN2004 Simulator** (`../simulator`), supporting live switching (`BSI <-> Simulator`) to isolate root causes and verify fixes.
2. **Canbox MCU (NUC131 / STM32):** Connected via **ST-Link V2** (`openocd_nuc131.cfg` + `tools/flash/nuc131_flasher.py`) and UART (38,400 8N1).
3. **Android Head Unit (`com.qf.vehicle` in `../QF_Canbus_system`):** Monitored/controlled over wireless ADB (`192.168.1.33:9876`).

---

## 0. CRITICAL RULE: Non-Destructive Diagnosis First (NEVER Flash/Restart Without User Approval)

> [!CAUTION]
> **Live State Preservation Gate:** Many vehicle/UI bugs only occur in a specific runtime state and **disappear if the Canbox MCU or Head Unit app restarts**.
> Until you have captured the live bug state AND the user **explicitly agrees** to flash, deploy, or restart:
> 1. **DO NOT reset, halt, or flash the MCU (`reset halt`, `reset init`, `nuc131_flasher.py`)** before capturing live state (wipes RAM and clears fault/runtime context). Starting `openocd -f openocd_nuc131.cfg` alone is **read-only** and safe for passive `targets`/`mdw`/`dump_image` inspection when diagnosing an unresponsive MCU.
> 2. **DO NOT run `build_and_deploy.sh`, `adb_upload.sh`, `adb install`, or `am force-stop com.qf.vehicle`** (restarts the Android app and clears UI/service state; use `--no-deploy` if pre-building).
> 3. **DO NOT inject CAN frames (`cansend`), wakeup pulses, or start/stop Simulator** while diagnosing a live bug unless asked.
> 4. **Start with Passive Capture Only:** Use `candump`, `adb logcat -d`, `adb shell uiautomator dump`, `adb shell screencap`, or `tools/bench/record_repro_session.py`.

---

## 1. Sibling Repositories & Fast Tooling Map

Use relative paths from `canbox-core` workspace root:

| Component | Relative Path | Key Tools & Mandatory Token-Saving Rules |
| :--- | :--- | :--- |
| **Canbox Firmware** | `.` (`canbox-core`) | Build: `~/.platformio/penv/bin/pio run -s -e raise_nuc131`<br>Flash App (`0x2000`, **only after user approval**): `python3 tools/flash/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000` |
| **HU Android APK** (`com.qf.vehicle`) | `../QF_Canbus_system` | **Read `../QF_Canbus_system/AGENTS.md` before modifying APK files.**<br>- Extract 1 Smali method: `python3 ../QF_Canbus_system/tools/extract_smali_method.py <file.smali> <method>` (never read whole Smali files)<br>- Lookup/add resource IDs: `python3 ../QF_Canbus_system/tools/add_res_id.py --lookup <name>` (never read `public.xml`/`ids.xml`)<br>- Update changelog: `python3 ../QF_Canbus_system/tools/add_changelog.py` (never read `CHANGELOG.md`)<br>- Build only (safe): `../QF_Canbus_system/tools/build_and_deploy.sh --no-deploy`<br>- Build + ADB Deploy (**only after user approval**): `../QF_Canbus_system/tools/build_and_deploy.sh` |
| **CAN2004 Simulator** | `../simulator` | Virtualenv: `../simulator/.venv/bin/python`<br>- Canonical signal DB: `../simulator/signal-db/*.yaml` (never edit `generated/*.py` manually)<br>- Regenerate encoders: `../simulator/.venv/bin/python ../simulator/signal-db/codegen/gen_py_encoder.py` |
| **PSA Lab Scripts** | `../psa-can-lab` | Signal audits & bench verification helpers (`../psa-can-lab/tools/`). |

---

## 2. Passive 1-Turn Pre-Flight & Bus Source Auto-Detection

Run this **100% passive, non-destructive** check in a single turn to verify **ADB**, **`can0`**, and detect whether **`can0` is on Physical BSI or Simulator**:

```bash
# 1. Detect any already-connected ADB device first (HU DHCP IP may vary, e.g. .33 or .43)
ADB_DEV=$(adb devices | awk 'NR>1 && $2=="device" {print $1; exit}')
[ -z "$ADB_DEV" ] && adb connect 192.168.1.33:9876 && ADB_DEV=$(adb devices | awk 'NR>1 && $2=="device" {print $1; exit}')
echo "ADB_DEV=${ADB_DEV:-OFFLINE}"

# 2. Check can0 interface state
ip link show can0

# 3. Passive auto-detect: SIMULATOR vs PHYSICAL BSI vs IDLE/SLEEP
pgrep -fa "simulator.*(app|can_runner)\.py" && echo "MODE: SIMULATOR_PROCESS_ACTIVE" || echo "MODE: NO_LOCAL_SIMULATOR"
timeout 1.5s candump -tz can0 -n 20
```

### Connection Failure Stop-and-Ask Rules
1. **ADB Offline / Unreachable:** If `ADB_DEV` is empty after checking `adb devices` and one `adb connect 192.168.1.33:9876`, **STOP immediately and ask the user to connect/enable ADB on the Head Unit**. Never scan IPs or loop.
2. **`can0` Down / Missing:** If `ip link show can0` is `DOWN` or missing, manage it strictly via `./tools/bench/slcan.sh` (never raw `slcand`). If `/dev/ttyUSB*` is absent or requires `sudo`, **STOP and ask the user** to bring up `can0`.
3. **ST-Link Disconnected:** When authorized to flash, if OpenOCD fails with `Error: open failed` / `libusb_open failed`, **STOP and ask the user to check the ST-Link USB/SWD connection**.

---

## 3. Detecting & Switching `Physical BSI <-> Simulator`

| Pre-Flight Observation | Detected Mode | Rules & Collision Protection |
| :--- | :--- | :--- |
| `pgrep` shows `simulator` (`app.py` / `can_runner.py`) | **SIMULATOR MODE** | Safe to adjust simulator signals or inject `cansend can0 <ID>#<HEX>` (once live diagnosis is complete). |
| No simulator process + `candump` shows periodic `0x036`, `0x0F6`, `0x128`, `0x260`, `0x361` | **PHYSICAL BSI MODE (Awake)** | **COLLISION HAZARD:** Never start Simulator or transmit periodic frames on BSI-owned IDs (`0x036`, `0x0F6`, `0x128`, `0x15B`, `0x260`, `0x361`, `0x165`), or on EMF IDs (`0x0DF/15B/167/1ED/3F6/525`) when physical EMF is present (see `test-bsi-workbench/SKILL.md` §0.1 Modular ECU Matrix). Physical bench BSI broadcasts car VIN on `0x336`/`0x3B6`/`0x2B6` (synthetic simulator VIN = `VF7SWYHYSJT721649`); `0x15B` writes need pure `0x167` @ 10 Hz (no `0x0DF`/`0x3E5` menu session); bench PDC (`tools/peugeot_407/hiworld_hu_emulator.py radar`) needs `ACC/IGN + Reverse + 0x41` (`RPM > 0` optional) + `BACK` wire or `--adb-trigger`. |
| No simulator process + `candump` returns 0 frames | **BSI ASLEEP (Economy) OR IDLE BUS** | Do **not** inject wakeup frames if diagnosing a sleep/standby bug. Otherwise (with user consent), send one wakeup pulse (`cansend can0 036#0E00000F010000A0 && cansend can0 0F6#8800000000500020`) and sniff 1s: if `0x260`/`0x361` appear $\rightarrow$ **PHYSICAL BSI**; if silent $\rightarrow$ **IDLE BUS**. |

### Switching Workflow (`BSI -> Simulator -> BSI`)
1. **Observe on Physical BSI:** Passively capture live CAN + ADB logcat + UI state (`uiautomator dump`) without resetting MCU or HU.
2. **Switch to Simulator (Isolate Root Cause / Fuzz States):** Ask user to disconnect/switch off Physical BSI (or confirm `timeout 1.0s candump can0,036:7FF,260:7FF` is silent), then use Simulator or batched `cansend` vectors to reproduce and test fixes.
3. **Switch Back to Physical BSI (Final Verification):** Stop simulator (`pkill -f "simulator.*(app|can_runner)\.py" 2>/dev/null || true`), ask user to reconnect/power on Physical BSI, verify clean BSI traffic (`candump -tz can0,036:7FF,260:7FF -n 6`), and confirm the fix on real hardware.

### 3.1 Simulator Parity, Gating & Configuration Gotchas (Avoid False Firmware RCA)
When a feature works on Physical BSI but fails in Simulator Mode (e.g., missing trip telemetry, HVAC status, or stalk keys):
1. **Always verify `can0` first:** Run `timeout 1.5s candump can0,<CAN_ID>:7FF`. Never assume the Canbox firmware or Android Head Unit is broken until you prove the CAN frame is actually on the wire.
2. **One-shot CAN injection verification (`cansend`):** Inject a synthetic frame (e.g. `cansend can0 221#000044028004B0`). If Canbox MCU immediately decodes it and sends the UART uplink (`Cmd 0x13`/`0x1A`), the Canbox firmware and HU app are functioning correctly; the bug is 100% inside the Simulator.
3. **Common Simulator failure modes:**
   - **Disabled module in `../simulator/config.yml`:** The module providing or gating the frame may be commented out (e.g. `#- swc`, `#- clim`).
   - **Overly restrictive `required_modules` in `../simulator/signal-db/*.yaml`:** When messages span multiple ECUs/domains (e.g., `Msg221` carries both BSI trip calculations and SWC wiper tip buttons), ensure `required_modules` includes all transmitting modules (`bsi-trip`, `swc`).
   - **Unregenerated encoders:** If `signal-db/*.yaml` is modified, run `../simulator/.venv/bin/python ../simulator/signal-db/codegen/gen_py_encoder.py` to update `generated/*_messages.py`.
   - **UI tab state:** Some simulator messages require an explicit UI tab to be loaded or active before scheduling.

---

## 4. Non-Destructive Live Capture & UI Inspection

### 4.1 Fast UI Inspection via `uiautomator dump` (Preferred Over OCR)
Returns exact Android `resource-id` and `text` strings in 1 command without OCR errors:
```bash
adb -s 192.168.1.33:9876 shell uiautomator dump /sdcard/window_dump.xml >/dev/null && \
adb -s 192.168.1.33:9876 shell cat /sdcard/window_dump.xml | python3 -c "
import sys, xml.etree.ElementTree as ET
for n in ET.fromstring(sys.stdin.read()).iter('node'):
    r, t = n.attrib.get('resource-id', ''), n.attrib.get('text', '')
    if r or t: print(f'{r:45s} | {t}')
"
```

### 4.2 Fast Screenshot (< 3s Timed Popups)
Direct `exec-out screencap` takes ~2.6s over WiFi and misses 2.5s popups. Always capture to `/sdcard/` first (~100 ms):
```bash
adb -s 192.168.1.33:9876 shell screencap -p /sdcard/_cap.png && adb -s 192.168.1.33:9876 pull /sdcard/_cap.png /tmp/screen_verify.png
```

### 4.3 Non-Destructive Logcat & CAN Sniffing
```bash
# Dump recent UART uplink/downlink & parser logs without clearing buffer (always wrap with timeout to avoid hanging on stale WiFi ADB):
timeout 4s adb -s 192.168.1.33:9876 logcat -d -t 200 | grep -E "CAN_DEBUG|CANBOX_UART_TX|HU_UART_TX|PeugeotData|handleVehicleData|writeData" | tail -n 40

# Targeted CAN sniffing & baseline/action delta diffing:
candump -tz can0,15B:7FF,260:7FF,361:7FF -n 15
python3 tools/analysis/diff_canbox_frames.py --can-interface can0 --filter 15B,361

# Correlated multi-stream recorder (microsecond CAN + UART + Android audio/UI events):
./tools/bench/record_repro_session.py --can can0 --adb 192.168.1.33:9876
```

### 4.4 Fast-Path Root Cause Tracing: Local 4-Layer Hierarchy (Avoid Smali Traps)
When an unexpected popup, UI glitch, or periodic state update appears on the HU:
1. **Extract wire frame from logcat:** Identify the Hiworld command (`0x5A 0xA5 <len> <cmd> <payload...>`).
2. **Consult local specs first:** Match `<cmd>` in the Subsystem Lookup Table (`AGENTS.md`) and read `doc/vehicles/peugeot-407/*.md`.
3. **Trace wire builder:** Search `src/protocols/hiworld_psa_builders.c` to see which field in `vehicle_state_t` drives the frame or popup bit.
4. **Trace router & periodic dispatch:** Check `src/core/can_router.c` (`dirty.*` or periodic sync / heartbeat) to see why the packet is emitted periodically.
5. **Trace decoder:** Check `src/profiles/psa_407_*.c` to see how the incoming CAN frame sets the state field.
> [!IMPORTANT]
> **Do NOT search or decompile Android Smali (`../QF_Canbus_system`)** when the UART command ID and byte meanings are already defined in `canbox-core` specs and builders. Reserve smali audits strictly for completely unhandled or unknown vendor commands.

### 4.5 Unresponsive / Dead NUC131 Crash Forensics (Capture Before Any Re-Flash)
When the Canbox stops responding and ST-Link is connected, **always capture full crash evidence before asking to re-flash**:
1. Start persistent OpenOCD (`openocd -f openocd_nuc131.cfg -d0 >/tmp/openocd.log 2>&1`) — attaches without resetting.
2. Read live state via TCL port `6666`:
   - `targets` (check if already `halted`), `mdw 0xE000EDF0 1` (`DHCSR`), `mdw 0xE000ED04 2` (`ICSR`: `VECTACTIVE=3` = HardFault), `mdw 0x50000000 4` (`PDID`/`RSTSRC`), `mdw 0x5000C000 4` (`FMC`).
   - If `halted`, read `reg r0..pc/xPSR` (`PC=0xFFFFFFFE` = Cortex-M0 lockup) and stacked exception frame at `SP`.
3. Preserve full memory to `/tmp/` for root-cause analysis:
   - `dump_image /tmp/mcu_sram.bin 0x20000000 0x2000` (captures stack/IAP buffers, e.g. `0x20001F40..0x20001FDF`)
   - `dump_image /tmp/mcu_app.bin 0x00002000 <len>` and compare 512 B pages against `.pio/build/raise_nuc131/program.bin` (detects partial/hybrid flash).
   - `dump_image /tmp/mcu_bl.bin 0x00000000 <len>` to confirm bootloader integrity.

---

## 5. Flashing Canbox MCU & Deploying HU APK (ONLY After User Approval)

### 5.1 NUC131 Build, Fast Differential Flash & Live Diagnostics (`openocd_nuc131.cfg`)
* **Never** use stock `interface/stlink.cfg` or OpenOCD `flash write_image` (NUC131 chip ID `0x11413102` requires `openocd_nuc131.cfg` + `tools/flash/nuc131_flasher.py`, which automatically skips unchanged 512-byte flash pages, clears the boot token, and runs `reset run`).
* **Keep `openocd` Persistent During a Debug Session:** Starting a new `openocd -f openocd_nuc131.cfg` process re-initializes the SWD DAP and resets the MCU's 3.0s sleep inactivity timer (`s_can_inactivity_ticks`). Start `openocd` once and only run `pkill -x openocd` at the end of the session (or pass `--stop-openocd` to `tools/flash/nuc131_diag.py`).
* **One-Shot Build & Fast Differential Flash Application (`0x2000`):**
  ```bash
  ~/.platformio/penv/bin/pio run -s -e raise_nuc131 && (pgrep -x openocd >/dev/null || (openocd -f openocd_nuc131.cfg -d0 >/tmp/openocd.log 2>&1 & sleep 0.5)) && python3 tools/flash/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000
  ```
* **1-Call NUC131 Bench Preflight Before Flashing or SVT (`tools/bench/check_nuc131_bench.py`):**
  - Verifies USB (`ST-Link`, `CH340`, `FTDI`, `/dev/ttyRealCanbox`), `can0` (`UP`, no competing `slcand`/`SavvyCAN`, passive BSI check), **emulates PSA CAN wake (`0x0F6`/`0x036`) + `0x220` door open/closed toggle and verifies Hiworld `0x12`/`0xF0` UART RX**, and probes ST-Link `CAN0` (`TEC`/`REC`/`BOFF`/`SILENT`) without resetting/halting.
  - Auto-skips CAN TX if Physical BSI traffic is detected on `can0`. Use `--skip-can-tx --skip-uart-tx` during passive live-bug diagnosis (§0).
  ```bash
  # Full isolated-bench preflight (CAN wake + 0x220->0x12 UART verify + ST-Link):
  python3 tools/bench/check_nuc131_bench.py
  # Passive-only (no CAN/UART TX) or without ST-Link attached:
  python3 tools/bench/check_nuc131_bench.py --skip-can-tx --skip-uart-tx --skip-stlink
  ```
* **1-Call Live Register & Sleep/Glitch Verification (`tools/flash/nuc131_diag.py`):**
  - **Never** write ad-hoc inline `python3 -c` OpenOCD socket scripts or dump > 40 lines of `objdump -d` in context. Use `tools/flash/nuc131_diag.py`:
  ```bash
  # Print live sleep/inact/ticks/GPIO/CAN status in 1 call:
  python3 tools/flash/nuc131_diag.py
  # Verify deep-sleep entry + 10x transient wake glitch rejection (requires silent CAN bus):
  python3 tools/flash/nuc131_diag.py --test-sleep-glitch
  ```
* **NUC131 Critical SWD MMIO Addresses (Use `0x40180000` for `CAN0`, NOT `0x400A0000`):**
  - `CAN0_BASE = 0x40180000`: `CON` (`+0x00`: `INIT=bit0`, `IE=bit1`, `EIE=bit3`, `CCE=bit6`, `TEST=bit7`), `STATUS` (`+0x04`: `LEC=[2:0]`, `EPASS=bit5`, `EWARN=bit6`, `BOFF=bit7`), `ERR` (`+0x08`: `TEC=[7:0]`, `REC=[14:8]`), `BTIME` (`+0x0C`: `0x2B97`), `TEST` (`+0x14`: `SILENT=bit3`), `IF[0]` (`CREQ=+0x20`, `CMASK=+0x24`, `ARB1=+0x30`, `ARB2=+0x34`, `MCON=+0x38`, `DATA=+0x3C..0x48`), `TXREQ1` (`+0x100`).
  - Isolation & Config: `SYS_GPD_MFP = 0x5000003C` (`bits [7:6]`), `SYS_REGWRPROT = 0x50000100`, `GPIOC_DOUT = 0x50004088` (`PC.3` Standby), `GPIOD_DOUT = 0x500040C8` (`PD.7` CAN_TX), `USER_CONFIG0 = 0x00300000` (`0xFF2FFFFF` for 2.7V BOR, unlocked).
  - **C-CAN & Bootloader Timing Gotchas:** (1) Wait `>= 0.7 s` after `reset run` (past ~500 ms bootloader window) before reading/writing `CAN0` MMIO; (2) `BTIME` requires two separate writes (`CON |= INIT`, *then* `CON |= CCE`); (3) preserve `IE|EIE` (`0x0B`, never `0x09`) when testing `INIT` recovery; (4) never toggle `TEST.SILENT` mid-frame without `INIT` (causes self-inflicted `LEC=5` `Bit0Error`).
  - **FMC `USER_CONFIG0` (`0x00300000`):** Always `reset halt` before FMC ISP reads/writes (`PWR_DOWN_EN=1` gates ISP clocks in deep sleep), and trigger chip reset (`mww 0x50000008 0x01`) after writing `CONFIG0` so `SYS->BODCR` (`0x50000018` = `0x038B`) reloads fuses.
  - **Host Python & `can0` Pre-Check:** System `/usr/bin/python3` (3.13) lacks `pkg_resources` for `python-can`; always use `../psa-can-lab/.venv/bin/python` (or stdlib `socket.AF_CAN` `struct.pack("<IB3x8s", ...)`), and verify `ps -ef | grep -E "slcand|SavvyCAN"` has only 1 `slcand` instance.
* **Physical BSI Pre-Sleep Gotcha (`PHASE_VIE = 0x02`):** Even when workbench Ignition is OFF, if the Physical BSI still has `+12V` battery power, injecting **any** CAN frame (`cansend`) on `can0` wakes the BSI into a ~45-second `0x036` (`0E 00 00 0F 02 00 00 A0`) pre-sleep broadcast. Always run `python3 tools/flash/nuc131_diag.py --test-sleep-glitch` **before** injecting CAN wake frames on `can0`.
* **Flash Bootloader (`0x0000`, only if requested):**
  ```bash
  ~/.platformio/penv/bin/pio run -s -e nuc131_bootloader && (pgrep -x openocd >/dev/null || (openocd -f openocd_nuc131.cfg -d0 >/tmp/openocd.log 2>&1 & sleep 0.5)) && python3 tools/flash/nuc131_flasher.py .pio/build/nuc131_bootloader/program.bin 0x0000
  ```

### 5.2 HU APK Build, Sign & Deploy (`../QF_Canbus_system`)
```bash
# Pre-verify Smali (<1s) + Build + Sign + ADB Install (restarts com.qf.vehicle):
../QF_Canbus_system/tools/build_and_deploy.sh
```

### 5.3 Bench-Only ST-Link Pre-Car Fail-Silent Qualification Matrix
ST-Link is connected **only on the bench** (alongside `can0` via `/dev/ttyCANShield` and `/dev/ttyRealCanbox`), never in the car. When qualifying Comfort CAN safety/power/recovery changes before in-car installation, verify all 6 scenarios on real silicon (`TEC == 0` throughout):
1. **S1 — Cold Boot Alone (`can0` silent):** `reset run` $\rightarrow$ `CAN0->TEST.SILENT == 1`, `TXREQ1 == 0`, `TEC == 0`, zero frames on `can0`, then `PC.3 == 1` + deep sleep (`PWR_DOWN_EN`) after `3.0 s`.
2. **S2 — HU-First, Hot-Plugged RD4 While Key-OFF:** Parked BSI (`0x036`/`0x0F6` OFF) + HU `0x24`, then inject RD4 cold-boot `0x165` (`power=1`) $\rightarrow$ `s_rd4_manual_acc == 0`, `PA8 (ACC) == 0`, zero Virtual MDF TX (`0x167`/`0x15B`/`0x0DF`); then verify `0x165` idle $\to$ powered wakes `PA8 == 1`.
3. **S3 — RD4 Stop / Disconnect / Warm-Reset Mid-Drive:** BSI `IGN=ON` + active `0x165`, start source switch, then stop `0x165` (and test `165#00000000` + silence) $\rightarrow$ after `3.0 s`, `radio.present == 0`, arbiter returns to `IDLE` with zero further `0x21F` TX, `0x84` reports OFF, `TEC == 0`.
4. **S4 — HU Reboot / Freeze / Unplug:** Verify `>5 s` `0x24` gaps never reset `CAN0` (`TEC == 0`); held `0x3E5` key auto-releases after `2.0 s`; active sniffer auto-stops on UART/CAN silence and enters deep sleep (`PA8 == 0`, `PC.3 == 1`).
5. **S5 — CANbox Reset / `BOFF` Under Live `can0`:** Trigger `reset run`, `Default_Handler` fault reset, and `BOFF` (`0x0B` `INIT|IE|EIE`) recovery while BSI traffic runs $\rightarrow$ recovers via `SILENT == 1` first, unlocks `SILENT == 0` cleanly after 2 valid BSI frames with zero corrupted `can0` frames.
6. **S6 — Detach SWD & Standalone `can0` SVT Sign-Off:** Stop OpenOCD (`python3 tools/flash/nuc131_diag.py --stop-openocd`) and run `../psa-can-lab/.venv/bin/python ../psa-can-lab/svt/run_svt.py --interface can0 --dut opencanbox_hiworld -s handshake_link,power_management,audio,source_arbiter,base_bsi_core,sniffer --persist-baseline`.

---

## 6. Interactive Stimulation Recipes (When Approved)

* **Inject Synthetic Hiworld Frame into HU (`CanbusAlertDebugReceiver`):**
  ```bash
  adb -s 192.168.1.33:9876 shell am broadcast -a com.canbus.action.INJECT_CAN_PACKET -p com.qf.vehicle --es data "5AA50276060280"
  ```
* **Open HU Fragments / Activities:**
  - Settings: `adb -s 192.168.1.33:9876 shell am start -n com.qf.vehicle/.fragments.FragmentContainerActivity --es fragmentclass com.qf.vehicle.fragments.CentralSettingFragment`
  - TPMS (index `2`): `adb -s 192.168.1.33:9876 shell am start -n com.qf.vehicle/.fragments.FragmentContainerActivity --ei fragment_index 2`
  - Radio / CD: `adb -s 192.168.1.33:9876 shell am start -n com.qf.vehicle/com.qf.vehicle.activities.OriginalTuner` (or `OriginalCD`)
  - Clear Settings Visibility Cache: `adb -s 192.168.1.33:9876 shell "am force-stop com.qf.vehicle && rm -f /data/data/com.qf.vehicle/shared_prefs/centralstate_enable_db.xml"`

---

## 7. Hardware Troubleshooting Quick Table

| Symptom | Cause | Fast Fix |
| :--- | :--- | :--- |
| `auto_probe failed` / `Device ID: 0x11413102` | Stock OpenOCD flash driver used | Always use `openocd -f openocd_nuc131.cfg` + `python3 tools/flash/nuc131_flasher.py`. |
| `libusb_open failed` / Target not halting | Hung OpenOCD or ST-Link USB state | `pkill -9 openocd`; if still failing, ask user to replug ST-Link USB. |
| `can0: No such device` | SLCAN unplugged or `slcand` exited | Run `../simulator/slcan.sh` or ask user to reconnect CAN adapter. |
| `RD4 resets on CD spinup (5E0#20 1E)` | Bench 12V transient current drop | Expected bench power behavior; `canbox-core` absorbs `00 00 00 00` reboot frames. |
| Telemetry missing in Simulator mode | Module disabled in `config.yml` or gated in `signal-db` | Check `candump can0,<id>:7FF`; verify `config.yml` and `required_modules` in `signal-db/*.yaml`. |
| `PC=0xFFFFFFFE` / HardFault Lockup on boot | Partial/hybrid app flash (vector table vs code mismatch) | Dump SRAM + flash first (§4.5), then re-flash app at `0x2000`. Updated bootloader (`hiworld_iap_nuc131.c`) & `nuc131_flasher.py` defer `0x2000..0x2007` commit until EOF/final page so interrupted updates stay in `'U'` recovery mode. |
