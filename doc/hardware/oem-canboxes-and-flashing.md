# OEM CAN Box Hardware, Power Management & Flashing Guide

This guide documents the physical hardware architecture, SRAM/Flash memory layout, bus-safety isolation, `< 35 µA` deep-sleep state machine, and step-by-step flashing workflows for commercial OEM CAN boxes (**Raise NUC131**, **Hiworld STM32F105**, **SimpleSoft STM32F103**) and DIY targets (**ESP32**).

---

## 1. Supported Hardware Targets Overview

| Target Hardware | MCU & Core | Flash / Physical SRAM | PlatformIO Env | CAN & UART Peripherals | Implementation Status |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Raise OEM CAN Box** (`RZ-PSA15` / `B2_GM_RZ_64`) | Nuvoton `NUC131SD2AE` / `SC2AE` (Cortex-M0 @ `48–50 MHz`, Part ID `0x11413102`) | `64 KB` APROM (`8 KB` BL + `56 KB` App) / **`8 KB` SRAM** | `nuc131_bootloader` + `raise_nuc131` | Bosch `C_CAN` (`CAN0`) + `UART0` (`38,400 8N1`) | **Production In-Car Verified** (SWD, UART `0xE0` IAP, USB `.iap`, `< 35 µA` Deep Sleep) |
| **Hiworld OEM CAN Box** | ST `STM32F105xC` (Cortex-M3 @ `72 MHz`) | `256 KB` Flash (App @ `0x08007000`) / `64 KB` SRAM | `hiworld_stm32f105` | `bxCAN` (`CAN1`) + `USART1` | **Supported** (Builds behind factory Hiworld `28 KB` IAP bootloader) |
| **SimpleSoft / DIY BluePill** | ST `STM32F103C8` (Cortex-M3 @ `72 MHz`) | `64–128 KB` Flash (`0x08000000`) / `20 KB` SRAM | `stm32_cbox` | `bxCAN` (`PA11`/`PA12`) + `USART1` (`PA9`/`PA10`) | **Bench Verified** *(Note: `IWDG` cannot pause in `__WFI()`; add periodic wake-feed before permanent `+12V` car wiring)* |
| **DIY ESP32 Node** | Espressif `ESP32` (`240 MHz`) | `4 MB` Flash / `520 KB` SRAM | `esp32_cbox` | `TWAI` + `UART1` | **Bench Supported** ([hal_can_esp32.c](../../src/hal/hal_esp32/hal_can_esp32.c)) |

---

## 2. Nuvoton NUC131 Hardware Architecture (`hal_nuc131`)

### 2.1 Flash Partition Map & 8 KB Physical SRAM Ceiling

Commercial Raise/Hiworld NUC131 chips physically contain **`8 KB` (`8,192 B`) SRAM** (`0x20000000`–`0x20001FFF`), despite generic board manifests reporting `16 KB`. Both linker scripts ([nuc131_bootloader.ld](../../ldscripts/nuc131_bootloader.ld) and [nuc131_app.ld](../../ldscripts/nuc131_app.ld)) enforce `7,936 B` usable application SRAM after reserving a `256 B` shared boot-token page.

| Memory Region | Address Range | Size | Owner & Purpose |
| :--- | :--- | :---: | :--- |
| **Hiworld IAP Bootloader** | `0x00000000` – `0x00001FFF` | `8 KB` | Primary vector table, `'U'` / `0x19780217` unlock, 136-byte `.iap` stream de-obfuscator, FMC programmer ([hiworld_iap_nuc131.c](../../src/nuc131_hiworld_bootloader/hiworld_iap_nuc131.c)) |
| **OpenCanbox Core App** | `0x00002000` – `0x0000FFFF` | `56 KB` | Remapped vector table (`FMC_ISPCMD = 0x2E` `VECMAP` on Cortex-M0, which lacks `SCB->VTOR`), C99 runtime ([startup_app.S](../../src/hal/hal_nuc131/startup_app.S)) |
| **SRAM IAP Boot Token** | `0x20000000` – `0x200000FF` | `256 B` | Magic word `0x55AA55AA` at `0x20000000` triggers IAP mode across `NVIC_SystemReset()` ([hiworld_iap_nuc131.h](../../include/bootloader/hiworld_iap_nuc131.h)) |
| **Usable `.data` + `.bss` + Stack** | `0x20000100` – `0x20001FFF` | `7,936 B` | Static budget capped at `<= 6,400 B` (current `raise_nuc131` build uses `~3,632 B`, leaving `~4.3 KB` stack headroom for nested `CAN0`/`UART02` ISRs) |

### 2.2 GPIO Pinout (`Raise PSA-RZ-15` vs `STM32F103`)

Pin mappings are isolated inside [hal_gpio_nuc131.c](../../src/hal/hal_nuc131/hal_gpio_nuc131.c), [hal_can_nuc131.c](../../src/hal/hal_nuc131/hal_can_nuc131.c), [hal_uart_nuc131.c](../../src/hal/hal_nuc131/hal_uart_nuc131.c), and [hal_gpio_stm32.c](../../src/hal/hal_stm32/hal_gpio_stm32.c):

| Logical Signal (`hal_gpio_pin_t`) | Raise NUC131 Pin | STM32 (`stm32_cbox`) Pin | Electrical Behavior & Safety Notes |
| :--- | :---: | :---: | :--- |
| **CAN RX / TX** | `PD.6` / `PD.7` | `PA11` / `PA12` | Comfort CAN transceiver (`125 kbps`); `NUC131` enforces `PD.7 = 1` recessive GPIO before `SYS_GPD_MFP` switch |
| **Head Unit UART RX / TX** | `PB.0` / `PB.1` | `PA10` / `PA9` | `UART0` / `USART1` (`38,400 8N1`); `PB.0` falling-edge wake armed only when idle `HIGH` |
| `GPIO_PIN_CAN_STBY` | `PC.3` | `PB6` | Transceiver Standby (`0` = Active, `1` = Low-Power Standby / TX Isolated) |
| **Transceiver Rail Enables** | `PC.0,1,2,6,7` | — | Driven `HIGH` push-pull on Raise PCB during active operation |
| **On-Board Piezo Buzzer** | `PB.3`, `PB.12` | — | Held `HIGH` push-pull at boot and in [openocd_nuc131.cfg](../../openocd_nuc131.cfg) to silence parking-chime circuit |
| `GPIO_PIN_HEADUNIT_POWER` (`ACC`) | `PA.8` | `PB9` | High-side `+12V` (`10–50 mA`, Red harness wire): wakes/suspends Android OS from derived `ignition_state` |
| `GPIO_PIN_ILL_OUT` (`ILL`) | `PA.9` | `PC13` | High-side `+12V` (Orange harness wire): triggers Head Unit night dimming & button backlights from CAN lights/dimmer |
| `GPIO_PIN_BRAKE_OUT` (`PARK`) | `PA.12` | `PB8` | Handbrake line (held `LOW` / safe default) |
| `GPIO_PIN_REVERSE_OUT` (`REV`) | `PA.13` | `PB5` | High-side `+12V` (`BACK` Brown/Pink wire): zero-latency hardware video MUX + `BACKCAR_START` trigger asserted directly on CAN RX |
| `GPIO_PIN_IGNITION_IN` | `PA.0` | `PB12` | Discrete ignition sense / wakeup input |

> [!NOTE]
> CAN2004 vehicles (such as the Peugeot 407) expose only permanent Battery `+12V`, `GND`, and Comfort CAN at the Quadlock radio connector. [can_router.c](../../src/core/can_router.c) synthesizes `ACC`, `ILL`, and zero-latency `REVERSE` onto the CAN box's discrete high-side transistor outputs, automatically dropping `ACC` when bus sleep or sniffer inactivity timeouts expire.

### 2.3 Comfort CAN Fail-Silent Startup & Fault Isolation

To prevent corrupting a `125 kbps` PSA Comfort CAN bus during hot-plug, cold battery boot, or SWD resets, [hal_can_nuc131.c](../../src/hal/hal_nuc131/hal_can_nuc131.c) enforces three hardware safeguards:

1. **Double Pin Isolation on Reset/Fault:** `Reset_Handler`, `Default_Handler`, `hal_can_init()`, and [openocd_nuc131.cfg](../../openocd_nuc131.cfg) (`halted` / `reset-init`) immediately decouple `SYS_GPD_MFP[7:6] = 0`, assert `PC.3 = 1` (transceiver standby), and drive `PD.7 = 1` (recessive) so a halted MCU can never clamp the bus dominant.
2. **Bosch C-CAN Hardware Silent Mode (`CAN_TEST_SILENT`):** On boot, wake, and `BOFF` recovery, `CAN0` (`BTIME = 0x2B97`, `SJW = 3 tq`) starts with `CAN_CON_TEST_Msk | CAN_TEST_SILENT_Msk` enabled and `hal_can_send()` blocked until `>= 2` valid Comfort CAN frames are received. Transitions out of `SILENT` enter `INIT` cleanly so bit timing is never toggled mid-frame.
3. **Pending TX Abort on `BOFF` & Sleep:** `hal_can_abort_pending_tx()` clears TX message objects `0..5` before entering deep sleep or recovering from Bus-Off so stale frames never burst onto a waking bus.

### 2.4 Three-Layer Deep Power-Down (`< 35 µA` @ Constant `+12V`)

Because automotive CAN boxes wire directly to permanent Battery `+12V` (Terminal 30), idling the Cortex-M0 at `48 MHz` would draw `15–35 mA` and drain a parked battery in two weeks. After total Comfort CAN silence (and auto-expiring `can_sniffer` inactivity guards), [hal_system_nuc131.c](../../src/hal/hal_nuc131/hal_system_nuc131.c) (`hal_system_enter_deep_sleep()`) shuts down three domains in sequence:

```mermaid
flowchart LR
    S1["1. External Outputs LOW (PA8 ACC, PA9 ILL, PA12 PARK, PA13 REV = 0V)"] --> S2["2. Transceiver Standby (Abort TX 0..5, PC3 = HIGH -> ~15 uA)"]
    S2 --> S3["3. Silicon PowerDown (Stop SysTick, arm PD6/PA0/PB0 wake, SLEEPDEEP + WFI -> <20 uA)"]
    S3 --> W["Wake Edge (Comfort CAN PD6, IGN PA0, or idle-HIGH UART PB0)"]
    W --> R["Restore PLL, SysTick & Fail-Silent CAN0 Listen"]
```

---

## 3. Native Hiworld IAP Bootloader Protocol (`0x0000` -> `0x2000`)

Replacing the factory Raise firmware with `nuc131_bootloader` + `raise_nuc131` lets a physical Raise NUC131 box operate as a native **Hiworld** CAN box, supporting standard Android Head Unit (`com.qf.vehicle` / `WcVehicleBoxUpgrade`) upgrades via `can_app.iap` without modified APKs:

```mermaid
sequenceDiagram
    participant HU as Android Head Unit / Serial Flasher
    participant APP as raise_nuc131 App (0x2000)
    participant BL as nuc131_bootloader (0x0000)

    HU->>APP: 5A A5 03 E0 00 00 E2 (IAP Upgrade Trigger)
    APP->>APP: Write 0x55AA55AA to 0x20000000 & NVIC_SystemReset()
    BL->>BL: Detect token, assert PC3 = HIGH (CAN Standby)
    BL->>HU: 0x55 ('U' Unlock Prompt)
    HU->>BL: 19 78 02 17 (4-Byte Unlock Key)
    BL->>BL: Erase APROM 0x2000..0xFFFF via FMC ISP
    BL->>HU: 42 53 ('B', 'S' Ready)
    HU->>BL: Record 0 (136 B header + 4-byte XOR/additive cipher key)
    BL->>HU: 0x53 ('S' ACK)
    HU->>BL: Records 1..N (136 B: 128 B payload + seq + 32-bit sum)
    BL->>BL: Verify sum, de-obfuscate, program 128 B @ 0x2000 + (k-1)*128
    BL->>HU: 0x53 ('S' ACK per record) / 0x45 ('E' End)
    BL->>APP: Clear token, FMC VECMAP (0x2E) -> 0x2000, jump to Reset_Handler
```

### Bootloader Record Format & Anti-Brick Recovery

* **136-Byte `.iap` Record Verification:** Record `0` supplies a 4-byte cipher key in bytes `132..135`. Each subsequent record `k` carries `128 B` of obfuscated firmware (`plain[i] = (cipher[i] - i - key[i % 4]) & 0xFF`), sequence index, and a 32-bit additive checksum across bytes `0..131`, programmed to `0x2000 + (k - 1) * 128`.
* **Unbrickable Dual-Trigger Boot:** On cold power-up without the `0x55AA55AA` SRAM token, [hiworld_iap_nuc131.c](../../src/nuc131_hiworld_bootloader/hiworld_iap_nuc131.c) validates the application vector table (`MSP` @ `0x2000` inside `0x20000400..0x20002000`, odd Thumb `Reset_Handler` @ `0x2004` inside `0x00002000..0x0000FFFF`) while holding `PC.3 = HIGH` (CAN standby). If flash was interrupted mid-update, the bootloader stays in IAP mode permanently and emits `'U'` (`0x55`) every `1,000 ms` until recovery completes; even with a valid app, a `500 ms` cold-boot `UART0` listen window catches `0x5A` recovery triggers.

---

## 4. First-Time Raise OEM Box Conversion (ST-Link V2 SWD)

### SWD Wiring (`ST-Link V2` <-> `Raise PCB`)

| ST-Link V2 Pin | Raise PCB Pad | Wiring Rule |
| :--- | :---: | :--- |
| `SWCLK` | `ICE_CLK` | Always connect |
| `SWDIO` | `ICE_DAT` | Always connect |
| `GND` | `GND` | Always connect common ground |
| `3.3V` | `3.3V` | Connect **only** on an unpowered bare PCB; **never** connect when powered via `+12V` harness |

> [!CAUTION]
> **Never** run OpenOCD `flash write_image` or stock `interface/stlink.cfg` on NUC131 (`Part ID 0x11413102`). Always use [openocd_nuc131.cfg](../../openocd_nuc131.cfg) and [nuc131_flasher.py](../../tools/flash/nuc131_flasher.py), which program APROM through NUC131 FMC ISP registers while holding the CAN transceiver and piezo buzzer isolated.

### Step-by-Step Factory Unlock & Initial Flash

```bash
# 1. Build both the 8 KB Hiworld IAP bootloader (0x0000) and 56 KB application (0x2000)
pio run -s -e nuc131_bootloader
pio run -s -e raise_nuc131

# 2. Confirm SWD communication and NUC131 Part ID (expect 0x50000000: 11413102)
pkill -x openocd 2>/dev/null || true
openocd -f openocd_nuc131.cfg -c "init; halt; mdw 0x50000000 1; shutdown"

# 3. One-time factory security unlock & full chip erase (clears locked CONFIG0)
openocd -f openocd_nuc131.cfg -c "init; halt; numicro chip_erase; shutdown"
```

> [!IMPORTANT]
> **Power-cycle** the Raise CAN box once immediately after `numicro chip_erase` so the NUC131 reloads the unlocked `CONFIG0` register before flashing.

```bash
# 4. Flash bootloader at 0x0000 and application at 0x2000 (--full verifies all pages)
./tools/flash/nuc131_flasher.py .pio/build/nuc131_bootloader/program.bin 0x0000 --full
./tools/flash/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000 --full

# 5. Inspect live MCU state & stop the background OpenOCD daemon
./tools/flash/nuc131_diag.py --stop-openocd
```

---

## 5. Subsequent Firmware Updates (3 Methods)

Once `nuc131_bootloader` is installed at `0x0000`, never repeat `chip_erase` unless changing the bootloader itself.

### Method A: Fast Differential or SRAM-Stub SWD Flash (`< 2 s`)

```bash
pio run -s -e raise_nuc131 && \
./tools/flash/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000 --fast
```

*(Omit `--fast` to use page-diff OpenOCD ISP mode, which automatically skips unchanged 512-byte pages.)*

### Method B: Direct Serial UART IAP (`~7 s`, No ST-Link Needed)

Connect a `3.3V`/`5V` USB-UART adapter (`38,400 8N1`) to the CAN box Head Unit TX/RX pins and run [flash_hiworld_serial.py](../../tools/flash/flash_hiworld_serial.py):

```bash
./tools/flash/flash_hiworld_serial.py --port /dev/ttyUSB1
```

### Method C: In-Car USB Upgrade via Android Head Unit UI

Use [update_canbox_usb.py](../../tools/flash/update_canbox_usb.py) to compile `raise_nuc131`, pack the obfuscated `can_app.iap` container, and copy it directly to a FAT32 USB drive under `canmcuupdata/can_app.iap` (or emit a standalone file via `-o can_app.iap`):

```bash
# Build & deploy directly to a mounted FAT32 USB flash drive
./tools/flash/update_canbox_usb.py --create-dir

# Or generate can_app.iap locally without mounting USB media
./tools/flash/update_canbox_usb.py -o can_app.iap
```

Insert the USB drive into the Android Head Unit, configure **Factory Settings -> Protocol -> Hiworld -> PSA -> Peugeot 407**, open **Car Settings -> Version**, and trigger the CAN MCU update. Verify the displayed version string matches `CANBOX-CORE-V<timestamp>`.

---

## 6. Flashing STM32 (`stm32_cbox` / `hiworld_stm32f105`) & ESP32 Targets

* **STM32F103 (`stm32_cbox` @ `0x08000000`):** Connect ST-Link V2 (`SWDIO`, `SWCLK`, `GND`) or UART1 (`BOOT0=1` on `PA9`/`PA10`):
  ```bash
  pio run -s -e stm32_cbox
  openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program .pio/build/stm32_cbox/firmware.bin 0x08000000 verify reset exit"
  # Or via factory UART ROM bootloader (BOOT0=1): stm32flash -w .pio/build/stm32_cbox/firmware.bin -v -g 0x08000000 /dev/ttyUSB0
  ```
* **Commercial Hiworld OEM Box (`hiworld_stm32f105` @ `0x08007000`):** Preserves the factory `28 KB` Hiworld bootloader at `0x08000000..0x08006FFF`:
  ```bash
  pio run -s -e hiworld_stm32f105
  openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program .pio/build/hiworld_stm32f105/firmware.bin 0x08007000 verify reset exit"
  ```
* **ESP32 (`esp32_cbox`):** Flash over USB-UART via `pio run -e esp32_cbox -t upload`.

---

## 7. Troubleshooting

| Symptom | Root Cause | Resolution |
| :--- | :--- | :--- |
| Flash reads `0xFFFFFFFF` or fails verify right after `chip_erase` | NUC131 cached locked `CONFIG0` across warm reset | Disconnect power completely (`3.3V` and `12V`), reconnect, and re-run Step 4 with `--full` |
| `auto_probe failed` / `Device ID: 0x11413102` | Invoked OpenOCD `flash write_image` directly | Program strictly through `./tools/flash/nuc131_flasher.py` |
| Box stays in bootloader or fails to jump to app | Flashed `nuc131_cbox` (`0x0000` link base) instead of `raise_nuc131` (`0x2000`) | Re-flash `nuc131_bootloader` @ `0x0000` and `raise_nuc131` @ `0x2000` |
| `libusb_open failed` or SWD halt timeout | Stale background `openocd` daemon or hung ST-Link probe | Run `pkill -9 openocd`; replug ST-Link USB if needed |
| Buzzer chirps or Comfort CAN errors during SWD debug | Custom OpenOCD invocation bypassed board config | Always pass `-f openocd_nuc131.cfg` or inspect via `./tools/flash/nuc131_diag.py` |

---

## 8. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/flash/nuc131_flasher.py](../../tools/flash/nuc131_flasher.py) | OpenOCD SWD FMC flasher supporting differential ISP, `--full`, and `< 2 s` `--fast` SRAM stub modes |
| [tools/flash/nuc131_diag.py](../../tools/flash/nuc131_diag.py) | Non-destructive live NUC131 SWD register, CAN `TEC`/`LEC`, and sleep/wake inspector |
| [tools/flash/flash_hiworld_serial.py](../../tools/flash/flash_hiworld_serial.py) | Direct `38,400` baud UART Hiworld IAP updater (`Cmd 0xE0` trigger + `.iap` streaming) |
| [tools/flash/update_canbox_usb.py](../../tools/flash/update_canbox_usb.py) | Builds `raise_nuc131`, packs obfuscated `can_app.iap`, and writes USB `canmcuupdata/` |
| [tools/bench/check_nuc131_bench.py](../../tools/bench/check_nuc131_bench.py) | Preflight verifier for ST-Link SWD, `can0`, and UART bench connectivity |
| [tools/peugeot_407/hil_preinstall.py](../../tools/peugeot_407/hil_preinstall.py) | 8-scenario pre-car HIL suite validating sleep, GPIO, coexistence, and `0xE0` IAP handoff |
