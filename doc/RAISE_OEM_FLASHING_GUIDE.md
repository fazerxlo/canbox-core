# Raise OEM CAN Box (NUC131) — Erase, Bootloader & OpenCanbox Core Flashing Guide

Step-by-step procedure for unlocking a factory **Raise OEM CAN Box** (Nuvoton `NUC131SD2AE` / `NUC131SC2AE`, Cortex-M0, 64 KB APROM), installing the **Hiworld IAP Bootloader**, and flashing **OpenCanbox Core** (`raise_nuc131`).

---

## 1. Flash Partition Map & Build Targets

| Partition | PlatformIO Env | Linker Script | Flash Range | Size | Output Binary |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Hiworld IAP Bootloader** | `nuc131_bootloader` | `ldscripts/nuc131_bootloader.ld` | `0x00000000` – `0x00001FFF` | 8 KB | `.pio/build/nuc131_bootloader/program.bin` |
| **OpenCanbox Core App** | `raise_nuc131` | `ldscripts/nuc131_app.ld` | `0x00002000` – `0x0000FFFF` | 56 KB | `.pio/build/raise_nuc131/program.bin` |
| **Boot Token (SRAM)** | Shared | Reserved in both `.ld` files | `0x20000000` – `0x200000FF` | 256 B | Magic `0x55AA55AA` forces IAP mode |

> [!IMPORTANT]
> Do **not** use the `nuc131_cbox` PlatformIO environment for this procedure. `nuc131_cbox` builds a standalone application linked at `0x00000000` without the IAP bootloader. Always use `nuc131_bootloader` + `raise_nuc131` (`-DAPP_BASE_OFFSET=0x2000`).

---

## 2. Prerequisites & Hardware Wiring

### Software
* PlatformIO CLI (`pio` or `~/.platformio/penv/bin/pio`)
* `openocd` (with `interface/stlink-dap.cfg` and `target/numicro.cfg`)
* Python 3 (`pyserial` required only for optional UART IAP flashing)

### ST-Link V2 to Raise PCB SWD Pads
Connect the ST-Link V2 programmer to the 4-pin SWD header/pads on the Raise PCB:

| ST-Link V2 Pin | Raise PCB Pad | Notes |
| :--- | :--- | :--- |
| `SWCLK` | `ICE_CLK` | SWD Clock |
| `SWDIO` | `ICE_DAT` | SWD Data |
| `GND` | `GND` | Common ground (always required) |
| `3.3V` | `3.3V` | Connect **only** if the box is not powered via 12V bench supply |

> [!WARNING]
> Do not back-feed `3.3V` from the ST-Link if the Raise box is already powered by a 12V bench supply or vehicle harness—use `SWCLK`, `SWDIO`, and `GND` only when externally powered.

---

## 3. Build Bootloader & Application

Run from the repository root:

```bash
# Build Hiworld IAP Bootloader (0x0000)
~/.platformio/penv/bin/pio run -s -e nuc131_bootloader

# Build OpenCanbox Core Application (0x2000)
~/.platformio/penv/bin/pio run -s -e raise_nuc131
```

Optional custom version string (reported to the Android Head Unit via Hiworld command `0xF0`):

```bash
CANBOX_BUILD_VERSION="CANBOX-CORE-V1.0.0" ~/.platformio/penv/bin/pio run -s -e raise_nuc131
```

---

## 4. First-Time Conversion (New Factory-Locked Raise OEM Box)

> [!CAUTION]
> **Never** use OpenOCD's `flash write_image` on NUC131 (Part ID `0x11413102`) or stock `interface/stlink.cfg`. Always use `openocd_nuc131.cfg` and `tools/nuc131_flasher.py`, which program flash directly via NUC131 FMC ISP registers and isolate the buzzer/CAN transceiver during SWD halt.

### Step 1: Verify SWD Connection & Chip ID
Ensure no stale OpenOCD instance is running, then probe the MCU Part ID register (`0x50000000`):

```bash
pkill -x openocd 2>/dev/null || true
openocd -f openocd_nuc131.cfg -c "init; halt; mdw 0x50000000 1; shutdown"
```

Expected output:
```text
Info : SWD DPIDR 0x0bb11477
Info : [NuMicro.cpu] Cortex-M0 r0p0 processor detected
0x50000000: 11413102
```

`0x11413102` confirms `NUC131SD2AE` / `NUC131SC2AE`.

### Step 2: One-Time Factory Unlock & Mass Chip Erase
Factory Raise CAN boxes ship with Nuvoton Security Lock enabled (`CONFIG0` bit 1 = `0`), which blocks SWD flash reads (all reads return `0xFFFFFFFF`) and writes.

Run a full chip erase to clear the security lock (erases APROM, LDROM, and User Config):

```bash
openocd -f openocd_nuc131.cfg -c "init; halt; numicro chip_erase; shutdown"
```

> [!TIP]
> After `numicro chip_erase`, **power-cycle** the Raise box (disconnect and reconnect 3.3V or 12V) so the NUC131 reloads the unlocked `CONFIG0` from flash before programming.

### Step 3: Flash Bootloader (`0x0000`) and Application (`0x2000`)
`tools/nuc131_flasher.py` automatically starts `openocd -f openocd_nuc131.cfg -d0` in the background if not already running, writes each 512-byte page via FMC ISP, flushes the flash cache, verifies written pages, clears the SRAM boot token (`0x20000000`), and issues `reset run`.

Pass `--full` on a freshly erased chip to force full-image programming and full verification:

```bash
# 1. Flash Hiworld IAP Bootloader at 0x0000
python3 tools/nuc131_flasher.py .pio/build/nuc131_bootloader/program.bin 0x0000 --full

# 2. Flash OpenCanbox Core Application at 0x2000
python3 tools/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000 --full
```

Confirm both commands end with:
```text
[+] Flash at 0x00000000 VERIFIED SUCCESSFULLY!
[+] Flash at 0x00002000 VERIFIED SUCCESSFULLY!
```

### Step 4: Verify Live MCU Execution & Stop OpenOCD
Run the diagnostic CLI to confirm the application is running cleanly and stop the background OpenOCD daemon so the ST-Link can be disconnected:

```bash
python3 tools/nuc131_diag.py --stop-openocd
```

*(Alternatively, run `pkill -x openocd` manually when finished.)*

---

## 5. Subsequent Firmware Updates (After Initial Conversion)

Once the Hiworld IAP bootloader is resident at `0x0000`, you do **not** need to repeat `numicro chip_erase` or re-flash the bootloader unless the bootloader code itself changes.

### Option A: Fast Differential Flash over ST-Link
Omit `--full` so `tools/nuc131_flasher.py` skips unchanged 512-byte pages:

```bash
~/.platformio/penv/bin/pio run -s -e raise_nuc131 && \
python3 tools/nuc131_flasher.py .pio/build/raise_nuc131/program.bin 0x2000
```

### Option B: Serial IAP Update over UART (No ST-Link Required)
Connect a USB-UART adapter (38,400 baud, 8N1) to the CAN box Head Unit UART TX/RX lines:

```bash
# Auto-build raise_nuc131, pack .iap, trigger 0xE0 bootloader mode, and flash (~7 s)
./tools/flash_hiworld_serial.py --port /dev/ttyUSB1

# Or flash a pre-built binary without rebuilding
./tools/flash_hiworld_serial.py --bin .pio/build/raise_nuc131/program.bin --no-build --port /dev/ttyUSB1
```

### Option C: In-Vehicle USB Upgrade via Android Head Unit UI
1. Pack the application into a Hiworld `.iap` container:
   ```bash
   python3 tools/pack_hiworld_iap.py .pio/build/raise_nuc131/program.bin -o can_app.iap
   ```
2. Format a USB flash drive as **FAT32**, create a root folder named `canmcuupdata`, and copy `can_app.iap` inside (`<USB>/canmcuupdata/can_app.iap`).
3. Plug the USB drive into the Head Unit, open **Car Settings / Car Info -> Version**, tap the highlighted CAN MCU update icon, and confirm.

---

## 6. Head Unit Verification

1. Connect the flashed CAN box to the Android Head Unit (38,400 baud, 8N1) and power up.
2. Open Android **Factory Settings** (password `126` or `3368`) and select protocol:
   **Hiworld -> PSA Peugeot Citroen -> Peugeot 407**.
3. Open **Car Settings -> Version / CAN Box Info** and verify the reported version matches `CANBOX-CORE-V<timestamp>` (or your custom `CANBOX_BUILD_VERSION`).

---

## 7. Troubleshooting

| Symptom | Cause | Fix |
| :--- | :--- | :--- |
| Flash verification fails / reads `0xFFFFFFFF` right after `chip_erase` | NUC131 still using cached locked `CONFIG0` | Power-cycle the Raise box once, then re-run Step 3 with `--full`. |
| `auto_probe failed` / `Device ID: 0x11413102` | Stock OpenOCD `flash write_image` used | Use `openocd_nuc131.cfg` + `python3 tools/nuc131_flasher.py` only. |
| `libusb_open failed` or target fails to halt | Hung OpenOCD process or ST-Link USB glitch | Run `pkill -9 openocd`; if still failing, unplug and replug the ST-Link USB adapter. |
| Box boots into bootloader or does not start app | Flashed `nuc131_cbox` instead of `raise_nuc131`, or wrong offset | Re-flash `nuc131_bootloader` at `0x0000` and `raise_nuc131` at `0x2000` with `--full`. |
| Buzzer sounds or CAN bus glitches during flashing | Missing GPIO isolation on halt | Always use `openocd_nuc131.cfg` (silences buzzer and forces CAN transceiver standby on `reset-init`). |
