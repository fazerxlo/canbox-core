# Linux Build, Compile Matrix & Local `vcan0` Simulation

OpenCanbox Core targets a **Linux host environment** for compilation, Unity unit/integration testing, SocketCAN (`vcan0` / `can0`) simulation, and ST-Link / UART hardware benches.

---

## 1. Linux Host Prerequisites & `udev` Setup

### System & Python Packages

Install native GCC, Linux SocketCAN utilities, OpenOCD (with ST-Link and NuMicro support), and Python bench dependencies from [tools/requirements.txt](../../tools/requirements.txt):

```bash
sudo apt update
sudo apt install build-essential can-utils openocd picocom python3-pip python3-venv
pip install -r tools/requirements.txt
```

> [!TIP]
> If PlatformIO is installed inside its dedicated virtual environment (`~/.platformio/penv/bin/pio`), all scripts in `tools/build/` locate it automatically even when `pio` is not on your shell `PATH`.

### Serial Group Permissions & USB Adapter Discovery

Grant your Linux user non-root access to USB-UART adapters (`ttyUSB*`, `ttyACM*`) and ST-Link V2 SWD probes:

```bash
sudo usermod -aG dialout,plugdev "$USER"
```

Log out and back in after group changes. On multi-adapter benches, [canbox_usb_ports.py](../../tools/bench/canbox_usb_ports.py) resolves dynamic `/dev/ttyUSB*` numbering automatically by USB `VID:PID`:

| Bench Role | Adapter Chipset | USB `VID:PID` | Default Interface / Symlink |
| :--- | :--- | :---: | :--- |
| **Comfort CAN (`slcand`)** | QinHeng `CH340` USB-CAN | `1A86:7523` | `can0` (`125 kbps` via [slcan.sh](../../tools/bench/slcan.sh)) |
| **CANbox UART** | FTDI `FT232R` | `0403:6001` | Auto-discovered (or `/dev/ttyRealCanbox` udev symlink) |
| **Android Head Unit UART** | Prolific `PL2303` | `067B:2303` | Auto-discovered by [canbox_e2e_logger.py](../../tools/bench/canbox_e2e_logger.py) |
| **SWD Programmer** | STMicroelectronics `ST-Link V2` | `0483:3748` | Driven via [openocd_nuc131.cfg](../../openocd_nuc131.cfg) |

---

## 2. Compile-Time Feature Matrix (`canbox_config.h`)

Memory-constrained OEM CAN boxes (`8 KB` physical SRAM on commercial NUC131 units) select a single vehicle profile and Head Unit protocol at compile time via [canbox_config.h](../../include/core/canbox_config.h), allowing dead-code elimination and placing the `256-byte` `O(1)` CAN ID filter bitmask in Flash `.rodata`. Host Linux environments default to `ALL` so unit and integration suites exercise every compiled profile and protocol in one binary.

| Preprocessor Macro | Allowed Values | Host Default | MCU Default (`platformio.ini`) | Effect |
| :--- | :--- | :--- | :--- | :--- |
| `CANBOX_PROFILE` | `CANBOX_PROFILE_ALL` (`0`)<br>`CANBOX_PROFILE_PSA_407` (`1`)<br>`CANBOX_PROFILE_VAG_PQ35` (`2`) | `CANBOX_PROFILE_ALL` | `CANBOX_PROFILE_PSA_407` | Selects active L2 decoder table (`CANBOX_IS_SINGLE_PROFILE` pins filter bitmask to Flash) |
| `CANBOX_PROTOCOL` | `CANBOX_PROTO_ALL` (`0`)<br>`CANBOX_PROTO_HIWORLD` (`1`)<br>`CANBOX_PROTO_RAISE` (`2`)<br>`CANBOX_PROTO_BAGOO` (`3`) | `CANBOX_PROTO_ALL` | `CANBOX_PROTO_HIWORLD` | Selects active L4/L5 protocol driver & strips unused builders |
| `CANBOX_ENABLE_SNIFFER` | `0` or `1` | `1` | `1` | Enables `Cmd 0xD0`/`0xD1` delta CAN sniffer (`48` slots on `PLATFORM_NUC131`, `80` on host) |
| `CANBOX_BUILD_VERSION` | Environment variable (`CANBOX_VERSION` alias) | `CANBOX-CORE-V<YYYYMMDD.hhmmss>` | `CANBOX-CORE-V<YYYYMMDD.hhmmss>` | Injected by [generate_version.py](../../tools/build/generate_version.py) into [canbox_version.c](../../src/core/canbox_version.c) (`canbox_get_version()`) for `Cmd 0xF0` version replies |

---

## 3. PlatformIO Environments & Verification Workflow

All targets are defined in [platformio.ini](../../platformio.ini). Always pass `-s` (silent) when invoking `pio run` directly to keep build output compact.

| Environment | Platform / HAL | Flash Base | Purpose & Build / Run Command |
| :--- | :--- | :---: | :--- |
| `native_test_runner` | Linux (`hal_native` + `FAST_VIRTUAL_TIME`) | Host | Unity L2/L5 unit tests ([test_protocol_parser/](../../test/test_protocol_parser/)): `./tools/build/test_fast.sh` |
| `integration_test` | Linux (`hal_native` + `FAST_VIRTUAL_TIME`) | Host | End-to-end CAN-to-UART scenario suite ([test_integration/](../../test/test_integration/)): `./tools/build/test_fast.sh -e integration_test` |
| `native_test` | Linux SocketCAN + PTY (`hal_native`) | Host | Live Linux SocketCAN daemon (`vcan0` / `can0` <-> `/tmp/ttyCanbox`): `pio run -s -e native_test` |
| `nuc131_bootloader` | Nuvoton Cortex-M0 ([nuc131_hiworld_bootloader/](../../src/nuc131_hiworld_bootloader/)) | `0x00000000` (`8 KB`) | Standalone Hiworld-compatible UART/USB IAP bootloader: `pio run -s -e nuc131_bootloader` |
| `raise_nuc131` | Nuvoton Cortex-M0 (`hal_nuc131`) | `0x00002000` (`56 KB`) | Production app for Raise NUC131 OEM boxes with IAP bootloader: `pio run -s -e raise_nuc131` |
| `nuc131_cbox` | Nuvoton Cortex-M0 (`hal_nuc131`) | `0x00000000` (`64 KB`) | Bare-metal NUC131 build without IAP bootloader offset: `pio run -s -e nuc131_cbox` |
| `stm32_cbox` | STM32F103C8 (`hal_stm32` LL) | `0x08000000` | Generic STM32F103 / SimpleSoft CAN box target: `pio run -s -e stm32_cbox` |
| `hiworld_stm32f105` | STM32F105xC (`hal_stm32` LL) | `0x08007000` | Commercial Hiworld STM32F105 app behind factory bootloader: `pio run -s -e hiworld_stm32f105` |
| `esp32_cbox` | ESP-IDF TWAI (`hal_esp32`) | ESP32 App | DIY ESP32 CAN transceiver target: `pio run -s -e esp32_cbox` |

### Fast Iterative Testing vs Full Gate

```bash
# Fast unit test loop (~1-2 s); pass -f <filter> or -e integration_test as needed
./tools/build/test_fast.sh

# Full parallel CI gate (unit + integration + STM32 + NUC131 + SRAM budget check)
./tools/build/verify_all.sh

# Optional: embed an explicit release version string for Cmd 0xF0
CANBOX_BUILD_VERSION="CANBOX-CORE-V1.0.0" pio run -s -e raise_nuc131
```

`integration_test` uses the virtual-time CSV replay engine ([can_log_player.c](../../test/test_integration/can_log_player.c)) to execute 14-column microsecond captures (`Time Stamp,ID,Extended,Dir,Bus,LEN,D1..D8` in [test/test_integration/data/](../../test/test_integration/data/)) across Hiworld, Raise, and Bagoo drivers in `< 10 ms` without real-time sleeps.

> [!IMPORTANT]
> Never execute `.pio/build/native_test/program` inside automated test scripts expecting it to exit—`native_test` is an infinite SocketCAN event loop. All automated host assertions run in `native_test_runner` and `integration_test`.

---

## 4. Local Desktop Simulation (`vcan0` & `/tmp/ttyCanbox`)

The Linux HAL ([hal_can_linux.c](../../src/hal/hal_native/hal_can_linux.c) and [hal_uart_linux.c](../../src/hal/hal_native/hal_uart_linux.c)) binds to any SocketCAN interface and exposes a POSIX pseudo-terminal (or physical serial device) using three environment variables:

| Environment Variable | Default | Description |
| :--- | :--- | :--- |
| `CANBOX_CAN_IFACE` | `vcan0` | Linux SocketCAN interface (`vcan0` for virtual desktop testing, `can0` for physical SLCAN bench) |
| `CANBOX_UART_DEVICE` | *(unset -> PTY)* | When unset, allocates a POSIX PTY and symlinks `/tmp/ttyCanbox`; set to `/dev/ttyUSB*` to drive a physical Android Head Unit |
| `CANBOX_UART_BAUD` | `38400` | Serial baud override (`9600`, `19200`, `38400`, or `115200`) |

### Option A: Manual `vcan0` Frame Injection

Bring up `vcan0`, build and launch `native_test`, and inject raw PSA CAN2004 Comfort frames with `cansend`:

```bash
# Terminal 1: Create vcan0 and run the native firmware daemon
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan 2>/dev/null || true
sudo ip link set up vcan0
pio run -s -e native_test && CANBOX_CAN_IFACE=vcan0 ./.pio/build/native_test/program

# Terminal 2: Stream decoded Hiworld 0x5A 0xA5 frames from the virtual UART
xxd -c 16 < /tmp/ttyCanbox

# Terminal 3: Inject Ignition + Reverse (0x0F6), Door Open (0x220), and Dual-Zone HVAC (0x1E3)
# (Note: send >= 2 valid frames first so hardware/HAL fail-silent mode unlocks TX if needed)
cansend vcan0 0F6#8800000000000080
cansend vcan0 220#4000000000000000
cansend vcan0 1E3#0040161600000300
```

### Option B: Automated CSV Capture Replay & Bidirectional E2E Logging

Use [vcan_replay.py](../../tools/bench/vcan_replay.py) to replay recorded CSV traces (such as [test/test_integration/data/](../../test/test_integration/data/)) against `native_test`, or run [canbox_e2e_logger.py](../../tools/bench/canbox_e2e_logger.py) to bridge a live `can0` bench (`./tools/bench/slcan.sh`), native simulator, and physical Head Unit simultaneously with 5s (`L`) / 30s (`S`) lookback dumps:

```bash
# Replay CSV captures over vcan0 with automatic interface setup
./tools/bench/vcan_replay.py --iface vcan0 --auto-setup-vcan

# Drive a physical Android Head Unit directly from a USB-UART dongle (3.3V TTL: GND<->GND, TXD->HU RXD, RXD->HU TXD)
./tools/bench/vcan_replay.py --iface vcan0 --auto-setup-vcan --serial-port /dev/ttyUSB0 \
  --csv test/test_integration/data/lights_off_side_light_on_headlights_on.csv

# Or bring up physical 125 kbps SLCAN can0 and start the live E2E logger
./tools/bench/slcan.sh
./tools/bench/canbox_e2e_logger.py -y
```

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/build/test_fast.sh](../../tools/build/test_fast.sh) | Single-command Unity runner for `native_test_runner` and `integration_test` |
| [tools/build/verify_all.sh](../../tools/build/verify_all.sh) | Parallel verification gate across host tests, STM32, and NUC131 SRAM/build checks |
| [tools/build/generate_version.py](../../tools/build/generate_version.py) | PlatformIO pre-build hook generating `CANBOX_BUILD_VERSION` |
| [tools/build/code_map.py](../../tools/build/code_map.py) | Instant line-range locator for C symbols, CAN IDs, and UART commands |
| [tools/bench/vcan_replay.py](../../tools/bench/vcan_replay.py) | Local `vcan0` CSV capture replayer and `native_test` launcher |
| [tools/bench/slcan.sh](../../tools/bench/slcan.sh) | Managed `125 kbps` SLCAN `can0` bringup and `-k` teardown |
| [tools/bench/canbox_usb_ports.py](../../tools/bench/canbox_usb_ports.py) | Persistent USB `VID:PID` serial adapter discovery |
| [tools/bench/canbox_e2e_logger.py](../../tools/bench/canbox_e2e_logger.py) | Bidirectional SocketCAN + UART + native simulator E2E logger |
