# CAN Box Protocol Specification: Trip Computer & Engine Telemetry
## Topic 06: Peugeot 407 Trip Computer, Fuel Economy & Dynamics
**Document File:** `CANBOX_SPEC_HIWORLD_407_06_TRIP_COMPUTER_TELEMETRY.md`  
**Target Platform:** Pure C99 Embedded CAN Translator & Desktop Simulator  
**Vehicle Network:** Peugeot 407 (PSA Comfort CAN Bus @ 125 kbps, 11-bit Standard ID)  
**Primary Driver Protocol:** Hiworld (`0x5A 0xA5` sync header, additive sum checksum)  
**Cross-Compatible Protocols:** Raise (RZC `0x2E`), Bagoo (`0xD5`/`0xFD`), Simple Soft (XP `0x2E`)  
**Cross-Referenced Ground Truth:** `signal-db/trip.yaml` (`Msg221`, `Msg2A1`, `Msg261`), `signal-db/bsi.yaml` (`Msg0B6`, `Msg0F6`, `Msg161`), `QF_Canbus.apk` (`PeugeotDataParser.java`)

---

# 1. Functional Domain & Architecture Overview

In Peugeot 407 (PSA CAN2004 architecture), engine telemetry, odometer readings, ambient temperatures, and trip metrics are broadcast across the following core frames:
- **`0x0B6` (Fast Dynamic Data, 50 ms):** Engine RPM (bits 15..3 = RPM $\times 8$) and vehicle speed (uint16 scaled by 100 in km/h).
- **`0x0F6` (BSI Slow Data, 500 ms):** Ignition contact state (+APC: Byte 0 Bit 3, `0x88`=ON, `0x80`=OFF), engine coolant temperature ($\text{Raw} - 40^\circ\text{C}$), external ambient air temperature ($\text{Raw} \times 0.5 - 40^\circ\text{C}$), reverse gear status (Byte 7 Bit 7), wipers, and turn signals (blinkers).
- **`0x161` (BSI Gauges, 500 ms, DLC 7):** Oil temperature (`Byte 2`, `raw - 40` °C, `0xFF` invalid; proven by RT4 SW 8.31 `GEN_common.gph` `FBAR[18]` — note the analog combiné needle damps `81..145 °C` onto a center plateau), fuel level percentage (`Byte 3`), and oil level (`Byte 6`). Always enforce DLC 7 (never DLC 8).
- **`0x3A7` (Maintenance, 500 ms, DLC 8):** Distance to service = `B3..B4` big-endian u16 `* 20` km (`0xFFFF` invalid); real-car `10 00 80 03 DF 08 26 05` → 19820 km. Other bytes undecoded. Forwarded with `0x161` B6 (oil level RAW, scale unverified) in `Cmd 0xEB` Bytes 12..15 (`Length 0x10`): B12 = oil level raw, B13..B14 = `service_km` BE, B15 = flags (bit0 oil valid, bit1 service valid). See CUSTOMIZATIONS_AND_DIFFERENCES §3.3.C.
- **`0x036` (Network State & Illumination, 100 ms):** Comfort bus network lifecycle / Phase de vie (`Byte 4: 0x00=Sleep, 0x01=Awake, 0x02=Shutdown countdown, 0x03=Wakeup transition`), dashboard illumination enabled (Byte 3 Bit 5), and luminosity level.
- **`0x221` (Instantaneous Trip, 1000 ms):** Instantaneous fuel consumption ($0.1\text{ L/100km}$, Bytes 1..2 = `CONSO_INST`), cruising range / autonomy (km, Bytes 3..4 = `AUTONOMIE`), distance ($0.1\text{ km}$, Bytes 5..6), and stalk com button flags (Byte 0).
- **`0x2A1` (Trip 1 Historical, 1000 ms):** Mean speed (`B0` `uint8` km/h on monochrome EMF-C & 407 GT; RT4 color docs cite `B5..6` `uint16`), distance (km), and average consumption ($0.1\text{ L/100km}$).
- **`0x261` (Trip 2 Historical, 1000 ms):** Same format as Trip 1.

The CAN box translates these parameters into Hiworld trip computer packets (`Cmd 0x13`, `0x14`, `0x15`) and accepts touchscreen trip reset commands from the Android system to clear Trip 1 or Trip 2.

---

# 2. PSA CAN Bus Bitfield Specification

### 2.1 Fast Dynamic Telemetry Frame (`0x0B6`)
- **CAN ID:** `0x0B6` (DLC: 8, Period: 50 ms)
- `Bytes 0..1`: Engine RPM $\times 8$ (`(data[0]<<8 | data[1]) >> 3` gives RPM in rpm; `0xFFFF` = invalid/off).
- `Bytes 2..3`: Vehicle Speed in $\text{km/h} \times 100$ (`((data[2]<<8 | data[3]) / 100.0)`).
- `Byte 7`: Trailer constant (`0xD0`).

### 2.2 BSI Slow Data Frame (`0x0F6` - `BSI_SLOW_DATA`)
- **CAN ID:** `0x0F6` (DLC: 8, Period: 500 ms)
- `Byte 0`: BSI Status byte (`0x88` typical).
- `Byte 1`: Coolant Temperature in $^\circ\text{C} = \text{Raw} - 40$.
- `Byte 2..4`: Operational flags / Odometer ($0.1\text{ km}$ LSB, `0xFFFFFF` = invalid).
- `Byte 5`: External Ambient Temperature Raw in $^\circ\text{C} = \text{Raw} \times 0.5 - 40.0$.
- `Byte 6`: Filtered Ambient Temperature ($\text{Raw} \times 0.5 - 40.0$).
- `Byte 7`:
  - `Bit 7`: Reverse Gear ($1 = \text{Reverse}, 0 = \text{Forward}$)
  - `Bit 6`: Front Wipers ($1 = \text{Wiping}, 0 = \text{Off}$)
  - `Bit 1:0`: Blinkers ($0 = \text{None}, 1 = \text{Right}, 2 = \text{Left}, 3 = \text{Hazard}$)

### 2.3 Trip Computer Instantaneous Frame (`0x221`)
- **CAN ID:** `0x221` (DLC: 7, Period: 1000 ms)
- `Byte 0`: Bit 7 = Hide Fuel, Bit 6 = Hide Dist, Bit 3 = Com Stalk Right, Bit 0 = Com Stalk Left.
- `Bytes 1..2`: Instantaneous Fuel Consumption ($0.1\text{ L/100km}$, Big-Endian uint16, `0xFFFF` = stationary / `--.-`). Verified against live vehicle `can0` capture and OEM MDF decoding.
- `Bytes 3..4`: Cruising Range / Autonomy (km, Big-Endian uint16, `0xFFFF` = undefined / `--.-`).
- `Bytes 5..6`: Instantaneous Distance / Distance to Destination (Big-Endian uint16, `0xFFFF` = undefined / `--.-`).
> [!NOTE]
> **Direct Byte Alignment with Hiworld Wire Protocol:**
> In PSA CAN `0x221`, Bytes 1..2 contain **Instant Fuel** and Bytes 3..4 contain **Range**. OEM Hiworld PSA firmware (`ref_0x22_can_rx.c`) copies `data[1..6]` directly to `Cmd 0x13` payload bytes 0..5 (`p[0..1]` = Instant Fuel, `p[2..3]` = Range, `p[4..5]` = Dest Distance).
> [!NOTE]
> When the vehicle is stationary (speed < 30 km/h or stopped), PSA CAN 0x221 broadcasts `0xFFFF` in fuel and/or range. This is a valid display state and MUST NOT be dropped; commercial canbox units forward `5A A5 0A 13 FF FF FF FF FF FF 00 00 00 00 16` so the Head Unit displays `--.-`.

### 2.4 Trip Computer Historical Records 1 & 2 (`0x2A1` & `0x261`)
- **CAN IDs:** `0x2A1` (Trip 1), `0x261` (Trip 2) (DLC: 7, Period: 1000 ms)
- `Byte 0`: Mean Speed ($\text{km/h}$, uint8).
- `Bytes 1..2`: Distance Traveled (km, Big-Endian uint16).
- `Bytes 3..4`: Average Consumption ($0.1\text{ L/100km}$, Big-Endian uint16).
- `Bytes 5..6`: Driving Duration / Trip Elapsed Time (minutes, Big-Endian uint16).

---

# 3. Headunit Serial Protocol Mappings

### 3.1 Hiworld Instantaneous Telemetry (`Cmd 0x13` / `Handle.EcuInfoPage1`)
- **Sync Header:** `0x5A 0xA5`
- **Length ($L$):** `0x0A` (10 payload bytes)
- **Command ID:** `0x13` (`19` decimal / `Handle.EcuInfoPage1`)
- **Payload Layout (10 Bytes - Big Endian):**
  - `Byte 0..1`: Instantaneous Fuel Consumption ($0.1\text{ L/100km}$, e.g. `0x0044` = $6.8\text{ L/100km}$)
  - `Byte 2..3`: Cruising Range / Distance-to-Empty ($\text{km}$, e.g. `0x0280` = $640\text{ km}$)
  - `Byte 4..5`: Remaining Destination Distance / Target Mileage ($\text{km}$, e.g. `0x04B0` = $1200\text{ raw}$ / $120\text{ km}$, or `0x07F8` = $2040\text{ raw}$ / $204\text{ km}$)
  - `Byte 6..9`: Reserved / Padding (`0x00 0x00 0x00 0x00`)
- **Checksum:** `((Length + CmdID + sum(Payload)) - 1) & 0xFF`
- **Wire Frame:** `5A A5 0A 13 [10 Bytes] Checksum`

### 3.2 Hiworld Trip 1 Telemetry (`Cmd 0x14` / `Handle.EcuInfoPage2`)
- **Sync Header:** `0x5A 0xA5`
- **Length ($L$):** `0x0A` (10 payload bytes)
- **Command ID:** `0x14` (`20` decimal / `Handle.EcuInfoPage2`)
- **Payload Layout (10 Bytes - Big Endian):**
  - `Byte 0..1`: Average Fuel Consumption ($0.1\text{ L/100km}$)
  - `Byte 2`: Reserved (`0x00`)
  - `Byte 3`: Average Speed ($\text{km/h}$, `0xFF` = 0)
  - `Byte 4..5`: Trip Distance Traveled ($\text{km}$)
  - `Byte 6..9`: Reserved / Padding (`0x00 0x00 0x00 0x00`)
- **Checksum:** `((Length + CmdID + sum(Payload)) - 1) & 0xFF`
- **Wire Frame:** `5A A5 0A 14 [10 Bytes] Checksum`

### 3.3 Hiworld Trip 2 Telemetry (`Cmd 0x15` / `Handle.EcuInfoPage3`)
- **Sync Header:** `0x5A 0xA5`
- **Length ($L$):** `0x0A` (10 payload bytes)
- **Command ID:** `0x15` (`21` decimal / `Handle.EcuInfoPage3`)
- **Payload Layout (10 Bytes - Big Endian):**
  - `Byte 0..1`: Average Fuel Consumption ($0.1\text{ L/100km}$)
  - `Byte 2`: Reserved (`0x00`)
  - `Byte 3`: Average Speed ($\text{km/h}$, `0xFF` = 0)
  - `Byte 4..5`: Trip Distance Traveled ($\text{km}$)
  - `Byte 6..9`: Reserved / Padding (`0x00 0x00 0x00 0x00`)
- **Checksum:** `((Length + CmdID + sum(Payload)) - 1) & 0xFF`
- **Wire Frame:** `5A A5 0A 15 [10 Bytes] Checksum`

### 3.4 Hiworld Downlink Trip Reset & Navigation (`Cmd 0x1B` / `Command.ForwardEcuSetting`)
- **Sync Header:** `0x5A 0xA5`
- **Length ($L$):** `0x04`
- **Command ID:** `0x1B` (`27` decimal / `ForwardEcuSetting`)
- **Payload Layout (4 Bytes):**
  - `Byte 0`: Active/Visible Page (`0x01` = Instant, `0x02` = Trip 1, `0x03` = Trip 2)
  - `Byte 1`: Reset Target (`0x00` = Navigation only, `0x02` = Trip 1 Reset, `0x03` = Trip 2 Reset)
  - `Byte 2`: Command validity / enable flag (`0x01`)
  - `Byte 3`: Parameter mask (`0xFF`)
- **Wire Frames:**
  - View Instant: `5A A5 04 1B 01 00 01 FF 1F` (No CAN action)
  - View Trip 1: `5A A5 04 1B 02 00 01 FF 20` (No CAN action)
  - View Trip 2: `5A A5 04 1B 03 00 01 FF 21` (No CAN action)
  - Reset Trip 1: `5A A5 04 1B 02 02 01 FF 22` $\longrightarrow$ Injects CAN `0x167` with `8A 06 FF FF 7F FF 00 00` (**Check `payload[1] != 0x00`** to ignore tab navigation; OpenCanbox holds `0x8A` for 20 ticks / 2000 ms @ 100 ms cadence then clears the reset bit to `0A 06 FF FF 7F FF 00 00`; `B4..B5 = 7F FF` per RT4 SW 8.31 `MSG_Emission_Default_Values_Tab[8]`)
  - Reset Trip 2: `5A A5 04 1B 03 03 01 FF 24` $\longrightarrow$ Injects CAN `0x167` with `4C 06 FF FF 7F FF 00 00` (OpenCanbox holds `0x4C` for 20 ticks / 2000 ms @ 100 ms cadence then clears the reset bit to `0C 06 FF FF 7F FF 00 00`; `B4..B5 = 7F FF` per RT4 SW 8.31 `MSG_Emission_Default_Values_Tab[8]`)

### 3.5 Hiworld Powertrain (`Cmd 0x1A`) & Extended Fluid/Service Telemetry (`Cmd 0xEB`)
- **Transmission:** Strictly rate-limited to **max 1 Hz** (every 1000 ms) while ignition is ON (+APC / `0x0F6` Byte 0 Bit 3 set), regardless of RPM/speed delta, to avoid UART flooding. Suppressed during active CAN sniffer mode. Both `Cmd 0x1A` and `Cmd 0xEB` are also individually queryable via `Cmd 0x6A [0x1A]` / `Cmd 0x6A [0xEB]`.
- **Peak (Max) per Ignition Cycle:** `0x0B6` tracks the maximum observed RPM (`state->rpm`) and speed (`state->speed_kmh`) within the current ignition cycle and resets both to `0` on the next ignition ON transition (`VEHICLE_IGNITION_OFF`/`ACC` → `VEHICLE_IGNITION_ON`).
- **Checksum:** `((Length + CmdID + sum(Payload)) - 1) & 0xFF`

#### 3.5.1 Standard Powertrain Telemetry (`Cmd 0x1A` — 12 Payload Bytes, `WcComDataParser` Compatible)
- **Wire Frame:** `5A A5 0C 1A [12 Bytes] Checksum`
- **Payload Layout (Big-Endian):**
  - `Byte 0`: Validity bitmask (`0x35` when active: Basic `0x01` | Speed `0x04` | SAS `0x10` | RPM `0x20`; `0x21` when idle)
  - `Byte 1`: Power / status flags (`Bit 0`=Ignition ON, `Bit 1`=Reverse, `Bit 3`=Handbrake, `Bit 4`=Low Fuel Warning)
  - `Byte 2`: Gear position (`0=P`, `1=R`, `2=N`, `3=D`, `4=M1`, etc.)
  - `Byte 3..4`: Vehicle speed in `0.1 km/h` (`speed_kmh * 10`, or `0xFFFF` if invalid)
  - `Byte 5`: Display mode latch (`0x05`)
  - `Byte 6..7`: Steering wheel angle in whole degrees (`int16` BE, inverted `-angle_deg` for Hiworld)
  - `Byte 8`: Reverse camera trigger (`0x01` if reverse, else `0x00`)
  - `Byte 9..10`: Engine RPM (`uint16` BE from `0x0B6`)
  - `Byte 11`: Reserved (`0x00`)

#### 3.5.2 Extended Powertrain, Fluids & Service Telemetry (`Cmd 0xEB` — 16 Payload Bytes, `com.qf.vehicle`)
- **Wire Frame:** `5A A5 10 EB [16 Bytes] Checksum`
- **Payload Layout (Big-Endian):**
  - `Byte 0`: Status flags (`Bit 0`=Ignition ON, `Bit 1`=Engine Running `RPM > 400`, `Bit 2`=Reverse, `Bit 3`=Handbrake from `0x128 B0[5]`, `Bit 4`=Low Fuel Warning)
  - `Byte 1`: Gear position (`0=P`, `1=R`, `2=N`, `3=D`, `4=M1`, etc.)
  - `Byte 2..3`: Vehicle speed in `1 km/h` (`uint16` BE from `0x0B6`)
  - `Byte 4..5`: Engine RPM (`uint16` BE from `0x0B6`)
  - `Byte 6`: Coolant temperature in °C (`(int8_t)(data[1] - 40)` from `0x0F6`, `0x7F` if invalid)
  - `Byte 7`: Oil temperature in °C (`raw - 40` from `0x161` Byte 2, clamped `>= 0` for HU unsigned display, `0x7F`/`0xFF` if invalid)
  - `Byte 8`: Fuel remaining in Liters (`0..100 L`, `0xFF` if invalid)
  - `Byte 9`: Fuel percentage (`0..100 %` from `0x161` Byte 3, `0xFF` if invalid)
  - `Byte 10..11`: Instantaneous fuel consumption in $0.1\text{ L/100km}$ (from `0x221`, `0xFFFF` when stationary/undefined)
  - `Byte 12`: Engine oil level raw (`0x161` Byte 6, `0xFF` if invalid)
  - `Byte 13..14`: Distance to next service in km (`uint16` BE from `0x3A7`, `0xFFFF` if invalid)
  - `Byte 15`: Extended validity bitmask (`Bit 0`=oil level valid, `Bit 1`=service distance valid, `Bits 7:2`=reserved)

### 3.6 Virtual EMF & Instrument Cluster Matrix Emulation (`0x167` RT4 Alignment)
In vehicles with the factory Multifunction Display removed, OpenCanbox emulates the OEM RT4 / EMF display master behavior on CAN ID **`0x167`** (DLC 8, broadcast every **100 ms / 10 Hz**, which also satisfies the BSI's ~500 ms MFD supervision watchdog required for `0x15B` personalization writes):
- **Idle / Closed State (`0x08`):** `167#0806FFFF7FFF0000` (Main / Audio / Navigation screen, trip overlay closed; `B2..B3 = 0xFFFF` `trip_dist` sentinel, `B4..B5 = 0x7FFF` static unavailable sentinel per RT4 SW 8.31 `MSG_Emission_Default_Values_Tab[8]`). This allows the instrument cluster central matrix LCD to close the trip banner.
- **Carousel Sequence:** `Instant (0x09)` $\longrightarrow$ `Trip 1 (0x0A)` $\longrightarrow$ `Trip 2 (0x0C)` $\longrightarrow$ `Instant (0x09)`.
- **First Press after Cold Boot:** Stalk button press opens Zone 3 and displays **Instantaneous (`0x09`)**.
- **7-Second Watchdog Inactivity Timeout:** Matches RT4 `DisplayScreenZ3` (`li r0, 7`). **All** trip pages (including Instantaneous) automatically revert to Idle (`0x08`) after 7 seconds without user interaction.
- **Carousel Memory across Timeouts:** When the stalk button is pressed after a timeout (from `0x08`), OpenCanbox remembers the last viewed page and advances to the next page in order (e.g. `0x09` $\rightarrow$ timeout to `0x08` $\rightarrow$ next press shows `0x0A` Trip 1).
- **Long Press Reset ($\ge 2\text{ s}$):** Sustained stalk hold on Trip 1 or Trip 2 pulses `0x8A` or `0x4C` for 20 frames (2000 ms burst at 100 ms) to clear BSI trip counters, then holds the reset confirmation on screen for 7 seconds before closing to `0x08`.

---

# 4. Pure C99 Firmware Implementation

```c
#ifndef CANBOX_TRIP_H
#define CANBOX_TRIP_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define HIWORLD_SOF1        0x5A
#define HIWORLD_SOF2        0xA5
#define HIWORLD_CMD_ECU_P0  0x13
#define HIWORLD_CMD_ECU_P1  0x14
#define HIWORLD_CMD_ECU_P2  0x15

typedef struct {
    uint16_t rpm;
    uint16_t speed_kmh;
    int8_t   coolant_c;
    int8_t   ambient_c;
    bool     reverse_active;
    
    uint16_t instant_fuel_deci; /* 0.1 L/100km */
    uint16_t range_km;          /* Distance to Empty */
    uint16_t dest_dist_km;      /* Remaining Destination Distance / Target Mileage */
    
    uint16_t trip1_avg_fuel;    /* 0.1 L/100km */
    uint8_t  trip1_avg_speed;   /* km/h */
    uint16_t trip1_distance_km; /* km */

    uint16_t trip2_avg_fuel;    /* 0.1 L/100km */
    uint8_t  trip2_avg_speed;   /* km/h */
    uint16_t trip2_distance_km; /* km */
} psa_trip_state_t;

typedef void (*canbox_uart_tx_fn)(const uint8_t *buf, size_t len);

typedef struct {
    psa_trip_state_t  state;
    canbox_uart_tx_fn uart_tx;
} psa_trip_ctx_t;

static inline void psa_trip_init(psa_trip_ctx_t *ctx, canbox_uart_tx_fn uart_tx) {
    memset(ctx, 0, sizeof(psa_trip_ctx_t));
    ctx->uart_tx = uart_tx;
}

/* Transmit Hiworld Instantaneous Telemetry (Cmd 0x13) */
static inline void psa_trip_send_instant(psa_trip_ctx_t *ctx) {
    if (!ctx->uart_tx) return;

    uint8_t p[15];
    p[0] = HIWORLD_SOF1;
    p[1] = HIWORLD_SOF2;
    p[2] = 0x0A;               /* Length: 10 Payload bytes */
    p[3] = HIWORLD_CMD_ECU_P0; /* Cmd 0x13 */
    p[4] = (uint8_t)(ctx->state.instant_fuel_deci >> 8);
    p[5] = (uint8_t)(ctx->state.instant_fuel_deci & 0xFF);
    p[6] = (uint8_t)(ctx->state.range_km >> 8);
    p[7] = (uint8_t)(ctx->state.range_km & 0xFF);
    p[8] = (uint8_t)(ctx->state.dest_dist_km >> 8);
    p[9] = (uint8_t)(ctx->state.dest_dist_km & 0xFF);
    p[10] = 0x00;
    p[11] = 0x00;
    p[12] = 0x00;
    p[13] = 0x00;

    uint8_t sum = 0;
    for (size_t i = 2; i <= 13; i++) {
        sum += p[i];
    }
    p[14] = (uint8_t)((sum - 1) & 0xFF);

    ctx->uart_tx(p, 15);
}

/* Transmit Hiworld Trip 1 Telemetry (Cmd 0x14) */
static inline void psa_trip_send_trip1(psa_trip_ctx_t *ctx) {
    if (!ctx->uart_tx) return;

    uint8_t p[15];
    p[0] = HIWORLD_SOF1;
    p[1] = HIWORLD_SOF2;
    p[2] = 0x0A;               /* Length: 10 Payload bytes */
    p[3] = HIWORLD_CMD_ECU_P1; /* Cmd 0x14 */
    p[4] = (uint8_t)(ctx->state.trip1_avg_fuel >> 8);
    p[5] = (uint8_t)(ctx->state.trip1_avg_fuel & 0xFF);
    p[6] = 0x00;
    p[7] = ctx->state.trip1_avg_speed;
    p[8] = (uint8_t)(ctx->state.trip1_distance_km >> 8);
    p[9] = (uint8_t)(ctx->state.trip1_distance_km & 0xFF);
    p[10] = 0x00;
    p[11] = 0x00;
    p[12] = 0x00;
    p[13] = 0x00;

    uint8_t sum = 0;
    for (size_t i = 2; i <= 13; i++) {
        sum += p[i];
    }
    p[14] = (uint8_t)((sum - 1) & 0xFF);

    ctx->uart_tx(p, 15);
}

/* Transmit Hiworld Trip 2 Telemetry (Cmd 0x15) */
static inline void psa_trip_send_trip2(psa_trip_ctx_t *ctx) {
    if (!ctx->uart_tx) return;

    uint8_t p[15];
    p[0] = HIWORLD_SOF1;
    p[1] = HIWORLD_SOF2;
    p[2] = 0x0A;               /* Length: 10 Payload bytes */
    p[3] = HIWORLD_CMD_ECU_P2; /* Cmd 0x15 */
    p[4] = (uint8_t)(ctx->state.trip2_avg_fuel >> 8);
    p[5] = (uint8_t)(ctx->state.trip2_avg_fuel & 0xFF);
    p[6] = 0x00;
    p[7] = ctx->state.trip2_avg_speed;
    p[8] = (uint8_t)(ctx->state.trip2_distance_km >> 8);
    p[9] = (uint8_t)(ctx->state.trip2_distance_km & 0xFF);
    p[10] = 0x00;
    p[11] = 0x00;
    p[12] = 0x00;
    p[13] = 0x00;

    uint8_t sum = 0;
    for (size_t i = 2; i <= 13; i++) {
        sum += p[i];
    }
    p[14] = (uint8_t)((sum - 1) & 0xFF);

    ctx->uart_tx(p, 15);
}

/* Process PSA CAN 0x0B6 (RPM & Speed) */
static inline void psa_trip_process_can_0x0b6(psa_trip_ctx_t *ctx, const uint8_t *data, uint8_t dlc) {
    if (dlc < 4) return;
    uint16_t raw_rpm = ((uint16_t)data[0] << 8) | data[1];
    uint16_t raw_spd = ((uint16_t)data[2] << 8) | data[3];

    ctx->state.rpm = (raw_rpm == 0xFFFF) ? 0 : (raw_rpm >> 3);
    ctx->state.speed_kmh = (raw_spd == 0xFFFF) ? 0 : (raw_spd / 100);
}

/* Process PSA CAN 0x221 (Instantaneous Trip) */
static inline void psa_trip_process_can_0x221(psa_trip_ctx_t *ctx, const uint8_t *data, uint8_t dlc) {
    if (dlc < 7) return;

    /* CAN 0x221 B1..2 = Instant Fuel (0.1 L/100km), B3..4 = Autonomy (km) */
    ctx->state.instant_fuel_deci = ((uint16_t)data[1] << 8) | data[2];
    ctx->state.range_km          = ((uint16_t)data[3] << 8) | data[4];
    ctx->state.dest_dist_km      = ((uint16_t)data[5] << 8) | data[6];

    psa_trip_send_instant(ctx);
}

/* Process PSA CAN 0x2A1 (Trip 1 Historical) */
static inline void psa_trip_process_can_0x2a1(psa_trip_ctx_t *ctx, const uint8_t *data, uint8_t dlc) {
    if (dlc < 5) return;

    ctx->state.trip1_distance_km = ((uint16_t)data[1] << 8) | data[2];
    ctx->state.trip1_avg_fuel    = ((uint16_t)data[3] << 8) | data[4];
    ctx->state.trip1_avg_speed   = data[0];

    psa_trip_send_trip1(ctx);
}

/* Process PSA CAN 0x261 (Trip 2 Historical) */
static inline void psa_trip_process_can_0x261(psa_trip_ctx_t *ctx, const uint8_t *data, uint8_t dlc) {
    if (dlc < 5) return;

    ctx->state.trip2_distance_km = ((uint16_t)data[1] << 8) | data[2];
    ctx->state.trip2_avg_fuel    = ((uint16_t)data[3] << 8) | data[4];
    ctx->state.trip2_avg_speed   = data[0];

    psa_trip_send_trip2(ctx);
}

/* Process PSA CAN 0x0F6 (BSI Slow Data: Coolant, Ambient Temp, Reverse) */
static inline void psa_trip_process_can_0x0f6(psa_trip_ctx_t *ctx, const uint8_t *data, uint8_t dlc) {
    if (dlc < 8) return;

    ctx->state.coolant_c = (int8_t)((int16_t)data[1] - 40);
    if (data[5] != 0xFF) {
        ctx->state.ambient_c = (int8_t)(((int16_t)data[5] * 5 - 400) / 10);
    }
    ctx->state.reverse_active = (data[7] & 0x80) != 0;
}

#endif /* CANBOX_TRIP_H */
```

---

# 5. Verification Vectors & Simulation Harness

### Vector 1: Instant Fuel 6.8 L/100km (68 = 0x0044), Range 640 km (0x0280)
- **CAN ID `0x221` Injection (Bytes 1..2 = Fuel 0x0044, Bytes 3..4 = Range 0x0280):**
  ```bash
  cansend vcan0 221#C0004402800000
  ```
- **Expected UART Output (Hiworld `0x13`, Payload 0..1 = Fuel 0x0044, Payload 2..3 = Range 0x0280):**
  - Frame: `5A A5 0A 13 00 44 02 80 00 00 00 00 00 00 E2`
  - Checksum Calculation: `(0x0A + 0x13 + 0x00 + 0x44 + 0x02 + 0x80 - 1) & 0xFF = (0xE3 - 1) & 0xFF = 0xE2`

### Vector 2: Trip 1 Historical (Distance 569 km, Fuel 7.3 L/100km, Mean Speed 37 km/h)
- **CAN ID `0x2A1` Injection:**
  ```bash
  cansend vcan0 2A1#25023900490399
  ```
- **Expected UART Output (Hiworld `0x14`):**
  - Frame: `5A A5 0A 14 00 49 00 25 02 39 00 00 00 00 C6`
  - Checksum Calculation: `(0x0A + 0x14 + 0x00 + 0x49 + 0x00 + 0x25 + 0x02 + 0x39 - 1) & 0xFF = (0xC7 - 1) & 0xFF = 0xC6`

### Vector 3: Trip 2 Historical (Distance 921 km, Fuel 7.9 L/100km, Mean Speed 35 km/h)
- **CAN ID `0x261` Injection:**
  ```bash
  cansend vcan0 261#230399004F0399
  ```
- **Expected UART Output (Hiworld `0x15`):**
  - Frame: `5A A5 0A 15 00 4F 00 23 03 99 00 00 00 00 2C`
  - Checksum Calculation: `(0x0A + 0x15 + 0x00 + 0x4F + 0x00 + 0x23 + 0x03 + 0x99 - 1) & 0xFF = (0x12D - 1) & 0xFF = 0x2C`

### Vector 4: Fast Dynamics RPM & Speed (800 RPM, 10 km/h)
- **CAN ID `0x0B6` Injection:**
  ```bash
  cansend vcan0 0B6#190003E8000000D0
  ```
- **Decoded Values:**
  - RPM: `(0x1900 >> 3) = 6400 >> 3 = 800 rpm`
  - Speed: `0x03E8 / 100 = 1000 / 100 = 10 km/h`
