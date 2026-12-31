# Hiworld (WC / 0x5AA5) Vehicle Alerts & Diagnostic Journal Specification
## Master Catalog: Peugeot 407 Warning Architecture, Real-Time Popups, ISO-TP Alert Journal & Android UI Integration

**Document File:** `CANBOX_SPEC_HIWORLD_407_12_ALERTS_DIAGNOSTICS.md`  
**Document Version:** 1.0.0  
**Target Platform:** Automotive Android Infotainment SoC $\longleftrightarrow$ Pure C99 CAN Box Firmware  
**Vehicle Network:** Peugeot 407 & PSA Platform (CAN 2004 / PSA 15 Comfort & Body CAN @ 125 kbps)  
**Primary Driver Protocol:** Hiworld (`0x5A 0xA5` Framing, Additive Checksum)  
**Command Identifiers:** `0x42` (`HIWORLD_CMD_WARNING_INFO`), `0x2F` (`HIWORLD_CMD_DIAGNOSTIC_QUERY`)  
**Standard Reference:** Decompiled Android Automotive Core (`com.qf.vehicle.band.peugeot.parse.wc.PeugeotDataParser`, `PeugeotDataController`, `DignosticFrgment`) & RT4 Magneti Marelli Firmware SW 8.31

---

# Table of Contents
1. [Overview & Architectural Context](#1-overview--architectural-context)
2. [Vehicle CAN Transport Protocols](#2-vehicle-can-transport-protocols)
   - 2.1 Primary Immediate Alert Frame: `0x1A1` (`MSG_BSI_CDE_PTR_MESSAGE`)
   - 2.2 Historical Alert Journal Transport: `0x120` (`MSG_JOURNAL_ALERTES`)
3. [Hiworld 5AA5 Serial Protocol Serialization](#3-hiworld-5aa5-serial-protocol-serialization)
   - 3.1 Format A: Multi-Alert Summary (`Len = 0x18`)
   - 3.2 Format B: Single Real-Time Alert (`Len = 0x02`)
4. [Master Signal & Alert ID Mapping Table](#4-master-signal--alert-id-mapping-table)
5. [Pure C99 Implementation Reference](#5-pure-c99-implementation-reference)
   - 5.1 Canonical Vehicle State (`include/core/can_router.h`)
   - 5.2 CAN Profile Decoder (`src/profiles/peugeot_407.c`)
   - 5.3 Protocol Driver Interface & Adapter (`src/protocols/proto_hiworld_adapter.c`)
6. [Desktop Test Harness & Verification Vectors](#6-desktop-test-harness--verification-vectors)

---

# 1. Overview & Architectural Context

In Peugeot 407 vehicles equipped with factory infotainment (RD4, RT3, RT4, RT5), health and safety warnings originate from the **Body Systems Interface (BSI)** and dedicated vehicle ECUs (ABS/ESP, Airbag, TPMS, Engine Management). The system supports two distinct presentation modes:

1. **Immediate Modal Alerts:** When a fault or safety alert triggers while driving (e.g. low fuel, puncture, door opened in motion, engine overheat), the BSI broadcasts high-priority frame `0x1A1`. The Head Unit displays a modal dialog or floating toast (`WindowTextWarning`) accompanied by an acoustic chime.
2. **Persistent Alert Log (Journal des Alertes):** Drivers browse the **Alert Log** via the `Vehicle Diagnostics` -> `Diagnostic Information` UI menu (`DignosticFrgment`). The BSI transfers the complete active fault table over segmented CAN frames on `0x120`.

---

# 2. Vehicle CAN Transport Protocols

### 2.1 Primary Immediate Alert Frame: `0x1A1` (`MSG_BSI_CDE_PTR_MESSAGE`)
- **CAN ID:** `0x1A1` (417 decimal)
- **Periodicity:** 100 ms periodic / asynchronous upon alert state transition
- **DLC:** 8 bytes

#### Frame Layout:

- **Byte 0 [7] (`TOGGLE`):** Sequence toggle bit (`1, 0, 1, 0...`); **not** an active/dismissal flag.
- **Byte 0 [6:0] & Byte 1 (`ALARM_ID`):** 15-bit native PSA Alert Identifier: `((Byte 0 & 0x7F) << 8) | Byte 1`.
- **Byte 2 [7] (`DISP_MDF`):** RT4 MDF-only display target (`Fp_Network_CAN.out get_alarm_index`: `B2 & 0x80`). `1` = Center screen modal popup requested; `0` = Not targeted to MDF (or alert cleared).
- **Byte 2 [6] (`DISP_CLUSTER`):** Instrument Cluster matrix target (`0x40`). Ignored by RT4 / OpenCanbox when `B2[7] == 0`.
- **Byte 2 [3:0] (`SOUND`):** Acoustic chime melody index (`0..15`).
- **Byte 3 (`PARAM_DOOR_MASK`):** Door / wheel / seatbelt bitfield (e.g. `0x08`=FL, `0x02`=FR for seatbelt `0x00D2`; `0x08`=FR, `0x04`=RR, `0x02`=RL for TPMS).
- **Byte 4 (`PARAM_DETAIL`):** Parameter detail (wheel index, bulb index).

> **RT4 SW 8.31 Filtering & Severity:** Incoming `ALARM_ID`s are resolved via `Alarm_IndexToPointer_Tab[208]` and gated by `Alarm_Index_Active_Tab[idx] == 1` (unmapped or inactive IDs such as cluster-only `0x0065` or inactive `0x0139` are ignored). Severity is **not** taken from CAN `B2[6:4]`; it is looked up from `Alarm_Index_Pictogram_Tab[idx]` (`mmi_alerts.out ms_uchPictogramLookupTable`: `0=INFO`, `1=SERVICE`, `2=STOP`, `3=BELT`, with `0x00F0`/`0x00F1` forced to `0=INFO`).

---

### 2.2 Historical Alert Journal Transport: `0x120` (`MSG_JOURNAL_ALERTES`)
- **CAN ID:** `0x120` (288 decimal)
- **Periodicity:** 1000 ms periodic cycle
- **Payload:** 21 bytes (168 consecutive bits) transmitted over 3 multiplexed blocks.
- **Multiplexing Transport:**
  As verified in real car CAN logs (`dump_2026-10-02_12-15-52.log`) and RT4 firmware disassembly (`Network_Event_Task__22C_NETWORK_PRESENTATION`), PSA uses a **2-bit block header** in Byte 0 bits [7:6]:
  1. **Block 1 (`(data[0] >> 6) == 1`, e.g. `0x7C`):** `data[1..7]` &rarr; bytes 0..6 of 21-byte alert bitfield.
  2. **Block 2 (`(data[0] >> 6) == 2`, e.g. `0xBC`):** `data[1..7]` &rarr; bytes 7..13 of 21-byte alert bitfield.
  3. **Block 3 (`(data[0] >> 6) == 3`, e.g. `0xFC`):** `data[1..7]` &rarr; bytes 14..20 of 21-byte alert bitfield.
  *(A fallback ISO-TP multi-frame decoder with `0x10`, `0x21..0x23` is also supported for synthetic test runners).*

Each set bit `k` in `[0..167]` is mapped to an internal `Alarm_Index` (`0x00..0xCF`) via RT4 SW 8.31 `Alarm_BitToIndex_Tab[k]` (verified `Fp_Network_CAN.out .rodata+0x4958` entries: bit `1 -> 0x0001` Engine temp, bit `22 -> 0x00E0` Fuel level low, bit `25 -> 0x007F` Depollution, bit `26 -> 0x006A` ABS, bit `27 -> 0x000F` DPF clogging, bit `37 -> 0x0083` Immobiliser, bit `52`/`148..151 -> 0x00E5` TPMS unmonitored), gated by `Alarm_Index_Active_Tab[alarm_idx] == 1`, then resolved to a 15-bit CAN Alarm ID via `Alarm_IndexToPointer_Tab[alarm_idx]` and pictogram severity via `Alarm_Index_Pictogram_Tab[alarm_idx]`. **Critical rule:** Never index `0x1A1` (`((B0 & 0x7F) << 8) | B1`) by RT4 internal `Alarm_Index` — always index strictly by 15-bit CAN Alarm ID against `doc/RT4_CAN_ALERTS_0x1A1.csv` (208 entries).

---

# 3. Hiworld 5AA5 Serial Protocol Serialization

### 3.1 Format A: Multi-Alert Summary (`Len = 0x18` = 24 bytes)
Used when broadcasting the active fault list or in response to Android UI resume query (`0x2F`):

```
[0x5A, 0xA5, 0x18, 0x42, D0, D1, D2, D3, D4, D5, ..., D23, Checksum]
```
- **Byte 2 (`Len`):** `0x18` (24 bytes)
- **Byte 3 (`CmdID`):** `0x42` (`HIWORLD_CMD_WARNING_INFO`)
- **Bytes 4..6 (`D0..D2`):** Category flags / reserved (`0x00, 0x00, 0x00`)
- **Byte 7 (`D3`):** `mNumber` — Total count of active alerts (0 to 10; `0` clears the UI)
- **Bytes 8..27 (`D4..D23`):** Up to 10 active alert codes (`mOriginalType`) as 16-bit Big-Endian integers, zero-padded.
- **Byte 28 (`Checksum`):** `((sum(bytes[1..27]) - 1) & 0xFF)`

---

### 3.2 Format B: Single Real-Time Alert (`Len = 0x02`)
Used when a single fault or warning triggers while driving in standard Hiworld firmware:

```
[0x5A, 0xA5, 0x02, 0x42, (code >> 8) & 0xFF, code & 0xFF, Checksum]
```
- **Byte 2 (`Len`):** `0x02` (2 data bytes)
- **Byte 3 (`CmdID`):** `0x42`
- **Bytes 4..5 (`D0..D1`):** 16-bit Big-Endian alert code (`mOriginalType`)
- **Byte 6 (`Checksum`):** `((0x02 + 0x42 + D0 + D1 - 1) & 0xFF)`

---

### 3.3 Format C: Custom Extended Single Alert & Popup Toast Frame (`Cmd 0xEA`, `Len = 0x05`)
Transmitted for real-time driver notifications, toast popups, alert dismissals, and during the cockpit CHECK sequence. Used exclusively by modified Android Head Unit firmware (`PsaExtendedAlertManager` in `com.qf.vehicle`):

```
[ 5A  A5  05  EA  D0  D1  D2  D3  D4  CHK ]
```

| Offset | Byte | Description |
|:---:|:---:|:---|
| `0` | `0x5A` | SOF 1 |
| `1` | `0xA5` | SOF 2 |
| `2` | `0x05` | Payload length (5 data bytes: `CmdID` + 4 data bytes) |
| `3` | `0xEA` | Custom extended alert command opcode |
| `4` | `D0` | **Alert ID High Byte:** `(CAN_Alert_ID >> 8) & 0x7F` (15-bit native PSA CAN ID) |
| `5` | `D1` | **Alert ID Low Byte:** `CAN_Alert_ID & 0xFF` |
| `6` | `D2` | **Status / Control Byte:** (Bitfield details below) |
| `7` | `D3` | **Door Mask:** `PARAM_DOOR_MASK` (or `0x00` if unused) |
| `8` | `D4` | **Parameter Detail:** Wheel or bulb index (or `0x00` if unused) |
| `9` | `CHK` | Additive checksum: `(Len + CmdID + sum(D0..D4) - 1) & 0xFF` |

#### Control Byte (`D2`) Bitfield Breakdown:

- **Bit 7 (`0x80`) — ACTIVE:**
  - `1` = **Alert Active / Triggered:** Displays modal floating toast popup (`WindowTextWarning`).
  - `0` = **Alert Cleared / Inactive:** Dismisses active toast popup if it matches `Alert ID`.
- **Bit 6 (`0x40`) — INFO / Display Confirmation Flag:**
  - Mandatory requirement in `PsaExtendedAlertManager` (`mInfo = (D2 & 0x40) != 0`). If Bit 6 is 0, the Head Unit ignores the popup.
  - Active single alerts set both Bit 7 and Bit 6: `0xC0 | ((severity & 0x03) << 4) | (chime_id & 0x0F)`.
  - Synthetic info-toast dismissals (`is_active = false`, `display_req = true`) set Bit 6 only: `D2 = 0x40` (while legacy `0x1A1` clearances with `display_req = false` transmit `D2 = 0x00`).
- **Bits 5..4 (`0x30`) — SEVERITY / Pictogram Level (`Alarm_Index_Pictogram_Tab`):**
  - `00` (`0x00`): **INFO** (Informational notifications, reminders, cockpit CHECK steps).
  - `01` (`0x10`): **SERVICE** (Minor/major vehicle faults with dashboard SERVICE LED).
  - `10` (`0x20`): **STOP** (Critical major faults with dashboard STOP LED).
  - `11` (`0x30`): **BELT** (Seatbelt unfastened pictogram, e.g. `0x00D2`, `0x00D3`, `0x00F7`..`0x00F9`).
- **Bits 3..0 (`0x0F`) — SOUND_ID:**
  - Acoustic chime index requested from vehicle BSI (0..15).

---

### 3.4 Format D: Custom Extended Multi-Alert Summary Table Frame (`Cmd 0xEA`, `Len = 4 + 5*N`)
Transmitted to populate the persistent diagnostic log in **Car Info &rarr; Diagnostic information** (`DignosticFrgment`). Synthesized directly from the 21-byte bitfield on CAN `0x120`:

```
[ 5A  A5  Len  EA  00  00  00  N  (Fault_0 ... Fault_N-1)  CHK ]
```

- **Byte 2 (`Len`):** `4 + 5 * N` (e.g. `0x1D` = 29 bytes for 5 active faults).
- **Byte 3 (`CmdID`):** `0xEA`.
- **Bytes 4..6 (`D0..D2`):** Header padding (`0x00, 0x00, 0x00`).
- **Byte 7 (`D3`):** Active fault count `N` (`0` to `10`).
- **Bytes 8..8+5*N-1:** Sequential 5-byte records for each active fault $k \in [0 .. N-1]$:
  - `+0`: `Code_Hi` — `(CAN_Alert_ID >> 8) & 0xFF`
  - `+1`: `Code_Lo` — `CAN_Alert_ID & 0xFF`
  - `+2`: `Status` — `0xC0 | ((severity & 0x03) << 4) | (chime_id & 0x0F)`
  - `+3`: `Category` — Category icon index (`0x00`)
  - `+4`: `SubDetail` — Sub-detail parameter (`0x00`)
- **Last Byte (`CHK`):** `(Len + CmdID + sum(payload) - 1) & 0xFF`.

---

### 3.5 Format E: Custom Extended Empty Clearance Frame (`Cmd 0xEA`, `Len = 0x04`)
Transmitted when all faults in the BSI journal are cleared ($N = 0$):

```text
5A A5 04 EA 00 00 00 00 ED
```
- **HU Action:** Clears `activeAlerts`, resets `diagnosticLock`, blanks `DignosticFrgment` UI list.

---

### 3.6 Cockpit CHECK Sequence Protocol Walkthrough
When the driver initiates the dashboard **CHECK** diagnostic routine via button or wiper stalk, `canbox-core` coordinates the rolling status messages and diagnostic log update:

- **Step 1: Start of Diagnosis (`0x00F0`):** `5A A5 05 EA 00 F0 C0 00 00 9E` (Resets journal, shows status toast).
- **Step 2: Single Rolling Alerts (e.g. `0x0008`, STOP severity `2` $\to$ `0xE0`):** `5A A5 05 EA 00 08 E0 00 00 D6` (Shows modal toast without polluting journal).
- **Step 3: Inter-Alert Blanking (`0x0000`):** `5A A5 05 EA 00 00 C0 00 00 AE` (Resets `lastSingleAlertCode = 0` debounce filter).
- **Step 4: End of Diagnosis (`0x00F1`):** `5A A5 05 EA 00 F1 C0 00 00 9F` (Locks session, shows completion toast).

---

### 3.7 Downlink Query from Head Unit (`Cmd 0x2F`)
When the user opens the **Diagnostic information** screen (`DignosticFrgment.onResume()`), the Head Unit transmits query packet `5A A5 01 2F 00 2F`:

- **Immediate Response:** `canbox-core` immediately transmits the cached **Multi-Alert Summary Table Frame** (`Cmd 0xEA`, Len `4 + 5*N`) or the **Empty Clearance Frame** (`5A A5 04 EA 00 00 00 00 ED`).
- **CAN Query Uplink:** Concurrently, `canbox-core` sends diagnostic query frame `0x39B` (DLC 8, `{0x01, 0x01, ...}`) to the BSI to trigger a fresh CAN `0x120` journal broadcast.

---

### 3.8 Synthetic Alerts: Automatic DPF (FAP) Active Regeneration (`0x7F01`, `0x7F02`)
On Peugeot 407 2.0 HDi (RHR), during an active DPF (FAP) regeneration the BSI energizes the heated door mirrors and rear window heater as an electrical load **without** lighting the console rear-defrost button LED. `canbox-core` detects this signature and exposes it over `Cmd 0xEA` using reserved 15-bit synthetic alert IDs:

| Synthetic CAN Alert ID | Constant | Event | Single `Cmd 0xEA` `D2` | Persistent Journal (`0xEA` Summary) |
|:---:|:---|:---|:---:|:---|
| `0x7F01` | `PSA_SYNTH_ALERT_DPF_ACTIVE` | DPF regeneration active (start / dismiss) | `0xC0` (active) / `0x40` (dismiss) | Appended while active (alongside real `0x120` BSI faults); responds to `Cmd 0x2F` |
| `0x7F02` | `PSA_SYNTH_ALERT_DPF_DONE` | DPF regeneration completed ($\ge 60\text{ s}$ with ignition ON) | `0xC0` (completion toast) | Not persisted in journal |

- **Real-Car CAN Signals:**
  - `0x24C` (DLC 5, 100 ms, Left Door ECU): `B4[5]` (`0x20`) = heated mirror active (`04 00 00 00 20`).
  - `0x28C` (DLC 5, 100 ms, Right Door ECU): `B4[5]` (`0x20`) = heated mirror active (`04 00 00 00 20`).
  - `0x12D` (DLC 8, 500 ms, BSI Climate/Load): `B6[6]` (`0x40`) = rear defrost load relay active.
  - `0x227` (DLC 4, 500 ms, Switch Bank LEDs): `B1[2]` (`0x04`) = user-requested console rear defrost LED (authoritative for `climate->rear_defrost`; `0x24C`/`0x28C` and DPF load never set `climate->rear_defrost` when `0x227` is present).
- **100 ms State Machine & Debounce:**
  - Raw condition: `have_227 && !led_227 && (mirror_24c || mirror_28c || relay_12d) && state->ignition_on && (state->rpm > 400)`.
  - Entry debounce: 30 continuous ticks (3.0 s) &rarr; `dpf_regen_active = true`, emits single `0xEA` (`0x7F01`, `D2 = 0xC0`) and appends `0x7F01` to the `0xEA` journal summary.
  - Exit debounce: 30 continuous false ticks (3.0 s) &rarr; `dpf_regen_active = false`, removes `0x7F01` from the journal, emits dismiss `0xEA` (`0x7F01`, `D2 = 0x40`), and if `state->ignition_on` and active duration $\ge 600$ ticks (60.0 s), emits completion toast `0xEA` (`0x7F02`, `D2 = 0xC0`).
  - Reset on `psa_init()`, `psa_on_bus_sleep()`, or `ignition_on == false` (clearing `0x7F01` without emitting `0x7F02`).

---

# 4. Master Signal & Alert ID Mapping Table
The Android Head Unit (`PeugeotDataController.getWarningString`) incorporates a sparse-switch for Command `0x42` that expects canonical Hiworld alert codes (`PSA_HIWORLD_ALERT_*`). In `canbox-core`, `psa_can_alarm_id_to_hiworld_code()` maps native PSA CAN Alarm IDs to their corresponding Hiworld wire codes:

| Fault Condition / Event | PSA CAN ID (`0x1A1`/`0x120`) | Hiworld Wire Code (`mOriginalType`) | RT4 Pictogram Severity | Canonical RT4 / Car Display Text (`doc/RT4_CAN_ALERTS_0x1A1.csv`) |
|---|---|---|---|---|
| **Engine Temperature Fault (STOP)** | `0x0001` (1) | `0x0003` (`PSA_HIWORLD_ALERT_ENGINE_TEMP`) | `2` (STOP) | **Engine temperature fault: Stop the vehicle.** |
| **Engine Oil Temperature High** | `0x0002` (2) | `0x0004` (`PSA_HIWORLD_ALERT_OIL_PRESSURE`) | `1` (SERVICE) | **Engine oil temperature too high.** |
| **Top Up Coolant Level** | `0x0003` (3) | `0x0003` (`PSA_HIWORLD_ALERT_ENGINE_TEMP`) | `1` (SERVICE) | **Top up coolant level.** |
| **Top Up Engine Oil Level** | `0x0004` (4) | `0x0004` (`PSA_HIWORLD_ALERT_OIL_PRESSURE`) | `1` (SERVICE) | **Top up engine oil level.** |
| **Engine Oil Pressure Fault (STOP)** | `0x0005` (5) | `0x0004` (`PSA_HIWORLD_ALERT_OIL_PRESSURE`) | `2` (STOP) | **Engine oil pressure fault: Stop the vehicle.** |
| **Braking System Faulty (STOP)** | `0x0008` (8) | `0x0008` (`PSA_HIWORLD_ALERT_HANDBRAKE`) | `2` (STOP) | **Braking system faulty.** |
| **Door(s) Open** | `0x000B` (11) | `0x000B` (passthrough) | `1` (SERVICE) | **Door(s) open.** |
| **Tyre Puncture Detected (STOP)** | `0x000D` (13) | `0x009E`..`0x00A0` (`PSA_HIWORLD_ALERT_TPMS_PUNCTURE_*`) | `2` (STOP) | **Puncture(s) in tyres detected.** |
| **DPF / Particle Filter Clogging** | `0x000F` (15) / `0x0081` (129) | `0x0064` (`PSA_HIWORLD_ALERT_DPF`) | `1` (SERVICE) | **Risk of particle filter clogging: See handbook.** / **Particle filter additive level too low** |
| **Suspension Fault (Max 90 km/h)** | `0x0011` (17) | `0x006B` (`PSA_HIWORLD_ALERT_SUSPENSION_90KMH`) | `1` (SERVICE) | **Suspension faulty: Max speed 90 km/h** |
| **Suspension Faulty** | `0x0012` (18) / `0x006C` (108) | `0x006C` (`PSA_HIWORLD_ALERT_SUSPENSION_SYSTEM`) | `1` (SERVICE) | **Suspension faulty.** |
| **Handbrake On / Faulty** | `0x0061` / `0x0064` / `0x0068` / `0x00D9` | `0x0008` (`PSA_HIWORLD_ALERT_HANDBRAKE`) | `0` (`0x61`/`0xD9`), `1` (`0x64`/`0x68`) | **Handbrake on.** / **Handbrake faulty.** |
| **Brake Pads Worn** | `0x0067` (103) | `0x0005` (`PSA_HIWORLD_ALERT_BRAKE_FLUID`) | `1` (SERVICE) | **Brake pads worn.** |
| **ABS System Faulty** | `0x006A` (106) | `0x0069` (`PSA_HIWORLD_ALERT_ABS`) | `1` (SERVICE) | **ABS system faulty.** |
| **ESP / ASR System Faulty** | `0x006B` (107) | `0x000F` (`PSA_HIWORLD_ALERT_ESP`) | `1` (SERVICE) | **ESP/ASR system faulty.** |
| **Power Steering Faulty (STOP)** | `0x006D` (109) | `0x006D` (passthrough) | `2` (STOP) | **Power steering faulty.** |
| **Gearbox Faulty** | `0x006E` (110) / `0x007A` (122) | `0x0067` (`PSA_HIWORLD_ALERT_GEARBOX`) | `1` (SERVICE) | **Gearbox fault: Repair needed.** / **Automatic gearbox faulty** |
| **Directional Headlamps Faulty** | `0x0076` (118) | `0x000B` (`PSA_HIWORLD_ALERT_DIRECTIONAL_LIGHTS`) | `1` (SERVICE) | **Directional headlamps faulty** |
| **Airbags / Pretensioners Faulty** | `0x0078` (120) | `0x00F0` (`PSA_HIWORLD_ALERT_AIRBAG`) | `1` (SERVICE) | **Airbag(s) or pretensioner seat belt(s) faulty.** |
| **Depollution / Engine Management** | `0x007E` (126) / `0x007F` (127) | `0x0068` (`PSA_HIWORLD_ALERT_ANTIPOLLUTION`) | `1` (SERVICE) | **Engine management system faulty** / **Depollution system faulty** |
| **Immobiliser Faulty** | `0x0083` (131) | `0x01FA` (`PSA_HIWORLD_ALERT_IMMOBILIZER`) | `1` (SERVICE) | **Immobiliser faulty.** |
| **Parking Assistance Faulty** | `0x0088` (136) | `0x0088` (passthrough) | `1` (SERVICE) | **Parking assistance system faulty.** |
| **Battery Charge Faulty** | `0x008A` (138) | `0x000D` (`PSA_HIWORLD_ALERT_BATTERY_CHARGE`) | `1` (SERVICE) | **Battery charge faulty.** |
| **Tyre Pressure Low** | `0x008D` (141) / `0x00E8` (232) | `0x009A`..`0x009D` (`PSA_HIWORLD_ALERT_TPMS_UNDER_*`) | `1` (SERVICE) | **Tyre pressure low.** / **Tyre pressure too low** |
| **Headlamp / Brake / Reverse / Sidelamp Bulbs** | `0x009A`/`0x009B`/`0x009C`/`0x009F`/`0x00A0` | `0x00E5`/`0x00E7`/`0x00E8`/`0x00E3` (`PSA_HIWORLD_ALERT_BULB_*`) | `1` (SERVICE) | **Dipped / Main / Brake / Reversing / Sidelamp bulb faulty** |
| **Seatbelt(s) Not Fastened** | `0x00D2` (210) | `0x012F`/`0x0130` (`PSA_HIWORLD_ALERT_SEATBELT_FL/FR`) | `3` (BELT) | **Seat belt(s) not fastened.** (`B3: 0x08=FL, 0x02=FR`) |
| **Rear Seatbelts Not Fastened** | `0x00D3` / `0x00F7`..`0x00F9` | Passthrough | `3` (BELT) | **None of rear passenger seat belts fastened** / **Rear LH/Center/RH seat belt not fastened** |
| **Risk of Black Ice** | `0x00D8` (216) | `0x00D8` (passthrough) | `0` (INFO) | **Risk of black ice.** |
| **Screen Washer Fluid Low** | `0x00DF` (223) | `0x00DF` (passthrough) | `0` (INFO) | **Screen washer fluid level low.** |
| **Fuel Level Low** | `0x00E0` (224) | `0x0001` (`PSA_HIWORLD_ALERT_LOW_FUEL`) | `0` (INFO) | **Fuel level low.** *(HU low-fuel icon is driven live by `0x128` B0[4], not latched here)* |
| **Remote Key Battery Spent** | `0x00E3` (227) | `0x000A` (`PSA_HIWORLD_ALERT_KEY_BATTERY`) | `0` (INFO) | **Remote control battery spent.** |
| **Tyre Pressures Not Monitored** | `0x00E5` (229) | `0x009A` (`PSA_HIWORLD_ALERT_TPMS_UNDER_FL`) | `1` (SERVICE) | **Tyre pressure(s) not monitored.** |
| **Diagnosis In Progress / Completed** | `0x00F0` (240) / `0x00F1` (241) | `0x00F0` / `0x00F1` | `0` (INFO) | **Diagnosis in progress...** / **Diagnosis completed** |
| **Automatic Wipers On / Off** | `0x012F` (303) / `0x0130` (304) | `0x0083` (`PSA_HIWORLD_ALERT_AUTO_WIPERS`) | `0` (INFO) | **Automatic windscreen wiper activated / deactivated.** |
| **Automatic Headlamps On / Off** | `0x0131` (305) / `0x0132` (306) | `0x0081` (`PSA_HIWORLD_ALERT_AUTO_LIGHTS`) | `0` (INFO) | **Automatic headlamp lighting activated / deactivated.** |
| **Child Safety Deactivated** | `0x0138` (312) | `0x0138` (passthrough) | `0` (INFO) | **Child safety deactivated.** |
| **Stop & Start / Anti-Rollback Faulty** | `0x0198` (408) / `0x0202` (514) | Passthrough | `1` (SERVICE) | **Stop & Start system faulty** / **Anti-rollback system faulty.** |

*(For the complete 208-entry catalog including active flags, journal bit indices, and exact strings, see `doc/RT4_CAN_ALERTS_0x1A1.csv`.)*

---

# 5. Pure C99 Implementation Reference

### 5.1 Canonical Vehicle State (`include/core/can_router.h`)
```c
#define CANBOX_MAX_ACTIVE_ALERTS 10

typedef struct {
    uint16_t alert_code;    /* 16-bit Hiworld alert code (mOriginalType) */
    uint16_t can_alarm_id;  /* 15-bit PSA CAN alarm ID */
    uint8_t  severity;      /* RT4 pictogram: 0=Info, 1=Service, 2=Stop, 3=Belt */
    uint8_t  chime_id;      /* Acoustic chime index (0..15) */
    uint8_t  door_mask;     /* Door / opening bitfield */
    uint8_t  param_detail;  /* Parameter detail (wheel, bulb index) */
    bool     is_active;     /* true if alert currently triggered */
    bool     display_req;   /* true if modal dialog popup requested */
} vehicle_alert_item_t;

typedef struct {
    vehicle_alert_item_t realtime_alert;
    vehicle_alert_item_t active_items[CANBOX_MAX_ACTIVE_ALERTS];
    uint8_t              active_count;     /* 0..10 */
} vehicle_alerts_t;
```

### 5.2 CAN Profile Decoder (`src/profiles/psa_407_alerts.c`)
- Unpacks immediate alert messages from `0x1A1` into `vehicle_alert_item_t`, enforcing RT4 MDF-only (`B2 & 0x80`) and `Alarm_Index_Active_Tab` gating.
- Maps native CAN Alarm IDs to canonical Hiworld codes through `psa_can_alarm_id_to_hiworld_code()`.
- Looks up RT4 pictogram severity levels (`0=INFO`, `1=SERVICE`, `2=STOP`, `3=BELT`) from `Alarm_Index_Pictogram_Tab` via `psa_can_alarm_id_get_severity()`.
- Implements lock-free, zero-heap block-multiplexed & ISO-TP reassembler `psa_process_journal_0x120()` with RT4 SW 8.31 `Alarm_BitToIndex_Tab`, `Alarm_Index_Active_Tab`, and `Alarm_Index_Pictogram_Tab`.
- Serializes custom extended frames via `build_hiworld_alert_single()` (10 bytes) and `build_hiworld_alerts_summary()` (Len $4 + 5 \times N$).

### 5.3 Protocol Driver Interface & Adapter (`src/protocols/proto_hiworld_adapter.c`)
- **Dual Serialization Strategy:** Emits both legacy Hiworld frames (`Cmd 0x42`) for stock Android apps and custom extended frames (`Cmd 0xEA`) for modified Head Unit firmware (`com.qf.vehicle`); handles `door_mask == 0xFF` and `00 00` popup clear transitions cleanly (see `0x0008`/`0x000D`/`0x00C9` code mapping notes in `../psa-ai-knowledge/orchestrator_reports/01_synthesis_and_conflicts.md`):
  - `hiworld_send_alert_single()`: Transmits 2-byte `Cmd 0x42` **and** 5-byte `Cmd 0xEA`.
  - `hiworld_send_alerts_summary()`: Transmits 24-byte `Cmd 0x42` **and** `4 + 5*N` byte `Cmd 0xEA` table (or 9-byte empty clearance frame `5A A5 04 EA 00 00 00 00 ED`).
- Dispatches active CAN query to car's BSI via `can_router_query_alert_journal()` upon receiving `HIWORLD_CMD_DIAGNOSTIC_QUERY` (`0x2F`).
- Accepts standard checksum `(sum - 1) & 0xFF`, sync2 variant `(sum + 0xA5 - 1) & 0xFF`, and `0xD4` from Android APK `forwardType(0x2F)`.

### 5.4 CAN Router Dispatch & Rate Limiting (`src/core/can_router.c`)
- **Stop Periodic Spam:** Periodic broadcast of `0x42` table is disabled to eliminate non-stop floating popup banners on Android HU.
- **Edge-Triggered Real-Time Popups:** When a fault code transition (0 &rarr; 1) is detected, emits single alert frames on both `0x42` and `0xEA`.
- **Active Alert Dismissal:** When an alert clears, sends a dismissal frame with $D2 = 0\text{x00}$ (`is_active = false`), causing the Head Unit to dismiss matching floating popups.
- **Immediate Response to Downlink `Cmd 0x2F`:** Upon receiving `5A A5 01 2F 00 2F`, immediately transmits the cached summary table (or empty clearance frame) before triggering the CAN `0x39B` BSI query.
- **Full Table Transmission:** Emitted strictly on:
  1. Immediate response to HU `0x2F` query.
  2. Once on firmware startup / first CAN scan.
  3. When an alert is added or cleared from the active alert set.
- **BSI Alert Log CAN Uplink:** Sends Comfort CAN diagnostic frame `0x39B` (DLC 8, `{0x01, 0x01, ...}`) to BSI when the HU queries the alert journal.

---

# 6. Desktop Test Harness & Verification Vectors

Automated unit tests in `test/test_protocol_parser/test_407_alerts.c`:
1. `test_peugeot_407_alert_single_abs`: Verifies CAN `0x1A1` (`0x006A`) -> Hiworld `0x42` (`0x0069`) and RT4 `SERVICE (1)` severity.
2. `test_peugeot_407_alert_single_suspension`: Verifies CAN `0x1A1` (`0x0011`) -> Hiworld `0x42` (`0x006B`) serialization.
3. `test_peugeot_407_alert_single_low_fuel`: Verifies CAN `0x1A1` (`0x00E0`) -> Hiworld `0x42` (`0x0001`) serialization and alert clear on `display_req == 0`.
4. `test_peugeot_407_alert_journal_multi`: Verifies 4-frame segmented ISO-TP transfer on `0x120` (Engine Temp `0x0001`, ABS `0x006A`, DPF `0x000F`) -> summary frame with `mNumber = 3`.
5. `test_peugeot_407_alert_journal_clear`: Verifies clear frame with `mNumber = 0`.
6. `test_peugeot_407_alert_router_pipeline_and_query`: Verifies end-to-end CAN router pipeline:
   - Initial scan summary transmission without unsolicited single alert popups.
   - Suppression of duplicate/unchanged journal transmissions (zero spam).
   - Receipt of UART query `0x2F` (`5A A5 01 2F 01 D4` and `0x30` variant) triggering CAN diagnostic query frame `0x39B` (DLC 8).
   - 500ms timeout expiration and state synchronization.
   - Freedom from periodic spam across 600 periodic ticks.
7. `test_peugeot_407_alert_boundary_and_malformed`: Verifies NULL safety, truncated DLC, and corrupted ISO-TP sequence handling.
8. `test_peugeot_407_alert_journal_block_multiplexed_real_log`: Verifies block-multiplexed transport on `0x120` parsed from real vehicle log, including RT4 `Alarm_BitToIndex_Tab` mappings.
9. `test_peugeot_407_custom_alert_severities_lookup`: Verifies RT4 `Alarm_Index_Pictogram_Tab` severity lookup (`psa_can_alarm_id_get_severity`) across STOP (`2`), BELT (`3`), SERVICE (`1`), and INFO (`0`) classifications.
10. `test_peugeot_407_custom_cockpit_check_sequence`: Verifies exact byte-for-byte serialization of Step 1 (`0x00F0`), Step 2 (`0x0008` with STOP severity `0xE0`), Step 3 (`0x0000` blanking), and Step 4 (`0x00F1`) frames.
11. `test_peugeot_407_custom_summary_table_and_empty_clearance`: Verifies empty clearance frame (`5A A5 04 EA 00 00 00 00 ED`) and 5-fault summary table.
12. `test_peugeot_407_custom_downlink_0x2f_response`: Verifies immediate summary response to standard downlink `Cmd 0x2F` query (`5A A5 01 2F 00 2F`).
13. `test_peugeot_407_csv_alerts_iteration`: Iterates through all 208 alert entries from `doc/RT4_CAN_ALERTS_0x1A1.csv` verifying active gating, decoding, serialization, and dismissal.
