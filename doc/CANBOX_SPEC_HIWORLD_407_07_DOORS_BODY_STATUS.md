# CAN Box Protocol Specification: Doors, Trunk, Hood & Central Body Status
## Topic 07: Peugeot 407 Body Openings & Central Electronics Telemetry
**Document File:** `CANBOX_SPEC_HIWORLD_407_07_DOORS_BODY_STATUS.md`  
**Target Platform:** Pure C99 Embedded CAN Translator & Desktop Simulator  
**Vehicle Network:** Peugeot 407 (PSA Comfort CAN Bus @ 125 kbps, 11-bit Standard ID)  
**Primary Driver Protocol:** Hiworld (`0x5A 0xA5` sync header, additive sum checksum)  
**Cross-Compatible Protocols:** Raise (RZC `0x2E`), Bagoo (`0xD5`/`0xFD`), Simple Soft (XP `0x2E`)  
**Cross-Referenced Ground Truth:** Real Hiworld PSA Canbox serial captures & `https://github.com/fazerxlo/canbox`

---

# 1. Functional Domain & Architecture Overview

The Peugeot 407 BSI broadcasts body opening events and physical microswitch contacts over the Comfort CAN bus using two primary mechanisms:
- **`0x220` (Door & Body Openings, Event-Driven):** The authoritative 2-byte frame carrying individual microswitch contact states for all 4 doors, boot/tailgate, bonnet/hood, estate tailgate rear window, and fuel flap.
- **`0x221` (Generic CAN Box Alias):** Commercial CAN box firmware models listen for `0x220` and re-map to internal `0x221` representations.

> [!IMPORTANT]
> **Single-Authority Isolation Across `0x220`, `0x036`, and `0x0F6`:**
> - **Doors (`0x220` only):** Frame `0x036` Byte 0 carries internal BSI power state bits (e.g. `0x15` or `0x0E`) and **must not** be decoded as door switches. Door status is exclusively decoded from `0x220`.
> - **Handbrake (`0x128` only):** Handbrake status (`state->handbrake`) is decoded exclusively from `0x128` (`SIGNALISATION_COMBINES`) Byte 0 Bit 5 (`0x20`, active-high: `1` = pulled, `0` = released; verified on Peugeot 407 where `0x036` B1 remains `0x00` and `0x220` remains `00 80`). Neither `0x036` nor `0x220` (`NULL` handbrake arg) modifies `state->handbrake`.
> - **Low Fuel Warning (`0x128` only):** Low fuel reserve warning (`state->fuel_low_warning`, mapped to Hiworld `Cmd 0xEB` B0[4] / `Cmd 0x1A` B1[4]) is decoded exclusively from `0x128` (`SIGNALISATION_COMBINES`) Byte 0 Bit 4 (`0x10`, active-high: `1` = reserve lamp on, `0` = normal) so the HU icon mirrors the cluster lamp in real time and clears cleanly after refueling without latching on `0x1A1` (`0x00E0`).
> - **Ignition & Reverse Gear (`0x0F6` primary, `0x036` fallback):** Once `0x0F6` (`s_have_0f6`) is observed on the bus, `0x0F6` is the sole authority for `state->ignition_on` and `state->reverse_gear`. `0x036` only updates those two fields as a fallback when `0x0F6` is absent.
> - **Dash Illumination / `GPIO_PIN_ILL_OUT` (`0x036` only):** Hardware illumination output (`GPIO_PIN_ILL_OUT`) is derived strictly from `0x036` Byte 3 Bit 5 (`0x20`, `state->lights.illumination`), never OR-ed with `0x128` `headlights` or `side_light` (prevents daytime DRL with `0x128 B4=0x40` and `0x036 B3=0x0F` from forcing the Head Unit into permanent dark mode).

The CAN adapter decodes these discrete opening flags and dispatches Hiworld (`Cmd 0x12`) / Raise (`Cmd 0x38`) door status packets to the Android headunit, which renders an animated 3D vehicle opening popup overlay.

---

# 2. PSA CAN Bus Bitfield Specification

### 2.1 Authoritative PSA CAN2004 Door Opening Frame (`0x220` / `0x221`)
- **CAN ID:** `0x220` / `0x221` (Standard 11-bit Identifier)
- **DLC:** 2 bytes
- **Transmission Cycle:** Event-driven on state transition
- **Payload Layout (Byte 0):**
  - `Bit 7` (`0x80`): Driver Front Door ($1 = \text{Open}$)
  - `Bit 6` (`0x40`): Passenger Front Door ($1 = \text{Open}$)
  - `Bit 5` (`0x20`): Rear Left Door ($1 = \text{Open}$)
  - `Bit 4` (`0x10`): Rear Right Door ($1 = \text{Open}$)
  - `Bit 3` (`0x08`): Boot / Trunk ($1 = \text{Open}$)
  - `Bit 2` (`0x04`): PSA Comfort CAN body bus active / idle flag (Always `1` in nominal closed state `04 00`; **MUST NOT** be mapped to hood)
  - `Bit 1` (`0x02`): Rear window microswitch
  - `Bit 0` (`0x01`): Fuel flap microswitch
- **Payload Layout (Byte 1):**
  - `Bit 0` (`0x01`): Handbrake Status ($1 = \text{Engaged}$)

---

# 3. Headunit Serial Protocol Mappings

### 3.1 Hiworld PSA Door & Window Frame (`Cmd 0x12` / `Handle.DoorWindowState`)
- **Sync Header:** `0x5A 0xA5`
- **Length ($L$):** `0x0A` (10 payload bytes)
- **Command ID:** `0x12` (`18` decimal / `Handle.DoorWindowState`)
- **Payload Layout (10 Bytes):**
  - `Byte 0`: Fixed `0x00`
  - `Byte 1`: Fixed `0x04`
  - `Byte 2`:
    - `Bit 7`: Driver Front Door (FL) ($1 = \text{Open}$) (`0x80`)
    - `Bit 6`: Passenger Front Door (FR) ($1 = \text{Open}$) (`0x40`)
    - `Bit 5`: Rear Left Door (RL) ($1 = \text{Open}$) (`0x20`)
    - `Bit 4`: Rear Right Door (RR) ($1 = \text{Open}$) (`0x10`)
    - `Bit 3`: Trunk / Boot ($1 = \text{Open}$) (`0x08`)
    - `Bit 2`: Hood / Base Active Flag ($1 = \text{Active}$) (`0x04`)
  - `Byte 3..8`: Reserved padding `0x00 0x00 0x00 0x00 0x00 0x00`
  - `Byte 9`: Fixed `0x03` (PSA Model / Protocol Sub-Byte)
- **Checksum:** `((Length + CmdID + sum(Payload)) - 1) & 0xFF`
- **Total Frame Wire Length:** 15 bytes (`5A A5 0A 12 00 04 [Byte 2] 00 00 00 00 00 00 03 [Checksum]`)

### 3.2 Periodic Refresh Timing
Android Head Units implement an internal inactivity timeout (~1.5s) on the door overlay popup. When any door, trunk, or hood is open:
- The initial frame is sent immediately upon transition.
- Refresh frames are periodically re-broadcast (every 500 ms) while any door remains open.
- When all doors close, an all-closed frame (`Byte 2 = 0x04`) is transmitted immediately.

---

# 4. Pure C99 Firmware Implementation

```c
#ifndef CANBOX_DOORS_H
#define CANBOX_DOORS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define HIWORLD_SOF1        0x5A
#define HIWORLD_SOF2        0xA5
#define HIWORLD_CMD_DOOR    0x12

typedef struct {
    bool door_front_left;
    bool door_front_right;
    bool door_rear_left;
    bool door_rear_right;
    bool trunk_open;
    bool hood_open;
    bool handbrake_pulled;
} psa_doors_state_t;

typedef void (*canbox_uart_tx_fn)(const uint8_t *buf, size_t len);

typedef struct {
    psa_doors_state_t state;
    canbox_uart_tx_fn uart_tx;
} psa_doors_ctx_t;

static inline void psa_doors_init(psa_doors_ctx_t *ctx, canbox_uart_tx_fn uart_tx) {
    memset(ctx, 0, sizeof(psa_doors_ctx_t));
    ctx->uart_tx = uart_tx;
}

/* Transmit Hiworld Door State Frame (Cmd 0x12, 10-byte payload) */
static inline void psa_doors_send_hiworld(psa_doors_ctx_t *ctx) {
    if (!ctx->uart_tx) return;

    uint8_t p[15];
    p[0] = HIWORLD_SOF1;        /* 0x5A */
    p[1] = HIWORLD_SOF2;        /* 0xA5 */
    p[2] = 0x0A;                /* Length: 10 Payload bytes */
    p[3] = HIWORLD_CMD_DOOR;    /* Cmd 0x12 */
    p[4] = 0x00;                /* Byte 0 */
    p[5] = 0x04;                /* Byte 1 */

    uint8_t b2 = 0x04;          /* Base active flag */
    if (ctx->state.door_front_left)  b2 |= 0x80;
    if (ctx->state.door_front_right) b2 |= 0x40;
    if (ctx->state.door_rear_left)   b2 |= 0x20;
    if (ctx->state.door_rear_right)  b2 |= 0x10;
    if (ctx->state.trunk_open)       b2 |= 0x08;
    if (ctx->state.hood_open)        b2 |= 0x04;
    p[6] = b2;                  /* Byte 2 */

    p[7]  = 0x00;               /* Byte 3 */
    p[8]  = 0x00;               /* Byte 4 */
    p[9]  = 0x00;               /* Byte 5 */
    p[10] = 0x00;               /* Byte 6 */
    p[11] = 0x00;               /* Byte 7 */
    p[12] = 0x00;               /* Byte 8 */
    p[13] = 0x03;               /* Byte 9: Sub-type */

    uint8_t sum = 0;
    for (size_t i = 2; i <= 13; i++) {
        sum = (uint8_t)(sum + p[i]);
    }
    p[14] = (uint8_t)((sum - 1) & 0xFF);

    ctx->uart_tx(p, 15);
}

/* Process PSA CAN 0x220 / 0x221 Frame */
static inline void psa_doors_process_can_0x220(psa_doors_ctx_t *ctx, const uint8_t *data, uint8_t dlc) {
    if (!ctx || !data || dlc < 1) return;

    uint8_t b0 = data[0];
    ctx->state.door_front_left  = (b0 & 0x80) ? true : false;
    ctx->state.door_front_right = (b0 & 0x40) ? true : false;
    ctx->state.door_rear_left   = (b0 & 0x20) ? true : false;
    ctx->state.door_rear_right  = (b0 & 0x10) ? true : false;
    ctx->state.trunk_open       = (b0 & 0x08) ? true : false;
    ctx->state.hood_open        = false; /* Bit 2 is body bus idle active flag, NOT hood */

    if (dlc >= 2) {
        ctx->state.handbrake_pulled = (data[1] & 0x01) ? true : false;
    }

    psa_doors_send_hiworld(ctx);
}

#endif /* CANBOX_DOORS_H */
```

---

# 5. Verification Vectors & Simulation Harness

### Vector 1: Driver Front Door Open
- **CAN ID `0x220` Injection:**
  ```bash
  cansend vcan0 220#8000
  ```
- **Expected UART Output (Hiworld `0x12`, 10-byte payload):**
  - Frame: `5A A5 0A 12 00 04 84 00 00 00 00 00 00 03 A6`
  - Checksum Calculation: `(0x0A + 0x12 + 0x00 + 0x04 + 0x84 + 0x00 + 0x00 + 0x00 + 0x00 + 0x00 + 0x00 + 0x03 - 1) & 0xFF = 0xA6`

### Vector 2: Front Left + Rear Left Doors Open
- **CAN ID `0x220` Injection:**
  ```bash
  cansend vcan0 220#A000
  ```
- **Expected UART Output (Hiworld `0x12`):**
  - Frame: `5A A5 0A 12 00 04 A4 00 00 00 00 00 00 03 C6`

### Vector 3: Rear Left Door Open
- **CAN ID `0x220` Injection:**
  ```bash
  cansend vcan0 220#2000
  ```
- **Expected UART Output (Hiworld `0x12`):**
  - Frame: `5A A5 0A 12 00 04 24 00 00 00 00 00 00 03 46`

### Vector 4: All Doors Closed
- **CAN ID `0x220` Injection:**
  ```bash
  cansend vcan0 220#0000
  ```
- **Expected UART Output (Hiworld `0x12`):**
  - Frame: `5A A5 0A 12 00 04 04 00 00 00 00 00 00 03 26`
