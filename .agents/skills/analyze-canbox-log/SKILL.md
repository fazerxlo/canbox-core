---
name: analyze-canbox-log
description: >-
  Use this skill when the user asks you to analyze an E2E dump log (`dump_*.log`), an on-box CAN sniffer capture (`*.csniff`, `*_reconstructed.log`), or an audit dossier, or to investigate a Head Unit / CAN bus protocol bug.
---

# Analyze OpenCanbox E2E & Sniffer Logs

**NEVER read raw `dump_*.log` files directly into context.** Use the CLI analysis scripts:

## 1. Automated Triage (<1,500 tokens)
```bash
./tools/analysis/triage_canbox_log.py <dump_file.log>
```
Detects state oscillation/flip-flops, spurious commands vs OEM, bus flooding, and payload length mismatches.

## 2. Byte-Level Differential Analysis
```bash
# Preset mode:
./tools/analysis/diff_canbox_frames.py <dump_file.log> --preset <radar|swc|hvac|doors|trip|tpms|alerts|bsi_config|radio>

# Explicit CAN IDs (-c) and Hiworld CMD hex (-p):
./tools/analysis/diff_canbox_frames.py <dump_file.log> -c 1D0 1E3 0F6 -p 31

# Full command summary (-s) or compressed export:
./tools/analysis/diff_canbox_frames.py <dump_file.log> -s
```

### Preset Reference (Peugeot 407 CAN2004)
| Preset | CAN IDs | Hiworld CMDs |
| :--- | :--- | :--- |
| `radar` | `0E1` | `41` |
| `swc` | `21F`, `221`, `3E5`, `128` | `11`, `21`, `22` |
| `hvac` | `1D0`, `1E3`, `0F6` | `31` |
| `doors` | `036`, `0F6`, `220` | `12` |
| `trip` | `221` (Inst), `2A1` (Trip 1), `261` (Trip 2), `0B6`, `0F6` | `13`, `14`, `15` |
| `tpms` | `3A1`, `1E1` | `18`, `66` |
| `alerts` | `1A1`, `120`, `168` | `42`, `EA` |
| `bsi_config` | `361`, `260`, `036`, `1D0` | `71`, `72`, `76`, `79` |
| `radio` | `165`, `225`, `265`, `2A5`, `0A4`, `09F`/`11F` (TX), `125`, `1A5`, `1E5`, `325`, `365`, `3A5`, `3A6` | `84`, `85`, `86`, `97`, `98`, `56` |

## 3. On-Box Sniffer Captures (`*.csniff` & `*_reconstructed.log`) & Dossier Audits

When analyzing `can_sniff_*_reconstructed.log` or auditing a dossier against `canbox-core`:
1. **Match Both RX & TX Tags:** `*_reconstructed.log` uses `[CAN]` for RX and `[CAN_TX]` for box TX (e.g. `0x09F`). Always match `\[CAN(?:_TX)?\]` and cross-check the raw `.csniff` (`# CANBOX_SNIFF_V1`) alongside `.log`.
2. **Guard Against `reconstruct_sniffer_dump.py` Trailing-Expansion Artifacts:**
   - One-shot `CAN_TX` events with `period_ms=0` (e.g., `0x09F` ISO-TP FC) and `.csniff` files lacking `SUBTYPE_SUMMARY` (`0x02`) are extrapolated to `max_uart_ms` at `DEFAULT_PSA_PERIODS` (`500 ms` fallback).
   - Verify raw `.csniff` line counts before reporting periodic `CAN_TX` floods or post-`30 s` CAN payload "freezes" (sniffer stops at `SNIFFER_MAX_DURATION_S = 30 s` while live UART `0x97`/`0x1A`/`0xEB` resumes).
3. **Recognize `38,400`-Baud Sniffer Saturation & Queue Drops (`SNIFFER_EVENT_QUEUE_SIZE = 32`):**
   - Concurrent `APP_UART_TX` bursts (`0x84`+`0x97`+`0x98`) + `10 ms` `0xD1` batches (`57 B` = `14.8 ms` wire time) can drop bursty CAN frames (`0x0A4` ISO-TP, `0x365`) from `.csniff` and truncate UART frames into accidental valid-checksum slices (e.g. `5AA5003130`).
   - Check decoded UART outputs (`0x97 B9..10` total tracks $\leftarrow$ `0x365 B0`; `0x98` CD-Text $\leftarrow$ `0x0A4`) before concluding a CAN ID was absent on the bus.
4. **Verify Active `Cov` & Signal Ground Truth:**
   - Count a CAN ID as handled (`C`) in `canbox-core` **only** if registered in `s_psa_rules[]` (`src/profiles/profile_psa.c`) or actively transmitted (`0x0E6`, `0x12D`, `0x168` are unhooked).
   - Common PSA CAN2004 pitfalls: `0x2A1` = **Trip 1** vs `0x261` = **Trip 2**; `0x161 B2` oil temp = `raw - 40 °C`; `0x325 B1` (`0x0B`) = disc presence (total tracks in `0x365 B0`); real-car `0x10B` SAS is `DLC 6 @ 100 ms` with `B3 = 0x07` cal/OK flags.
