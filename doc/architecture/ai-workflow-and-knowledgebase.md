# Token-Optimized AI Workflow, Skills & Knowledgebase

OpenCanbox Core is structured for deterministic, low-token AI-assisted firmware engineering. Instead of scanning multi-megabyte CAN logs or broad C files interactively, agents combine declarative rules ([AGENTS.md](../../AGENTS.md)), task-specific skills ([.agents/skills/](../../.agents/skills/)), O(1) symbol indexing ([code_map.py](../../tools/build/code_map.py)), and single-pass Python log analyzers (`tools/analysis/`).

---

## 1. Fast-Path Context Architecture

```mermaid
flowchart LR
    A["AGENTS.md (Always-loaded invariants & subsystem lookup)"] --> B["code_map.py (Exact file:Start-End spans)"]
    A --> C[".agents/skills/*/SKILL.md (On-demand domain workflows)"]
    B --> D["Surgical <=120-line parallel reads & atomic edits"]
    C --> E["tools/analysis/*.py (Single-pass log & SVT triage)"]
    E --> D
    D --> F["test_fast.sh -> single verify_all.sh gate"]
```

### Core Token-Efficiency Rules ([AGENTS.md](../../AGENTS.md))

1. **Parallel Batching & Hard 120-Line Read Cap:** Batch independent searches, bounded file reads (`<= 120` lines per span), and multi-file edits into parallel tool turns (`3–6` calls/turn). Never dump whole `.c` files or raw `.log` captures into context.
2. **3-Turn Fast Path for Verified Specs & Diagnosed Bugs:**
   - **Turn 1 (Locate & Read):** Run `./tools/build/code_map.py <CAN_ID|Cmd|symbol>` alongside bounded `read_file` calls on the target decoder, builder, and Unity test file. Treat verified `doc/vehicles/` and `doc/protocols/` tables as ground truth without exploratory re-audits.
   - **Turn 2 (Atomic Batch Edit):** Update state structs, L2 decoder, L5 builder, `src/CMakeLists.txt` (if adding files), `setUp()` test resets, and Unity assertions in one parallel batch.
   - **Turn 3 (Test Fast, Gate Once):** Validate quickly with `./tools/build/test_fast.sh`, then run `./tools/build/verify_all.sh` **strictly once** at task completion without polling loops.
3. **2-Turn Live Hardware Circuit Breaker & Automated `can0` Ablation:**
   - Never flash or reset live MCU/Head Unit hardware without explicit user approval, and manage `can0` strictly via `./tools/bench/slcan.sh`.
   - On unexpected `TEC`/`LEC`, SLCAN, or SWD anomalies, execute **at most one** consolidated diagnostic check (`./tools/flash/nuc131_diag.py` + `ip -s link show can0` + competing process check); if unresolved, stop immediately and report register evidence.
   - For missing-ECU frame dependencies, extract all IDs/periods from `dump_*.log` in Turn 1 and run a single automated binary-search ablation script on `can0` in Turn 2.

---

## 2. Domain Skills Catalog (`.agents/skills/`)

Agents load a skill's `SKILL.md` only when the user request matches its trigger domain:

| Skill | Definition | Primary Trigger & Workflow |
| :--- | :--- | :--- |
| `implement-from-spec` | [SKILL.md](../../.agents/skills/implement-from-spec/SKILL.md) | Implement decoders/builders directly from verified `doc/` bitfield tables in `<= 3` turns |
| `fast-path-bugfix` | [SKILL.md](../../.agents/skills/fast-path-bugfix/SKILL.md) | Minimal-token bug resolution when target function, CAN ID, or payload RCA is already known |
| `analyze-canbox-log` | [SKILL.md](../../.agents/skills/analyze-canbox-log/SKILL.md) | Single-pass causal audit of `dump_*.log` E2E sessions or `.csniff` sniffer captures |
| `fix-canbox-from-log` | [SKILL.md](../../.agents/skills/fix-canbox-from-log/SKILL.md) | End-to-end pipeline: triage `dump_*.log` anomaly -> patch firmware -> add regression test |
| `analyze-can-state-changes` | [SKILL.md](../../.agents/skills/analyze-can-state-changes/SKILL.md) | Discover unknown CAN IDs and bitfields changing during physical vehicle switches/events |
| `extract-alert-log` | [SKILL.md](../../.agents/skills/extract-alert-log/SKILL.md) | Decode PSA alert journals (`0x120`), real-time popups (`0x1A1`), and Hiworld `0x42`/`0xEA` frames |
| `debug-canbox-firmware-live` | [SKILL.md](../../.agents/skills/debug-canbox-firmware-live/SKILL.md) | Non-destructive live SWD + `can0` + Android Head Unit (`adb`) diagnosis before any flash/reset |
| `test-bsi-workbench` | [SKILL.md](../../.agents/skills/test-bsi-workbench/SKILL.md) | Physical Peugeot 407 BSI + RD4 workbench verification and 9-ECU modular exclusion rules |
| `test-oem-canbox-svt` | [SKILL.md](../../.agents/skills/test-oem-canbox-svt/SKILL.md) | Deterministic preflight and SVT suite execution on physical Raise, Hiworld, and SimpleSoft boxes |
| `analyze-canbox-svt-failures` | [SKILL.md](../../.agents/skills/analyze-canbox-svt-failures/SKILL.md) | Triage and fix SVT test failures on OpenCanbox Core hardware (`can0` + UART) in `<= 3` turns |
| `analyze-oem-svt-failures` | [SKILL.md](../../.agents/skills/analyze-oem-svt-failures/SKILL.md) | Audit and compare SVT reports (`report.md`, `can.log`, `uart.jsonl`) across OEM boxes |

---

## 3. Code Navigation & Single-Pass Log Triage Pipeline

### Instant Symbol & Protocol Locator (`code_map.py`)

Instead of chaining `grep` and `find` across directories, [code_map.py](../../tools/build/code_map.py) indexes headers, L2 profiles, L3 router, L4/L5 protocol builders, Unity tests, and specs—returning exact `[StartLine-EndLine]` spans for `read_file`:

```bash
# Locate every decoder, builder, router rule, and test touching CAN 0x1E3 or Hiworld Cmd 0x31
./tools/build/code_map.py 0x1E3 0x31

# List function spans matching a subsystem prefix
./tools/build/code_map.py --funcs psa_hvac
```

### Single-Call Log & Differential Analysis (`tools/analysis/`)

Raw bench captures (`dump_*.log`, `.csniff`, SVT `uart.jsonl`) frequently exceed `5–50 MB`. Always reduce logs to compact transition summaries in a single CLI invocation (`| head -n 40` when exploring):

```bash
# 1. Triage an E2E dump_*.log session (CAN transitions, [APP_UART_RX], [APP_UART_TX], timing anomalies)
./tools/analysis/triage_canbox_log.py dump_2026-12-01_14-20-00.log

# 2. Compare OEM reference [ORIG_CANBOX] vs OpenCanbox [APP_UART_TX] for specific CAN/UART IDs
./tools/analysis/diff_canbox_frames.py dump_2026-12-01_14-20-00.log -c 1D0 1E3 -p 31 -s

# 3. Stream raw CAN captures to isolate bitfield deltas on target IDs
./tools/analysis/analyze_can_state_changes.py capture.log -c 165 225 -d

# 4. Reconstruct an on-box Cmd 0xD1 delta sniffer capture (.csniff) offline
./tools/analysis/reconstruct_sniffer_dump.py session.csniff
```

---

## 4. Cross-Repository Knowledgebase & Subagent Boundaries

OpenCanbox Core fits into a multi-repository automotive workbench ecosystem using relative sibling paths (keeping documentation free of host-specific absolute filesystem paths or private vehicle identifiers):

| Sibling Workspace | Role & AI Access Policy |
| :--- | :--- |
| `../psa-ai-knowledge/runbooks/` | Cross-repository operational runbooks (`01..09_*.md`), bench topology notes, and reusable hardware troubleshooting playbooks |
| `../simulator` | Python/SocketCAN PSA CAN2004 multi-ECU bus simulator paired with `can0` / `vcan0` when physical BSI hardware is offline |
| `../QF_Canbus_system` | Companion Android Head Unit Java/APK layer. **Never** grep or decompile `../QF_Canbus_system` when tracing packets already documented in `canbox-core/doc/`; delegate external binary/decompiled ASM audits (`> 300` lines) to the read-only `research` subagent so main context stays clean |

---

## 5. Helper Scripts

| Script | Role |
| :--- | :--- |
| [tools/build/code_map.py](../../tools/build/code_map.py) | Fast `[StartLine-EndLine]` locator for C functions, structs, CAN IDs, and UART opcodes |
| [tools/analysis/triage_canbox_log.py](../../tools/analysis/triage_canbox_log.py) | Single-pass `dump_*.log` anomaly, state-transition, and CAN-to-UART causality analyzer |
| [tools/analysis/diff_canbox_frames.py](../../tools/analysis/diff_canbox_frames.py) | Byte-level differential comparator between OEM reference and OpenCanbox UART frames |
| [tools/analysis/analyze_can_state_changes.py](../../tools/analysis/analyze_can_state_changes.py) | Streaming bitfield delta finder for raw CAN bus captures |
| [tools/analysis/reconstruct_sniffer_dump.py](../../tools/analysis/reconstruct_sniffer_dump.py) | Offline reconstructor for `Cmd 0xD1` `.csniff` delta captures |
| [tools/analysis/triage_svt_failures.py](../../tools/analysis/triage_svt_failures.py) | Single-run SVT failure root-cause extractor and `--matrix` multi-box scorecard generator |
| [tools/bench/record_repro_session.py](../../tools/bench/record_repro_session.py) | Synchronized SocketCAN + UART + Android ADB `logcat` repro session recorder |
