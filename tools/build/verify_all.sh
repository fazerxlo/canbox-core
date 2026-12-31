#!/usr/bin/env bash
# tools/build/verify_all.sh - Token-efficient parallel full verification gate
# Runs core verification targets in parallel: native unit tests, integration tests,
# STM32 build, NUC131 build, and doc/path hygiene lint (plus optional ESP32 build).
# Emits compact summary on success to avoid token context inflation.
set -eo pipefail

PIO="$(command -v pio || echo "$HOME/.platformio/penv/bin/pio")"
if [ ! -x "$PIO" ]; then
    echo "Error: PlatformIO CLI not found at $PIO" >&2
    exit 1
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT_DIR"

WITH_ESP32="${WITH_ESP32:-0}"
for arg in "$@"; do
    case "$arg" in
        --with-esp32|--esp32|-a|--all)
            WITH_ESP32=1
            ;;
    esac
done

START_TIME=$(date +%s)
echo "=== OpenCanbox Verification Gate (Parallel) ==="

TMP_DIR="$(mktemp -d /tmp/opencanbox_verify.XXXXXX)"
trap 'rm -rf "$TMP_DIR"' EXIT

run_doc_hygiene_lint() {
    python3 - <<'PY'
import pathlib
import re
import sys

root = pathlib.Path(".").resolve()
errors = []

md_files = [root / "README.md", root / "AGENTS.md", root / "tools" / "README.md"]
md_files += sorted((root / "doc").rglob("*.md"))
md_files += sorted((root / ".agents" / "skills").rglob("*.md"))
vscode_files = sorted((root / ".vscode").glob("*.json"))

forbidden_path_re = re.compile(r"(/home/[A-Za-z0-9_.-]+|file:///)")
forbidden_vin_re = re.compile(r"VF36JRHRH\w*")
doc_code_fence_re = re.compile(r"^```[ \t]*(c|cpp|h|hpp|python|py|asm)\b", re.IGNORECASE | re.MULTILINE)
fenced_block_re = re.compile(r"```.*?```", re.DOTALL)
md_link_re = re.compile(r"!?\[[^\]]*\]\(([^)\s#]+)(?:#[^)]*)?\)")

for vf in vscode_files:
    txt = vf.read_text(encoding="utf-8", errors="replace")
    for idx, line in enumerate(txt.splitlines(), 1):
        if forbidden_path_re.search(line):
            errors.append(f"{vf.relative_to(root)}:{idx}: local filesystem path found")

for mf in md_files:
    if not mf.exists():
        errors.append(f"missing expected markdown file: {mf.relative_to(root)}")
        continue
    rel_mf = mf.relative_to(root)
    txt = mf.read_text(encoding="utf-8", errors="replace")

    for idx, line in enumerate(txt.splitlines(), 1):
        if forbidden_path_re.search(line):
            errors.append(f"{rel_mf}:{idx}: forbidden /home/ or file:/// path")
        if forbidden_vin_re.search(line):
            errors.append(f"{rel_mf}:{idx}: private bench VIN found in documentation")

    if rel_mf.parts[0] == "doc":
        for m in doc_code_fence_re.finditer(txt):
            line_no = txt.count("\n", 0, m.start()) + 1
            errors.append(f"{rel_mf}:{line_no}: embedded '{m.group(1)}' source block prohibited in doc/")

    prose = fenced_block_re.sub("", txt)
    for target in md_link_re.findall(prose):
        if target.startswith(("http://", "https://", "mailto:")):
            continue
        resolved = (mf.parent / target).resolve()
        # Only enforce existence for links resolving within this repository
        try:
            resolved.relative_to(root)
        except ValueError:
            continue
        if not resolved.exists():
            errors.append(f"{rel_mf}: broken relative link -> {target}")

if errors:
    for err in errors:
        print(f"error: {err}")
    sys.exit(1)

print(f"Checked {len(md_files)} Markdown files and {len(vscode_files)} VS Code configs: 0 issues.")
PY
}

# Launch core verification targets concurrently
"$PIO" test -e native_test_runner > "$TMP_DIR/unit.log" 2>&1 &
PID_UNIT=$!

"$PIO" test -e integration_test > "$TMP_DIR/int.log" 2>&1 &
PID_INT=$!

"$PIO" run -s -e stm32_cbox > "$TMP_DIR/stm32.log" 2>&1 &
PID_STM=$!

"$PIO" run -s -e raise_nuc131 > "$TMP_DIR/nuc131.log" 2>&1 &
PID_NUC=$!

run_doc_hygiene_lint > "$TMP_DIR/doc_lint.log" 2>&1 &
PID_DOC=$!

PID_ESP=""
if [ "$WITH_ESP32" = "1" ]; then
    "$PIO" run -s -e esp32_cbox > "$TMP_DIR/esp32.log" 2>&1 &
    PID_ESP=$!
fi

# Await completion and record exit statuses
STATUS_UNIT=0; wait $PID_UNIT || STATUS_UNIT=$?
STATUS_INT=0; wait $PID_INT || STATUS_INT=$?
STATUS_STM=0; wait $PID_STM || STATUS_STM=$?
STATUS_NUC=0; wait $PID_NUC || STATUS_NUC=$?
STATUS_DOC=0; wait $PID_DOC || STATUS_DOC=$?

STATUS_ESP=0
if [ -n "$PID_ESP" ]; then
    wait $PID_ESP || STATUS_ESP=$?
fi

FAILED=0
TOTAL_TARGETS=5
if [ "$WITH_ESP32" = "1" ]; then
    TOTAL_TARGETS=6
fi

report_test_result() {
    local target_num="$1"
    local name="$2"
    local status="$3"
    local log="$4"

    echo -n "[$target_num] $name... "
    if [ "$status" -eq 0 ]; then
        local summary
        summary=$(grep -E "[0-9]+ test cases:.*succeeded" "$log" | tail -n 1 | tr -d '=' | sed 's/^[[:space:]]*//;s/[[:space:]]*$//' || true)
        [ -z "$summary" ] && summary="PASSED"
        echo "PASSED ($summary)"
    else
        echo "FAILED!"
        local test_fails
        test_fails=$(grep -E "(\[FAILED\]|Expected .* Was )" "$log" || true)
        if [ -n "$test_fails" ]; then
            echo "$test_fails" | head -n 25
            local fail_sum
            fail_sum=$(grep -E "[0-9]+ test cases:.*failed" "$log" | tr -d '=' | sed 's/^[[:space:]]*//;s/[[:space:]]*$//' || true)
            [ -n "$fail_sum" ] && echo "  -> $fail_sum"
        else
            local comp_errors
            comp_errors=$(grep -E "(error:|fatal error:|\*\*\* \[)" "$log" || true)
            if [ -n "$comp_errors" ]; then
                echo "$comp_errors" | head -n 25
            else
                tail -n 25 "$log"
            fi
        fi
        FAILED=1
    fi
}

report_build_result() {
    local target_num="$1"
    local name="$2"
    local status="$3"
    local log="$4"

    echo -n "[$target_num] $name... "
    if [ "$status" -eq 0 ]; then
        echo "PASSED"
    else
        echo "FAILED!"
        local comp_errors
        comp_errors=$(grep -E "(error:|fatal error:|\*\*\* \[)" "$log" || true)
        if [ -n "$comp_errors" ]; then
            echo "$comp_errors" | head -n 25
        else
            tail -n 25 "$log"
        fi
        FAILED=1
    fi
}

# 1. Native Unit Tests
report_test_result "1/$TOTAL_TARGETS" "Native Unit Tests (native_test_runner)" "$STATUS_UNIT" "$TMP_DIR/unit.log"

# 2. Integration Tests
report_test_result "2/$TOTAL_TARGETS" "Integration Tests (integration_test)" "$STATUS_INT" "$TMP_DIR/int.log"

# 3. STM32 Firmware Build (Hiworld Hardware)
report_build_result "3/$TOTAL_TARGETS" "STM32 Firmware Target (stm32_cbox)" "$STATUS_STM" "$TMP_DIR/stm32.log"

# 4. NUC131 Firmware Build (Raise Hardware)
report_build_result "4/$TOTAL_TARGETS" "NUC131 Firmware Target (raise_nuc131)" "$STATUS_NUC" "$TMP_DIR/nuc131.log"

# 5. Documentation, Link & Path Hygiene Lint
report_build_result "5/$TOTAL_TARGETS" "Doc & Path Hygiene Lint (doc/, AGENTS, skills, .vscode)" "$STATUS_DOC" "$TMP_DIR/doc_lint.log"

# Optional 6: ESP32 Firmware Build
if [ "$WITH_ESP32" = "1" ]; then
    report_build_result "6/$TOTAL_TARGETS" "ESP32 Firmware Target (esp32_cbox)" "$STATUS_ESP" "$TMP_DIR/esp32.log"
fi

if [ $FAILED -ne 0 ]; then
    exit 1
fi

ELAPSED=$(($(date +%s) - START_TIME))
echo "=== All ${TOTAL_TARGETS} verification targets passed in ${ELAPSED}s ==="
