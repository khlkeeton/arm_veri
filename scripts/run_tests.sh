#!/usr/bin/env bash
#
# Regression runner for the ARMv7-M SoC project.
#
# Executes every test declared in scripts/tests.list, prints a summary and
# exits non-zero if any test fails. Used locally (make test) and in GitHub
# Actions.
#
# Environment:
#   TEST_FILTER=<substr>   run only tests whose name contains <substr>
#   SIM_TIMEOUT=<sec>      per-test simulation timeout (default 300)
#
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

MANIFEST="$ROOT/scripts/tests.list"
BUILD_DIR="$ROOT/build"
LOG_DIR="$BUILD_DIR/logs"
mkdir -p "$BUILD_DIR" "$LOG_DIR"

SIM_TIMEOUT="${SIM_TIMEOUT:-300}"
FILTER="${TEST_FILTER:-}"

if ! command -v iverilog >/dev/null 2>&1; then
    echo "error: iverilog not found on PATH" >&2
    exit 1
fi

PASS=0
FAIL=0
SKIP=0
declare -a FAILED

log_and_check() {
    # log_and_check <logfile> — a test passes iff vvp exited 0 and the log
    # contains a final "TEST PASSED" marker.
    local log="$1" rc="$2"
    if [ "$rc" -ne 0 ]; then
        return 1
    fi
    grep -q "^TEST PASSED" "$log"
}

run_unit_test() {
    local name="$1" tb="$2" rtl="$3"
    local vvp="$BUILD_DIR/${name}.vvp"
    local log="$LOG_DIR/${name}.log"

    echo "--- [U] $name"
    # shellcheck disable=SC2086
    if ! iverilog -g2012 -Wall -s "$(basename "$tb" .v)" \
            -o "$vvp" $rtl "$tb" >"$log" 2>&1; then
        echo "    compile FAILED (see $log)"
        tail -n 15 "$log"
        FAIL=$((FAIL + 1)); FAILED+=("$name")
        return
    fi

    local rc=0
    timeout "$SIM_TIMEOUT" vvp "$vvp" >>"$log" 2>&1 || rc=$?
    if log_and_check "$log" "$rc"; then
        echo "    PASS"
        PASS=$((PASS + 1))
    else
        echo "    FAIL (rc=$rc, see $log)"
        tail -n 20 "$log"
        FAIL=$((FAIL + 1)); FAILED+=("$name")
    fi
}

run_sw_test() {
    local name="$1" src="$2"
    local log="$LOG_DIR/${name}.log"
    local hex="$BUILD_DIR/sw/$(basename "$src" .s).hex"
    local tb="$ROOT/tb/tb_soc.v"

    echo "--- [S] $name"
    if [ ! -f "$tb" ]; then
        echo "    SKIP: SoC testbench not present yet ($tb)"
        SKIP=$((SKIP + 1))
        return
    fi
    if [ ! -f "$hex" ]; then
        echo "    FAIL: missing software image $hex (run scripts/build_sw.sh)"
        FAIL=$((FAIL + 1)); FAILED+=("$name")
        return
    fi

    local vvp="$BUILD_DIR/${name}.vvp"
    local rc=0
    # Compile the SoC testbench together with all RTL (recursive; future
    # phases add subdirectories such as rtl/scs/). find avoids the literal
    # -glob problem when no subdir matches.
    local rtl_srcs
    rtl_srcs="$(find "$ROOT/rtl" -name '*.v' | sort)"
    # shellcheck disable=SC2086
    if ! iverilog -g2012 -Wall -s tb_soc -o "$vvp" \
            "$tb" $rtl_srcs >"$log" 2>&1; then
        echo "    compile FAILED (see $log)"
        tail -n 15 "$log"
        FAIL=$((FAIL + 1)); FAILED+=("$name")
        return
    fi

    timeout "$SIM_TIMEOUT" vvp "$vvp" \
        +hexfile="$hex" +testname="$name" >>"$log" 2>&1 || rc=$?
    if log_and_check "$log" "$rc"; then
        echo "    PASS"
        PASS=$((PASS + 1))
    else
        echo "    FAIL (rc=$rc, see $log)"
        tail -n 20 "$log"
        FAIL=$((FAIL + 1)); FAILED+=("$name")
    fi
}

# ---- main -------------------------------------------------------------------

if [ ! -f "$MANIFEST" ]; then
    echo "error: manifest $MANIFEST not found" >&2
    exit 1
fi

# Build software images once up-front (only if some S test is registered).
if ! grep -qE '^S\|' "$MANIFEST"; then
    :
else
    if [ -z "$FILTER" ] || [ "${SKIP_SW:-0}" != "1" ]; then
        if ! "$ROOT/scripts/build_sw.sh" >"$LOG_DIR/build_sw.log" 2>&1; then
            echo "error: software build failed:" >&2
            tail -n 20 "$LOG_DIR/build_sw.log" >&2
            exit 1
        fi
    fi
fi

while IFS='|' read -r kind name spec extras || [ -n "${kind:-}" ]; do
    # skip blanks and comments
    case "$kind" in ''|\#*) continue ;; esac
    if [ -n "$FILTER" ] && [[ "$name" != *"$FILTER"* ]]; then
        continue
    fi
    case "$kind" in
        U) run_unit_test "$name" "$spec" "$extras" ;;
        S) run_sw_test "$name" "$spec" ;;
        *) echo "warning: unknown test kind '$kind' for '$name'" >&2 ;;
    esac
done < "$MANIFEST"

echo
echo "=============================================="
echo " regression summary: $PASS passed, $FAIL failed, $SKIP skipped"
if [ "$FAIL" -gt 0 ]; then
    echo " failed tests: ${FAILED[*]}"
    echo "=============================================="
    echo "TEST FAILED"
    exit 1
fi
echo "=============================================="
echo "TEST PASSED"
exit 0