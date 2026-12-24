#!/usr/bin/env bash
# Build every software test in sw/tests/*.s into build/sw/<name>.{o,elf,bin,hex}
#
# Toolchain resolution order:
#   1. $ARM_NONE_EABI_BIN  (directory containing arm-none-eabi-* tools)
#   2. arm-none-eabi-* on PATH
#   3. ~/tools/arm/arm-gnu-toolchain-*/bin (local downloaded toolchain)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC_DIR="$ROOT/sw/tests"
OUT_DIR="$ROOT/build/sw"
LD_SCRIPT="$ROOT/scripts/test.ld"

find_toolchain() {
    if [ -n "${ARM_NONE_EABI_BIN:-}" ] &&
       [ -x "${ARM_NONE_EABI_BIN}/arm-none-eabi-as" ]; then
        echo "$ARM_NONE_EABI_BIN"
        return 0
    fi
    if command -v arm-none-eabi-as >/dev/null 2>&1; then
        dirname "$(command -v arm-none-eabi-as)"
        return 0
    fi
    for d in "$HOME"/tools/arm/arm-gnu-toolchain-*/bin; do
        if [ -x "$d/arm-none-eabi-as" ]; then
            echo "$d"
            return 0
        fi
    done
    return 1
}

TC="$(find_toolchain)" || {
    echo "error: arm-none-eabi toolchain not found." >&2
    echo "       Set ARM_NONE_EABI_BIN or install gcc-arm-none-eabi." >&2
    exit 1
}

AS="$TC/arm-none-eabi-as"
LD="$TC/arm-none-eabi-ld"
OBJCOPY="$TC/arm-none-eabi-objcopy"

mkdir -p "$OUT_DIR"

shopt -s nullglob
sources=("$SRC_DIR"/*.s)
if [ ${#sources[@]} -eq 0 ]; then
    echo "build_sw: no sources in $SRC_DIR"
    exit 0
fi

for src in "${sources[@]}"; do
    name="$(basename "$src" .s)"
    obj="$OUT_DIR/$name.o"
    elf="$OUT_DIR/$name.elf"
    bin="$OUT_DIR/$name.bin"
    hex="$OUT_DIR/$name.hex"
    echo "build_sw: $name"
    "$AS" -mcpu=cortex-m3 -mthumb -EL -o "$obj" "$src"
    "$LD" -T "$LD_SCRIPT" -e 0 -o "$elf" "$obj"
    "$OBJCOPY" -O binary "$elf" "$bin"
    python3 "$ROOT/scripts/bin2memh.py" "$bin" "$hex"
done

echo "build_sw: done (${#sources[@]} programs)"