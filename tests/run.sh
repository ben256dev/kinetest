#!/usr/bin/env bash
# Build every implementation, run the conformance cases through them, and check.
#   tests/run.sh            host (Linux x86-64): C, C3, asm, Godot C, GDScript, NativeIK
# Needs: cc, python3; optional: c3c (C3 solvers), godot4 (GDScript/extension).
set -euo pipefail
cd "$(dirname "$0")/.."
out=tests/out
mkdir -p "$out"
python3 tests/gen_cases.py "$out/cases.bin" >/dev/null

defs=() srcs=()
if command -v c3c >/dev/null; then
    (cd c3 && c3c static-lib ik.c3 -O3 -o limb >/dev/null)
    defs+=(-DKINETEST_C3 -Ic3/headers/linux-x64) srcs+=(c3/limb.a)
    [[ "$(uname -m)" == x86_64 ]] && defs+=(-DKINETEST_ASM) srcs+=(asm/ik_x86_64.S)
    if [[ "$(uname -m)" == x86_64 ]] && command -v "${FASMG:-fasmg}" >/dev/null; then
        asm/build_fasmg.sh linux "$out/fasm-linux.o"
        defs+=(-DKINETEST_FASM) srcs+=("$out/fasm-linux.o")
    else
        echo "WARNING: fasmg not found on PATH: skipping the fasmg solvers" >&2
    fi
else
    echo "WARNING: c3c not found on PATH: skipping the C3 and asm solvers" >&2
fi
"${CC:-cc}" -std=gnu11 -O3 -ffp-contract=off -Wall -Wextra -Wno-unused-function \
    -DHARNESS_PLATFORM="\"linux-$(uname -m)-$(basename "${CC:-cc}")\"" "${defs[@]}" \
    -o "$out/harness" tests/harness.c "${srcs[@]}" -lm
"$out/harness" "$out/cases.bin" "$out/results-host.bin"
results=("$out/results-host.bin")

if command -v "${GODOT:-godot4}" >/dev/null; then
    godot/native/build.sh >/dev/null
    "${GODOT:-godot4}" --headless --path godot --editor --quit >/dev/null 2>&1 || true
    "${GODOT:-godot4}" --headless --path godot --script res://tests/conformance.gd -- \
        "$PWD/$out/cases.bin" "$PWD/$out/results-godot.bin" 2>&1 | grep -v '^Godot Engine'
    results+=("$out/results-godot.bin")
else
    echo "WARNING: godot4 not found on PATH: skipping GDScript and NativeIK" >&2
fi
python3 tests/check.py "$out/cases.bin" "${results[@]}" "$@"
