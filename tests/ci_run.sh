#!/usr/bin/env bash
# Run the conformance suite natively on this machine (used by CI).
#   tests/ci_run.sh <target>     targets as in tests/cross_build.sh
# Expects, from the CI build job:
#   tests/out/cases.bin
#   tests/out/<target>/harness[.exe]      zig cross build (C, C3, asm, Godot C)
#   tests/out/c3native-<target>/          C3 library for this platform's own ABI
# Env: CC (native compiler), GODOT (Godot binary; optional), PYTHON.
# Writes tests/out/results/<target>-{zig,native,godot}.bin
set -euo pipefail
cd "$(dirname "$0")/.."
target=${1:?usage: tests/ci_run.sh <target>}
out=tests/out res=tests/out/results
mkdir -p "$res"
exe= libs=(-lm)
if [[ "$target" == windows-* ]]; then exe=.exe libs=(-ldbghelp); fi
winpath() { if command -v cygpath >/dev/null; then cygpath -w "$1"; else echo "$1"; fi; }

cpu=$(sysctl -n machdep.cpu.brand_string 2>/dev/null || grep -m1 -E 'model name|Hardware|CPU part' /proc/cpuinfo 2>/dev/null | cut -d: -f2- || true)
cpu=$(echo "$cpu" | xargs)
echo "CPU: ${cpu:-unknown}"
[[ -n "${GITHUB_ACTIONS:-}" ]] && echo "::notice title=cpu $target::${cpu:-unknown}"

echo "== zig cross-built harness"
chmod +x "$out/$target/harness$exe" 2>/dev/null || true
"$out/$target/harness$exe" "$out/cases.bin" "$res/$target-zig.bin"

if ! command -v "${CC:-cc}" >/dev/null; then
    echo "== no native compiler (${CC:-cc}) on this runner: skipping native build"
else
echo "== native compiler: ${CC:-cc} ($("${CC:-cc}" --version | head -1))"
case "$target" in *x86_64) asm=asm/ik_x86_64.S ;; *) asm=asm/ik_aarch64.S ;; esac
c3="$out/c3native-$target"
lib=$(ls "$c3"/limb.* | head -1)
hdr=$(dirname "$(find "$c3/headers" -name limb.h | head -1)")
fasm=()   # fasmg object from the build job (x86-64 targets)
[[ -f "$out/$target/fasm.o" ]] && fasm=(-DKINETEST_FASM "$out/$target/fasm.o")
"${CC:-cc}" -std=gnu11 -O3 -ffp-contract=off -Wall -Wextra -Wno-unused-function \
    -DKINETEST_C3 -DKINETEST_ASM -DHARNESS_PLATFORM="\"$target-$(basename "${CC:-cc}")\"" \
    -I"$hdr" -o "$out/harness-native$exe" tests/harness.c "$asm" ${fasm[@]+"${fasm[@]}"} "$lib" "${libs[@]}"
"$out/harness-native$exe" "$out/cases.bin" "$res/$target-native.bin"
fi

if [[ -n "${GODOT:-}" ]]; then
    echo "== Godot ($("$GODOT" --version))"
    # The CI build job ships prebuilt extensions; build here only if missing.
    if ! ls godot/native/bin/*"$(echo "$target" | sed 's/aarch64/arm64/; s/-/./')"* >/dev/null 2>&1; then
        TARGET="$target" godot/native/build.sh
    fi
    "$GODOT" --headless --path godot --editor --quit >/dev/null 2>&1 || true
    "$GODOT" --headless --path godot --script res://tests/conformance.gd -- \
        "$(winpath "$PWD/$out/cases.bin")" "$(winpath "$PWD/$res/$target-godot.bin")"
    test -s "$res/$target-godot.bin"
fi
ls -la "$res"
