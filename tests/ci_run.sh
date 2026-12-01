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

# Speed on this runner's real CPU (shared CI hardware: indicative only).
# Median of 3 runs per row; one notice per platform.
echo "== benchmark: native build, 20M iterations, median of 3 runs"
"${CC:-cc}" -std=gnu11 -O3 -ffp-contract=off -Wall -Wextra -Wno-unused-function \
    -DKINETEST_C3 -DKINETEST_ASM ${fasm[@]+"${fasm[@]}"} -I"$hdr" \
    -o "$out/kinetest$exe" ik_speed_test.c "$asm" "$lib" "${libs[@]}"
for run in 1 2 3; do "$out/kinetest$exe" 20000000 0 0 1.2 0.7 1 0.8; done > "$res/$target-bench.txt"
awk -F': ' '{
        label = $1
        if (!(label in n)) order[++count] = label
        match($0, /avg_ns=[0-9.]+/)
        v[label, ++n[label]] = substr($0, RSTART + 7, RLENGTH - 7) + 0
    }
    END {
        for (i = 1; i <= count; i++) {
            l = order[i]; k = n[l]
            for (a = 1; a <= k; a++) for (b = a + 1; b <= k; b++)
                if (v[l, b] < v[l, a]) { t = v[l, a]; v[l, a] = v[l, b]; v[l, b] = t }
            printf "%-26s %6.2f ns\n", l, v[l, int((k + 1) / 2)]
        }
    }' "$res/$target-bench.txt" | tee "$res/$target-bench-median.txt"
if [[ -n "${GITHUB_ACTIONS:-}" ]]; then
    # Patterns and replacements in variables: bash 3.2 (macOS) keeps the
    # quotes of a quoted replacement literally.
    body=$(echo "CPU: ${cpu:-unknown}"; cat "$res/$target-bench-median.txt")
    pct='%' pct_esc='%25' nl=$'\n' nl_esc='%0A'
    body=${body//$pct/$pct_esc}
    echo "::notice title=bench $target::${body//$nl/$nl_esc}"
fi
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
