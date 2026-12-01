#!/usr/bin/env bash
# Cross-compile the conformance harness (C, C3, asm, Godot C solvers) with zig.
#   tests/cross_build.sh <target> [extra cflags...]
# targets: linux-x86_64 linux-aarch64 windows-x86_64 windows-aarch64
#          macos-x86_64 macos-aarch64
#          linux-x86_64-musl linux-aarch64-musl (static, for qemu-user)
# Output: tests/out/<target>/harness[.exe]   Needs: zig, c3c.
set -euo pipefail
cd "$(dirname "$0")/.."
target=${1:?usage: tests/cross_build.sh <target> [cflags...]}
tools=(zig c3c)
[[ "$target" == *x86_64* ]] && tools+=(fasmg)   # fasmg solvers are x86-64 only
for tool in "${tools[@]}"; do
    command -v "$tool" >/dev/null || { echo "error: $tool not found on PATH (needed for cross builds)" >&2; exit 1; }
done
shift
case "$target" in
    linux-x86_64)    zt=x86_64-linux-gnu    c3t=linux-x64     asm=asm/ik_x86_64.S  exe= ;;
    linux-aarch64)   zt=aarch64-linux-gnu   c3t=linux-aarch64 asm=asm/ik_aarch64.S exe= ;;
    # Fully static (musl): runs under qemu-user with no foreign libraries.
    linux-x86_64-musl)  zt=x86_64-linux-musl  c3t=linux-x64     asm=asm/ik_x86_64.S  exe= ;;
    linux-aarch64-musl) zt=aarch64-linux-musl c3t=linux-aarch64 asm=asm/ik_aarch64.S exe= ;;
    windows-x86_64)  zt=x86_64-windows-gnu  c3t=mingw-x64     asm=asm/ik_x86_64.S  exe=.exe ;;
    windows-aarch64) zt=aarch64-windows-gnu c3t=windows-aarch64 asm=asm/ik_aarch64.S exe=.exe ;;
    macos-x86_64)    zt=x86_64-macos        c3t=macos-x64     asm=asm/ik_x86_64.S  exe= ;;
    macos-aarch64)   zt=aarch64-macos       c3t=macos-aarch64 asm=asm/ik_aarch64.S exe= ;;
    *) echo "unknown target $target" >&2; exit 2 ;;
esac
syslibs=
[[ "$target" == windows-* ]] && syslibs="-ldbghelp"  # C3 runtime backtraces
[[ "$target" == *-musl ]] && syslibs="-static"
out=tests/out/$target
mkdir -p "$out/c3"
(cd "$out/c3" && c3c static-lib ../../../../c3/ik.c3 --target "$c3t" -O3 -o limb >/dev/null)
lib=$(ls "$out"/c3/limb.* | head -1)
fasm=()
case "$target" in
    *x86_64*)
        os=${target%%-*}
        asm/build_fasmg.sh "$os" "$out/fasm.o"
        fasm=(-DKINETEST_FASM "$out/fasm.o") ;;
esac
hdr=$(dirname "$(find "$out/c3/headers" -name limb.h | head -1)")
zig cc -target "$zt" -std=gnu11 -O3 -ffp-contract=off -Wall -Wextra -Wno-unused-function "$@" \
    -DKINETEST_C3 -DKINETEST_ASM -DHARNESS_PLATFORM="\"$target-zig\"" -I"$hdr" \
    -o "$out/harness$exe" tests/harness.c "$asm" ${fasm[@]+"${fasm[@]}"} "$lib" -lm $syslibs
echo "built $out/harness$exe ($(file -b "$out/harness$exe" | cut -d, -f1-2))"
