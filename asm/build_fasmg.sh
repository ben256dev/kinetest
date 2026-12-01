#!/usr/bin/env bash
# Assemble asm/ik_x86_64_fasmg.asm with flat assembler g (fasmg) for one OS.
#   asm/build_fasmg.sh <linux|windows|macos> <out.o>
# fasmg itself runs on Linux, Windows and macOS, and writes any of the three
# object formats from any of them.
#   FASMG          fasmg executable (default: fasmg on PATH)
#   FASMG_INCLUDE  its examples/x86/include directory (default: found next to
#                  the real executable, as in the official package)
set -euo pipefail
cd "$(dirname "$0")"
os=${1:?usage: asm/build_fasmg.sh <linux|windows|macos> <out.o>}
out=${2:?usage: asm/build_fasmg.sh <linux|windows|macos> <out.o>}
case "$os" in
    linux) platform=1 ;; windows) platform=2 ;; macos) platform=3 ;;
    *) echo "unknown OS $os (linux, windows or macos)" >&2; exit 2 ;;
esac
fasmg=${FASMG:-$(command -v fasmg || true)}
[[ -n "$fasmg" ]] || { echo "error: fasmg not found (set FASMG or put it on PATH)" >&2; exit 1; }
include=${FASMG_INCLUDE:-$(dirname "$(readlink -f "$fasmg")")/examples/x86/include}
[[ -f "$include/format/format.inc" ]] || { echo "error: fasmg includes not found at $include (set FASMG_INCLUDE)" >&2; exit 1; }
[[ "$out" = /* ]] || out="$OLDPWD/$out"
INCLUDE="$include" "$fasmg" -n -i "PLATFORM = $platform" ik_x86_64_fasmg.asm "$out"
