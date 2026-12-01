#!/usr/bin/env bash
# Run the conformance suite on emulated platforms from a Linux x86-64 machine:
#   linux-aarch64  static musl build under qemu-user (qemu-user-static)
#   windows-x86_64 mingw build under wine, plus Godot for Windows if GODOT_WIN
#                  points at Godot_v*_win64_console.exe
# (defaults to ~/.local/opt/godot-4.7.2-win64/ if present), then checks
# everything together with the host results from tests/run.sh.
# Needs: zig, c3c, wine, qemu-user-static.
set -euo pipefail
cd "$(dirname "$0")/.."
for tool in zig c3c fasmg wine; do
    command -v "$tool" >/dev/null || { echo "error: $tool not found on PATH" >&2; exit 1; }
done
default_godot_win="$HOME/.local/opt/godot-4.7.2-win64/Godot_v4.7.2-stable_win64_console.exe"
if [[ -z "${GODOT_WIN:-}" && -f "$default_godot_win" ]]; then GODOT_WIN=$default_godot_win; fi
if [[ -n "${GODOT_WIN:-}" && ! -f "$GODOT_WIN" ]]; then
    echo "error: GODOT_WIN=$GODOT_WIN does not exist" >&2; exit 1
fi
out=tests/out
export WINEDEBUG=-all
winpath() { echo "Z:${1//\//\\}"; }
[[ -f "$out/results-host.bin" ]] || tests/run.sh --quiet >/dev/null

tests/cross_build.sh linux-aarch64-musl
"$out/linux-aarch64-musl/harness" "$out/cases.bin" "$out/results-linux-aarch64-musl.bin"
tests/cross_build.sh windows-x86_64
wine "$out/windows-x86_64/harness.exe" "$(winpath "$PWD/$out/cases.bin")" \
    "$(winpath "$PWD/$out/results-windows-x86_64.bin")"
results=("$out/results-host.bin")
[[ -f "$out/results-godot.bin" ]] && results+=("$out/results-godot.bin")
results+=("$out/results-linux-aarch64-musl.bin" "$out/results-windows-x86_64.bin")

if [[ -n "${GODOT_WIN:-}" ]]; then
    TARGET=windows-x86_64 godot/native/build.sh
    wine "$GODOT_WIN" --headless --path "$(winpath "$PWD/godot")" --editor --quit >/dev/null 2>&1 || true
    wine "$GODOT_WIN" --headless --path "$(winpath "$PWD/godot")" --script res://tests/conformance.gd -- \
        "$(winpath "$PWD/$out/cases.bin")" "$(winpath "$PWD/$out/results-windows-godot.bin")"
    results+=("$out/results-windows-godot.bin")
fi
python3 tests/check.py "$out/cases.bin" "${results[@]}" "$@"
