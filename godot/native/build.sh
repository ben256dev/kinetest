#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
# TARGET: linux-x86_64 linux-aarch64 windows-x86_64 windows-aarch64 macos-x86_64 macos-aarch64.
# Defaults to the host. Cross builds use zig (CC is ignored for them).
host="$(uname -s)-$(uname -m)"
case "$host" in
    Linux-x86_64) host=linux-x86_64 ;; Linux-aarch64) host=linux-aarch64 ;;
    Darwin-x86_64) host=macos-x86_64 ;; Darwin-arm64) host=macos-aarch64 ;;
    MINGW*-x86_64|MSYS*-x86_64|CYGWIN*-x86_64) host=windows-x86_64 ;;
    MINGW*-aarch64|MSYS*-aarch64|MINGW*-arm64|MSYS*-arm64) host=windows-aarch64 ;;
esac
target="${TARGET:-$host}"
cc=("${CC:-cc}")
pic=(-fPIC) libm=(-lm)
case "$target" in
    linux-x86_64)   lib=libkinetest.linux.x86_64.so ;;
    linux-aarch64)  lib=libkinetest.linux.arm64.so ;;
    macos-x86_64)   lib=libkinetest.macos.x86_64.dylib ;;
    macos-aarch64)  lib=libkinetest.macos.arm64.dylib ;;
    windows-x86_64) lib=kinetest.windows.x86_64.dll pic=() libm=() ;;
    windows-aarch64) lib=kinetest.windows.arm64.dll pic=() libm=() ;;
    *) echo "unknown TARGET $target" >&2; exit 1 ;;
esac
if [[ "$target" != "$host" ]]; then
    case "$target" in
        linux-x86_64) zt=x86_64-linux-gnu ;; linux-aarch64) zt=aarch64-linux-gnu ;;
        macos-x86_64) zt=x86_64-macos ;; macos-aarch64) zt=aarch64-macos ;;
        windows-x86_64) zt=x86_64-windows-gnu ;; windows-aarch64) zt=aarch64-windows-gnu ;;
    esac
    cc=(zig cc -target "$zt")
fi
optimization="${OPT_LEVEL:-3}"
case "$optimization" in
    0|1|2|3|g|s) ;;
    *) echo 'OPT_LEVEL must be 0, 1, 2, 3, g, or s.' >&2; exit 1 ;;
esac
mkdir -p generated bin
(cd generated && "${GODOT:-godot4}" --headless --dump-gdextension-interface --dump-extension-api)
"${PYTHON:-python3}" - <<'PY'
import json
from pathlib import Path
api = json.loads(Path('generated/extension_api.json').read_text())
sizes = next(x['sizes'] for x in api['builtin_class_sizes'] if x['build_configuration'] == 'float_64')
sizes = {x['name']: x['size'] for x in sizes}
def method_hash(cls, name):
    builtin = next(b for b in api['builtin_classes'] if b['name'] == cls)
    return next(m['hash'] for m in builtin['methods'] if m['name'] == name)
Path('generated/abi_sizes.h').write_text(
    f'#define IK_VARIANT_SIZE {sizes["Variant"]}\n'
    f'#define IK_STRING_SIZE {sizes["String"]}\n'
    f'#define IK_STRING_NAME_SIZE {sizes["StringName"]}\n'
    f'#define IK_PACKED_ARRAY_SIZE {max(sizes["PackedVector2Array"], sizes["PackedVector3Array"])}\n'
    f'#define IK_HASH_PACKED_VECTOR2_ARRAY_SIZE {method_hash("PackedVector2Array", "size")}\n'
    f'#define IK_HASH_PACKED_VECTOR3_ARRAY_RESIZE {method_hash("PackedVector3Array", "resize")}\n'
    f'#define IK_VECTOR2_SIZE {sizes["Vector2"]}\n'
    f'#define IK_VECTOR3_SIZE {sizes["Vector3"]}\n')
PY
# Separate translation units and no LTO prevent hoisting repeated solver calls.
# -ffp-contract=off: compilers may otherwise fuse a*b+c into FMA on arm64 (and
# with -march flags on x86), which changes rounding between platforms.
flags=(-std=c11 "-O$optimization" -ffp-contract=off -g -Wall -Wextra -Werror "${pic[@]}" -fvisibility=hidden -fno-lto)
"${cc[@]}" "${flags[@]}" -c solvers.c -o "generated/solvers-$target.o"
"${cc[@]}" "${flags[@]}" -Igenerated -c extension.c -o "generated/extension-$target.o"
"${cc[@]}" -shared -fno-lto "generated/solvers-$target.o" "generated/extension-$target.o" "${libm[@]}" -o "generated/$lib"
# Replace atomically so an already-running editor can keep its loaded library.
mv "generated/$lib" "bin/$lib"
printf 'Built %s/bin/%s (-O%s)\n' "$PWD" "$lib" "$optimization"
