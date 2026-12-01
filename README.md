# Law of Cosines vs Intersection of Circles

![Godot Benchmark and Comparison of Law of Cosines and Intersection of Circles](https://shthub.org/u/benjamin/kinetest_godot.png?raw)

This is a comparison of two inverse kinematic methods for the solving of planar two-segment chains. The first utilizes the law of cosines. The second solves for the intersection of two circles where each radii corresponds to a limb segment length.

First, I built the "kinetest" C cli program to test the performance of each method. For a given limb configuration, solving for the midjoint with the law of cosines took roughly 75 nanoseconds while the intersection of circles took roughly 15 nanoseconds.

Next, I rewrote the test within the Godot game engine and rewrote the methods in GDScript. GDScript introduced significant overhead, with both of the solvers taking 1000+ nanoseconds to solve. While the intersection of circles remained significantly faster, the difference in performance became proportionally smaller due to the additional overhead. 

To attempt to lessen this overhead, I tasked OpenAI's Codex with making my C code callable from Godot via a C GDExtension. With this extension, solving in Godot became comparable to the pure C implementation, with the extension taking about 1.33x the time to solve than my original C code. Below is a comparison of the time to solve a given chain using the law of cosines and the intersection of circles with and without a GDExtension written in C. For these results, a release build and maximal compiler optimizations for were utilized.

### Median time to solve IK chain (nanoseconds)

| circles GDScript | cosines GDScript | circles C extension | cosines C extension |
| ---------------- | ---------------- | ------------------- | ------------------- |
| 1,632            | 1,727            | 21                  | 101                 |


## Building C Test

```bash
cc -o kinetest ik_speed_test.c -lm -O3 -ffp-contract=off -Wall -Wextra
```

`-ffp-contract=off` stops the compiler from fusing `a*b + c` into a single FMA
instruction. It changes nothing on x86-64 without `-march` flags, but GCC and clang do it
by default on arm64, which makes C results round differently from every other platform.

### With the C3 solvers

[`c3/ik.c3`](c3/ik.c3) is a C3 port of the same two solvers. Build it as a static
library with [c3c](https://c3-lang.org), then link it in with `KINETEST_C3` to add
`c3 cosines` and `c3 circles` rows to the output (headers path shown for Linux x86_64):

```bash
(cd c3 && c3c static-lib ik.c3 -O3 -o limb)
cc -o kinetest ik_speed_test.c -DKINETEST_C3 -Ic3/headers/linux-x64 c3/limb.a -lm -O3 -ffp-contract=off -Wall -Wextra
```

### With the hand-written assembly solvers

[`asm/ik_x86_64.S`](asm/ik_x86_64.S) and [`asm/ik_aarch64.S`](asm/ik_aarch64.S) have
hand-written circle-intersection solvers that use the C3 `Limb` struct, so C and C3 can
both call them. They build for Linux, Windows (Microsoft x64 ABI, with SEH unwind info)
and macOS from the same files. Like the C and C3 circles solvers, they never compute
`d = sqrt(n)`. Scaling `u` by `a = x/d` and `h = y/d` instead of normalizing it leaves
one divide and one square root:
`a = ((r − R)(r + R) + n) / 2n`, `h = sqrt(r²/n − a²)`, `midjoint = base + a·u + h·perp(u)`.
(`(r − R)(r + R)` rather than `r² − R²` keeps a small `n` from being rounded away when
the lengths are close.)

- `asm circles`: SSE2 on x86-64, plain `fmul`/`fadd` on arm64
- `asm circles fast` (x86-64 only): `rcpss`/`rsqrtss` + one Newton step instead of divide/sqrt
- `asm circles fma`: AVX2 + FMA3 on x86-64 (only run if the CPU supports it); FMA is
  baseline on arm64

Building this needs the C3 library from above (use `asm/ik_aarch64.S` on arm64):

```bash
cc -o kinetest ik_speed_test.c asm/ik_x86_64.S -DKINETEST_C3 -DKINETEST_ASM -Ic3/headers/linux-x64 c3/limb.a -lm -O3 -ffp-contract=off -Wall -Wextra
```

To call the asm from C3 and check its accuracy against a double-precision reference
(x86-64):

```bash
cc -c asm/ik_x86_64.S -o asm/ik_x86_64.o
c3c compile c3/ik.c3 c3/asm_check.c3 asm/ik_x86_64.o -O3 -o asm_check && ./asm_check
```

### fasmg version

[`asm/ik_x86_64_fasmg.asm`](asm/ik_x86_64_fasmg.asm) is the same three x86-64 solvers
written for [flat assembler g](https://flatassembler.net) (fasmg), exported as
`fasm_planar_two_link_solve_circles` (and `_fast`, `_fma`) so they link next to the GAS
versions. fasmg runs on Linux, Windows and macOS, and one source writes all three object
formats, selected with `PLATFORM`:

```bash
asm/build_fasmg.sh linux asm/fasm.o      # ELF64; also: windows (MS64 COFF), macos (Mach-O 64)
cc -o kinetest ik_speed_test.c asm/ik_x86_64.S asm/fasm.o -DKINETEST_C3 -DKINETEST_ASM -DKINETEST_FASM \
   -Ic3/headers/linux-x64 c3/limb.a -lm -O3 -ffp-contract=off -Wall -Wextra
```

- It assembles to the **same instruction stream** as the GAS file (224 instructions on
  Linux, 290 with the Windows prologues), and the conformance suite gets bit-identical
  results from both, on every variant and both midjoints.
- On Windows, the `.pdata`/`.xdata` unwind data are written out by hand (fasmg has no
  `.seh_*` directives) and come out **byte-identical** to what clang generates from the
  GAS version's directives.
- On macOS the constants live in `__text`: fasmg's Mach-O package writes RIP-relative
  references to another section as section-relative `X86_64_RELOC_SIGNED_4` relocations,
  which zig's linker rejects. Within one section they resolve at assembly time, so the
  object needs no relocations at all.

`tests/run.sh`, `tests/cross_build.sh` and CI include the fasmg solvers whenever `fasmg` is
on the PATH (`build_fasmg.sh` finds its `examples/x86/include` next to the executable, or
set `FASMG_INCLUDE`).

Circles timings on an i7-1260P P-core (`taskset -c 0`, 40M iterations, GCC 14 `-O3`):

| circles (C) | c3 circles | asm circles | asm circles fast | asm circles fma |
| ----------- | ---------- | ----------- | ---------------- | --------------- |
| 4.2 ns      | 3.3 ns     | 3.3 ns      | 4.6 ns           | 2.8 ns          |

Requesting both midjoints (the `... both` rows of `kinetest`), measured together in one
run on a warmer laptop (so ~10% above the table above):

| solver | one midjoint | both | extra |
| ------ | -----------: | ---: | ----: |
| cosines (C) | 26.9 ns | 30.8 ns | +3.9 ns |
| circles (C) | 4.8 ns | 6.4 ns | +1.6 ns |
| c3 cosines | 26.0 ns | 29.3 ns | +3.3 ns |
| c3 circles | 3.5 ns | 4.2 ns | +0.7 ns |
| asm circles | 3.5 ns | 3.8 ns | +0.3 ns |
| asm circles fast | 4.9 ns | 5.3 ns | +0.4 ns |
| asm circles fma | 3.1 ns | 3.2 ns | +0.2 ns |

With the rewrite, C3 matches the SSE2 asm. GCC's C stays slower because of its codegen, not
the math: built with clang, the same C runs at about 2.9 ns. The NaN/inf checks required by
the reachability rules below cost about 0.2 ns in C3 and the asm, and nothing measurable in
GCC's C.

`asm circles fast` loses because this benchmark measures throughput, and `divss`/`sqrtss`
issue every few cycles on modern CPUs. The approximation plus Newton steps just add
instructions. It is also less accurate when the limb is fully stretched. And its results
depend on the CPU: `rcpss`/`rsqrtss` are approximations whose exact bits each vendor chooses,
so it is the one solver whose poses differ between Intel and AMD (in ~35,000 of the
conformance cases, all well within tolerance).

## API

A limb is any two-segment chain in 2D: hip → knee → ankle, or shoulder → elbow → wrist.
You give the solver the base, the end-effector target and the two lengths; it returns the
reachability and the middle joint. A reachable target has two middle-joint solutions,
mirror images across the base → target line, and you choose which ones you want:

```c
typedef struct { vec2 base, end_effector; float r, R; } planar_two_link_limb; /* input only */

int planar_two_link_solve_circles(const planar_two_link_limb *limb,
                                  vec2 *midjoint_pos,   /* NULL to skip */
                                  vec2 *midjoint_neg);  /* NULL to skip */
```

- `midjoint_pos` is rotated counterclockwise from the base → target line in y-up
  coordinates (it appears clockwise in y-down screen coordinates, such as Godot 2D);
  `midjoint_neg` is its mirror. In Godot's terms they are `orientation = +1` and `-1`.
- The return value is the reachability (below). The outputs are written only when it is
  `0`; otherwise they are left untouched.
- `planar_two_link_solve_cosines`, the C3 solvers (`Limb`, `Vec2`, returning
  `Reachability`) and the asm solvers have the same signature and struct layout.
- The second solution is cheap with circles, since it reuses all the shared work, and
  costs one more `cos`/`sin` pair with cosines (see the benchmark below).

The conformance suite checks both solutions, and that every solver returns the same status
and the same bits whichever outputs are requested.

## Reachability rules

Every implementation (C, C3, asm, Godot's native C and GDScript) returns the same status,
checked in this order:

| status | name | when |
| ------ | ---- | ---- |
| 1 | invalid | a length is not a positive finite number (zero, negative, NaN, inf), or `\|u\|²` is not finite in float32 (NaN/inf coordinates, overflow) |
| 2 | zero distance | `\|u\|² == 0` |
| 3 | too far | `\|u\|² > (r + R)²` |
| 4 | too close | `\|u\|² < (r − R)²` |
| 0 | reachable | otherwise |

Inputs whose squares overflow or underflow float32 (lengths above ~1e19, or a limb ~1e19×
longer than the base-to-target distance) are outside the specified range.

## Conformance suite

[`tests/`](tests) runs ~278,000 limbs through every implementation and checks them
against **exact** geometry: the ground truth is computed from the exact rational value of
each float32 input, not with more floating point. The cases cover random limbs at
every scale, exact reach boundaries nudged by single ulps, equal lengths, zero and
near-zero distances, invalid and non-finite inputs, float32 overflow/underflow, axis and
quadrant directions, and limbs far from the origin.

```bash
tests/run.sh          # host: C, C3, asm, Godot C, GDScript and NativeIK (needs c3c, godot4)
```

The report has three parts: **A** correctness (status vs exact geometry; a status may only
differ inside a provable rounding band around a threshold; pose error vs a tolerance
derived from float32 rounding), **B** agreement (with the original `c circles`, and bit
for bit across platforms and compilers), and **C** behavior on inputs outside the
specified range. It exits non-zero if part A fails.

`tests/emulate.sh` (after `tests/run.sh`) runs the suite on arm64 Linux under qemu-user
and on Windows under wine, with Godot for Windows too if `GODOT_WIN` points at its console
executable. Results, emulated and on CI's real hardware (Linux, Windows and macOS, each on x86-64 and
arm64; gcc, clang and zig builds; Godot on all six):

- every implementation returns the same status as the original C on every case, everywhere;
- the circles solvers, GDScript and the native extension give bit-identical poses everywhere,
  except `asm circles fast` on AMD vs Intel (see above) and NaN sign bits in the
  unspecified input range;
- cosines differs only in the last bits (at most 0.062 of the tolerance), from each
  platform's `acosf`/`atan2f`/`cosf`/`sinf`.

`tests/cross_build.sh <target>` cross-compiles the harness with zig for `linux-x86_64`,
`linux-aarch64`, `windows-x86_64`, `windows-aarch64`, `macos-x86_64` and `macos-aarch64`.
[`.github/workflows/conformance.yml`](.github/workflows/conformance.yml) runs the suite on
real Linux, Windows and macOS runners (x86-64 and arm64), each with the zig build, the
platform's own compiler, and Godot, and checks all results together.

## Kinetest Usage

Use the json flag to take advantage of the table.py script to format the output:

```bash
./kinetest --json 40000000 0 1 3 2 5 4 | python3 table.py
```

Every solver gets two rows: requesting one midjoint, and `... both` requesting both
solutions (`neg_x`/`neg_y` show the second one).

## Godot

The Godot 4.7 workspace compares GDScript and native C solvers with live timing
graphs. See [`godot/`](godot/README.md) for details. On Linux x86_64:

```bash
godot/native/build.sh
godot4 --editor --path godot
```

Restart an already-open editor after building the native extension.

