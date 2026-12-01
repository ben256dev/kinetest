# Godot IK workspace

The scene runs both two-link IK solvers in GDScript and optimized native C.
Only the selected backend/solver result drives the limb. Native C is the default;
use the limb inspector's `Use Native Result` and `Solver` properties to choose.
Move the mouse within reach to compare the full algorithms. Outside reach,
both solvers return early; the UI identifies that condition. Both solvers
follow the same reachability rules as the rest of the repository.

## Build and run (Linux x86_64)

Requires Godot 4.7, a C compiler, Python 3, and Bash. From the repository root:

```bash
godot/native/build.sh
godot4 --editor --path godot
```

Restart an already-open Godot editor after building the extension, then press F5.
After native source changes, rebuild and restart Godot. The build uses `-O3` for
both debug/editor and release, without fast-math or LTO. Set `GODOT` or `CC` to
choose other executable paths. Generated Godot headers, ABI sizes, and binaries
are ignored by Git; rebuild on a fresh checkout.

The build defaults to the host platform. `TARGET` cross-compiles with
[zig](https://ziglang.org) for `linux-x86_64`, `linux-aarch64`, `windows-x86_64`,
`windows-aarch64`, `macos-x86_64` and `macos-aarch64`, and the extension manifest
lists all of them:

```bash
TARGET=windows-x86_64 godot/native/build.sh
```

The extension uses Godot's direct C GDExtension API: no engine rebuild or C++
bindings are needed. The engine header and opaque value sizes are generated
from the installed Godot executable. See the
[official C example](https://docs.godotengine.org/en/4.6/tutorials/scripting/gdextension/gdextension_c_example.html).

## Using the native solver from game code

`NativeIK` has two methods for game code, besides the scene's `benchmark()`:

```gdscript
var ik := NativeIK.new()
# target is relative to the limb base; method 0 = circles, 1 = cosines
var result: Vector3 = ik.solve(target, upper, lower, orientation, method)  # (x, y, status)
var many: PackedVector3Array = ik.solve_batch(targets, upper, lower, orientation, method)
```

Measured from GDScript on an i7-1260P (`native/bench_native_api.gd`, which also checks
that every path returns the same results):

| per solve | GDScript | `solve()`, typed | `solve()`, untyped | `solve_batch()` |
| --------- | -------: | ---------------: | -----------------: | --------------: |
| circles   |   300 ns |            30 ns |              86 ns |          5.3 ns |
| cosines   |   375 ns |            55 ns |             110 ns |           25 ns |

Most of a single native call is the GDScript-to-C bridge; the solve itself is ~5 ns,
so batching many limbs into one call is where the extension pays off most. Declare the
variable as `NativeIK` (typed) so GDScript uses the fast pointer call path.

The GDScript solvers were also tuned without changing their behavior: one `_solve()`
function checks reachability inline instead of calling a helper (GDScript calls are
expensive), squares use `x * x` instead of `x ** 2` (which goes through `pow()`), and
circles uses the one-divide formula. That took circles from ~425 to ~300 ns and cosines
from ~460 to ~350 ns.

All solvers follow the reachability rules in the [root README](../README.md#reachability-rules).

## What the measurements mean

- GDScript: 100 calls per solver per frame, timed using `Time.get_ticks_usec()`.
  Values are microseconds per call and include script loop/indexing overhead.
- Native C: 4,096 calls per solver per frame, timed inside the extension using
  `clock_gettime(CLOCK_MONOTONIC)`. Values are nanoseconds per call and include
  the C loop, function call, reachability checks, and solver math. Marshaling,
  warmup, and result construction are outside this timer.
- Both solver orders alternate each frame. C performs 16 warmup calls per solver.
  Solvers are compiled separately from the benchmark loop without LTO so the
  compiler cannot hoist or eliminate repeated calls. Both consume identical
  targets/lengths/orientations; the C implementation uses `float`/`sqrtf`/trig-f
  like the original C project, while GDScript scalar math uses its native floats.
  This measures the actual implementations, not an isolated language overhead.
- `Full C batch + bridge` is the complete Godot-to-C round trip for **both batches**,
  including warmup and result creation. It is not the latency of one solve.
- The speedup compares the rolling mean per-call timings, not whole-frame speed.
  The app deliberately runs all four implementations to compare them.
- Two graphs retain the latest 240 frames in circular buffers, each with its own
  scale (GDScript microseconds, native nanoseconds). Cyan is circles, orange is
  cosines. Histories can mix reachable and unreachable inputs as the mouse moves.
- `Pose difference` compares the selected solver's native and script midjoints
  on reachable targets. Small float-rounding differences are expected.

## Verification and repeatable comparison

```bash
godot4 --headless --path godot --editor --quit
godot4 --headless --path godot --script res://native/test_native.gd
```

The test checks both C binding paths, 500 reachable targets and both orientations,
link lengths, boundary/invalid inputs, selected backend results, and buffer
wraparound. It prints a comparison from the actual scene using a fixed reachable
target `(80, 60)` and link lengths `100/100`. To also render and capture the UI:

```bash
godot4 --path godot --script res://native/test_native.gd -- --capture
```

The screenshot is written to `/tmp/kinetest-native.png`.

## Conformance

`tests/conformance.gd` runs the GDScript solvers and `NativeIK.solve()` over the
repository's conformance cases (see the root README); `tests/run.sh` drives it.

## Files

- `native/solvers.c`: pure C solver math.
- `native/bench_native_api.gd`: checks and times `solve()` / `solve_batch()` from GDScript.
- `tests/conformance.gd`: conformance-suite runner for GDScript and `NativeIK`.
- `native/extension.c`: Godot registration/bindings and native batch timing.
- `scripts/limb.gd`: script solvers, backend selection, and limb drawing.
- `scripts/performance_ui.gd`: live stats and circular-buffer graphs.
- `scenes/main.tscn`: workspace and CanvasLayer UI.

The original standalone C benchmark remains in the repository root.

## Comparing optimization and export modes

`OPT_LEVEL=0 godot/native/build.sh` builds an unoptimized native extension;
`godot/native/build.sh` restores the default `-O3` build. Restart Godot after either.

For an isolated comparison without changing the main project's library, place
matching Godot Linux export templates (`linux_debug.x86_64` and
`linux_release.x86_64`) in a folder and run:

```bash
python3 godot/native/compare_builds.py --templates /path/to/templates
```

This tests `-O0` and `-O3` in the editor executable and actual debug/release exports.
It runs each configuration seven times in shuffled order, checks build-mode flags,
and reports medians from the identical fixed-target workload. Generated exports
and raw results stay in `godot/builds/optimization-study/`; the readable results
are saved to `native/optimization_results.md`.
