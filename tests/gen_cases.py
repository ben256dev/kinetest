#!/usr/bin/env python3
"""Generate the IK conformance cases (deterministic).

Each case is a planar two-link limb as float32 values:
    base.x, base.y, end_effector.x, end_effector.y, r (upper), R (lower)

File format (little-endian), read by tests/harness.c, godot/tests/conformance.gd
and tests/check.py:
    b"IKC1", uint32 count, uint32 category_count,
    category_count x 32-byte NUL-padded category names,
    count x { uint32 category, 6 x float32 }

Usage: python3 tests/gen_cases.py [out_path]   (default tests/out/cases.bin)
"""
import math
import random
import struct
import sys
from pathlib import Path

INF = float("inf")
NAN = float("nan")
FLT_MAX = 3.4028234663852886e38


def f32(x):
    """Round a Python float to the nearest float32 (overflow -> inf)."""
    if math.isnan(x) or math.isinf(x):
        return x
    if abs(x) > FLT_MAX:
        # Values within half an ulp of FLT_MAX still round to it.
        if abs(x) < 3.4028235677973366e38:
            return math.copysign(FLT_MAX, x)
        return math.copysign(INF, x)
    return struct.unpack("<f", struct.pack("<f", x))[0]


def bits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def from_bits(b):
    return struct.unpack("<f", struct.pack("<I", b & 0xFFFFFFFF))[0]


def ulp_step(x, k):
    """Move float32 x by k ulps (k may be negative), crossing zero correctly."""
    if math.isnan(x) or math.isinf(x):
        return x
    # Map float32 bits to a monotonic integer line, step, map back.
    b = bits(x)
    i = -(b & 0x7FFFFFFF) if b & 0x80000000 else b
    i += k
    b = (-i | 0x80000000) if i < 0 else i
    return from_bits(b)


CATEGORIES = [
    "random_reachable",      # lengths 0.1..10, target strictly inside the annulus
    "random_any",            # target anywhere out to 1.5x reach: mixes statuses
    "random_scales",         # lengths and bases log-uniform 1e-6..1e6
    "boundary_extension",    # |u| exactly r+R, then +-ulps on target and lengths
    "boundary_fold",         # |u| exactly |r-R|, then +-ulps
    "equal_lengths",         # r == R, including targets very near the base
    "zero_distance",         # end == base, and end within a few ulps of base
    "invalid_lengths",       # zero, -0, negative, tiny negative lengths
    "nonfinite",             # NaN / +-inf in each input
    "overflow_underflow",    # |u|^2 or (r+R)^2 overflow, subnormal geometry
    "axes_quadrants",        # targets on axes and diagonals in every quadrant
    "large_base_offset",     # small limbs far from the origin (cancellation)
    "near_extension",        # |u| = (r+R)(1 - gap), gap 1e-1..1e-7: accuracy near full stretch
]
CAT = {name: i for i, name in enumerate(CATEGORIES)}

# Pythagorean triples give exactly representable directions with exact length.
TRIPLES = [(1, 0, 1), (3, 4, 5), (5, 12, 13), (8, 15, 17), (7, 24, 25), (20, 21, 29)]
# Dyadic splits keep r and R exactly representable.
SPLITS = [0.5, 0.25, 0.75, 0.125, 0.875, 0.375]
SIGNS = [(1, 1), (-1, 1), (1, -1), (-1, -1)]


def directions():
    for a, b, c in TRIPLES:
        for sx, sy in SIGNS:
            yield sx * a, sy * b, c
            if a != b:
                yield sx * b, sy * a, c


def generate():
    rng = random.Random(0x1C0FFEE)
    cases = []

    def add(cat, bx, by, ex, ey, r, R):
        cases.append((CAT[cat], f32(bx), f32(by), f32(ex), f32(ey), f32(r), f32(R)))

    def annulus_point(bx, by, r, R, lo_frac=0.0, hi_frac=1.0):
        lo, hi = abs(r - R), r + R
        d = lo + (hi - lo) * rng.uniform(lo_frac, hi_frac)
        t = rng.uniform(-math.pi, math.pi)
        return bx + d * math.cos(t), by + d * math.sin(t)

    # -- random_reachable: strictly inside (1%..99% of the annulus width)
    for _ in range(60000):
        r, R = rng.uniform(0.1, 10), rng.uniform(0.1, 10)
        bx, by = rng.uniform(-100, 100), rng.uniform(-100, 100)
        ex, ey = annulus_point(bx, by, r, R, 0.01, 0.99)
        add("random_reachable", bx, by, ex, ey, r, R)

    # -- random_any
    for _ in range(60000):
        r, R = rng.uniform(0.1, 10), rng.uniform(0.1, 10)
        bx, by = rng.uniform(-100, 100), rng.uniform(-100, 100)
        d, t = rng.uniform(0, 1.5 * (r + R)), rng.uniform(-math.pi, math.pi)
        add("random_any", bx, by, bx + d * math.cos(t), by + d * math.sin(t), r, R)

    # -- random_scales
    for _ in range(40000):
        scale = 10 ** rng.uniform(-6, 6)
        r, R = scale * 10 ** rng.uniform(-1, 1), scale * 10 ** rng.uniform(-1, 1)
        base_scale = 10 ** rng.uniform(-6, 6)
        bx, by = rng.uniform(-1, 1) * base_scale, rng.uniform(-1, 1) * base_scale
        ex, ey = annulus_point(bx, by, r, R, 0.0, 1.0)
        add("random_scales", bx, by, ex, ey, r, R)

    # -- boundary_extension / boundary_fold: exact boundary, then nudged by ulps
    nudges = [-3, -2, -1, 0, 1, 2, 3]
    for fold in (False, True):
        cat = "boundary_fold" if fold else "boundary_extension"
        for e in range(-20, 21, 2):
            k = 2.0 ** e
            for dx, dy, c in directions():
                for split in SPLITS:
                    if fold:
                        # |r - R| = c*k with r = c*k*(1+split), R = c*k*split
                        r, R = c * k * (1 + split), c * k * split
                        if rng.random() < 0.5:
                            r, R = R, r
                    else:
                        r, R = c * k * split, c * k * (1 - split)
                    bx, by = (0.0, 0.0) if rng.random() < 0.5 else (k * 3, -k * 5)
                    ex, ey = bx + dx * k, by + dy * k
                    which = rng.randrange(4)
                    for n in nudges:
                        vals = [bx, by, ex, ey, r, R]
                        idx = [2, 3, 4, 5][which]
                        vals[idx] = ulp_step(f32(vals[idx]), n)
                        add(cat, *vals)

    # -- equal_lengths: r == R, targets from very near the base out to reach
    for _ in range(10000):
        r = 10 ** rng.uniform(-3, 3)
        bx, by = rng.uniform(-50, 50), rng.uniform(-50, 50)
        d = 2 * r * 10 ** rng.uniform(-7, 0)
        t = rng.uniform(-math.pi, math.pi)
        add("equal_lengths", bx, by, bx + d * math.cos(t), by + d * math.sin(t), r, r)

    # -- zero_distance: identical points, and points a few ulps apart
    bases = [(0.0, 0.0), (1.0, 1.0), (-3.5, 2.25), (1e6, -1e6), (1e-30, 1e-30),
             (1e-40, 0.0), (FLT_MAX / 2, 0.0)]
    for bx, by in bases:
        for r, R in [(1, 1), (5, 4), (1e-3, 2e-3), (1e6, 1e6)]:
            add("zero_distance", bx, by, bx, by, r, R)
            for kx in (-2, -1, 1, 2):
                for ky in (-1, 0, 1):
                    add("zero_distance", bx, by, ulp_step(f32(bx), kx), ulp_step(f32(by), ky), r, R)

    # -- invalid_lengths
    bad = [0.0, -0.0, -1.0, -1e-30, -1e-45, -1e30]
    good = [1.0, 5.0, 1e-3]
    for b in bad:
        for g in good:
            for ex, ey in [(1.5, 0.0), (3.0, 4.0), (0.0, 0.0), (100.0, 0.0)]:
                add("invalid_lengths", 0, 0, ex, ey, b, g)
                add("invalid_lengths", 0, 0, ex, ey, g, b)
        add("invalid_lengths", 0, 0, 1, 1, b, b)
    # R == 0 exactly reachable geometry: target exactly at distance r
    for r in [1.0, 5.0, 0.5]:
        for dx, dy, c in directions():
            add("invalid_lengths", 0, 0, dx * r / c if c else 0, dy * r / c if c else 0, r, 0.0)

    # -- nonfinite: NaN / +-inf in each slot of an otherwise reachable limb
    template = [0.0, 0.0, 3.0, 4.0, 5.0, 4.0]
    for slot in range(6):
        for v in (NAN, INF, -INF):
            vals = list(template)
            vals[slot] = v
            add("nonfinite", *vals)
    for v in (NAN, INF, -INF):
        add("nonfinite", v, v, v, v, v, v)
        add("nonfinite", 0, 0, v, v, 5, 4)

    # -- overflow_underflow
    for e in [18, 19, 19.5, 20, 25, 30, 37, 38]:
        s = 10.0 ** e
        for dx, dy, c in directions():
            for split in (0.5, 0.25):
                add("overflow_underflow", 0, 0, dx * s / c, dy * s / c, s * split * 1.5, s * (1 - split) * 1.5)
                add("overflow_underflow", 0, 0, dx * s / c, dy * s / c, s * 0.5, s * 0.25)
    for e in [-19, -20, -22, -25, -30, -38, -40, -44]:
        s = 10.0 ** e
        for dx, dy, c in directions():
            add("overflow_underflow", 0, 0, dx * s / c, dy * s / c, s * 0.75, s * 0.5)
            add("overflow_underflow", 0, 0, dx * s / c, dy * s / c, 1.0, 1.0)
    add("overflow_underflow", 0, 0, 1, 0, FLT_MAX, FLT_MAX)
    add("overflow_underflow", -FLT_MAX, 0, FLT_MAX, 0, FLT_MAX, FLT_MAX)

    # -- axes_quadrants
    for r, R in [(1, 1), (2, 1), (1, 2), (100, 70), (0.5, 0.25)]:
        for d_frac in (0.05, 0.5, 0.95, 1.0):
            d = abs(r - R) + (r + R - abs(r - R)) * d_frac
            for i in range(16):
                t = i * math.pi / 8
                add("axes_quadrants", 0, 0, d * math.cos(t), d * math.sin(t), r, R)
                add("axes_quadrants", 10, -10, 10 + d * math.cos(t), -10 + d * math.sin(t), r, R)

    # -- large_base_offset
    for _ in range(20000):
        r, R = rng.uniform(0.1, 10), rng.uniform(0.1, 10)
        off = 10 ** rng.uniform(3, 7)
        t = rng.uniform(-math.pi, math.pi)
        bx, by = off * math.cos(t), off * math.sin(t)
        ex, ey = annulus_point(bx, by, r, R, 0.0, 1.0)
        add("large_base_offset", bx, by, ex, ey, r, R)

    # -- near_extension: own RNG, so adding it leaves every case above unchanged
    rng2 = random.Random(0x57E7C4)
    for gap in (1e-1, 1e-3, 1e-5, 1e-6, 1e-7):
        for k in range(4000):
            r, R = rng2.uniform(0.1, 10), rng2.uniform(0.1, 10)
            # Half at the origin (clean gaps), half with a base offset.
            bx, by = (0.0, 0.0) if k % 2 == 0 else (rng2.uniform(-10, 10), rng2.uniform(-10, 10))
            d, t = (r + R) * (1 - gap), rng2.uniform(-math.pi, math.pi)
            add("near_extension", bx, by, bx + d * math.cos(t), by + d * math.sin(t), r, R)

    return cases


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).parent / "out" / "cases.bin")
    out.parent.mkdir(parents=True, exist_ok=True)
    cases = generate()
    with open(out, "wb") as f:
        f.write(b"IKC1" + struct.pack("<II", len(cases), len(CATEGORIES)))
        for name in CATEGORIES:
            f.write(name.encode().ljust(32, b"\0"))
        record = struct.Struct("<I6f")
        for c in cases:
            f.write(record.pack(*c))
    counts = {}
    for c in cases:
        counts[CATEGORIES[c[0]]] = counts.get(CATEGORIES[c[0]], 0) + 1
    print(f"wrote {len(cases)} cases to {out}")
    for name in CATEGORIES:
        print(f"  {name:20} {counts.get(name, 0)}")


if __name__ == "__main__":
    main()
