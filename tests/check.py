#!/usr/bin/env python3
"""Check IK conformance results against exact geometry and against each other.

    python3 tests/check.py tests/out/cases.bin RESULTS.bin [RESULTS.bin ...]

The first results file is the baseline for cross-platform comparison; the
first implementation named "c circles" (the original C) is the baseline for
cross-implementation agreement.

Ground truth comes from the exact rational values of the float32 inputs
(fractions.Fraction), so it is not another floating-point approximation.

Exit status is 1 if any implementation has a hard failure in section A
(wrong status outside the rounding band, NaN or inaccurate midjoint).
"""
import argparse
import math
import struct
import sys
from collections import Counter, defaultdict
from fractions import Fraction

EPS = 2.0 ** -23
FLT_MAX = 3.4028234663852886e38
FLT_MIN = 2.0 ** -126
STATUS = ["reachable", "invalid", "zero dist", "too far", "too close"]
REACHABLE, INVALID, ZERO, TOO_FAR, TOO_CLOSE = range(5)


def status_name(s):
    return STATUS[s] if 0 <= s < len(STATUS) else f"status {s}"


# ---------------------------------------------------------------- loading
def load_cases(path):
    with open(path, "rb") as f:
        data = f.read()
    assert data[:4] == b"IKC1", f"{path}: not a case file"
    count, ncat = struct.unpack_from("<II", data, 4)
    off = 12
    cats = [data[off + 32 * i: off + 32 * (i + 1)].rstrip(b"\0").decode() for i in range(ncat)]
    off += 32 * ncat
    rec = struct.Struct("<I6f")
    cases = [rec.unpack_from(data, off + 28 * i) for i in range(count)]
    return cats, cases


def load_results(path, count):
    with open(path, "rb") as f:
        data = f.read()
    assert data[:4] == b"IKR1", f"{path}: not a results file"
    n, nimpl = struct.unpack_from("<II", data, 4)
    assert n == count, f"{path}: {n} cases, expected {count}"
    off = 12
    impls = []
    for _ in range(nimpl):
        name = data[off:off + 32].rstrip(b"\0").decode()
        frame, orient = struct.unpack_from("<Bb", data, off + 32)
        impls.append({"name": name, "frame": frame, "orientation": orient})
        off += 34
    platform = data[off:off + 32].rstrip(b"\0").decode()
    off += 32
    # Zero-copy views: status, x, y interleaved as int32/float32/float32.
    view = memoryview(data)
    for impl in impls:
        block = view[off:off + 12 * count]
        ints, floats, words = block.cast("i"), block.cast("f"), block.cast("I")
        impl["status"], impl["x"], impl["y"] = ints[0::3], floats[1::3], floats[2::3]
        impl["xbits"], impl["ybits"] = words[1::3], words[2::3]
        off += 12 * count
    return platform, impls


# ---------------------------------------------------------------- reference
def classify(case):
    """Return (situation, reference). situation 'regular' cases get pass/fail
    checks; everything else goes in the behavior table."""
    _, bx, by, ex, ey, r, R = case
    # The reachability spec, in order:
    #   1 INVALID     a length is not a positive finite number (incl. R == 0)
    #   1 INVALID     |u|^2 is not finite in float32 (NaN/inf coordinates,
    #                 or u or |u|^2 overflowing)
    #   2 ZERO        |u|^2 == 0
    #   3 TOO_FAR / 4 TOO_CLOSE / 0 REACHABLE
    invalid = {"status": INVALID}
    if not (0 < r <= FLT_MAX) or not (0 < R <= FLT_MAX):
        return "regular", invalid
    if any(math.isnan(v) or math.isinf(v) for v in (bx, by, ex, ey)):
        return "regular", invalid
    # Every implementation computes u = end - base in float32 first; that
    # rounding is part of the input, so the reference uses the same u.
    # (Double arithmetic then one rounding to float32 is correctly rounded.)
    ux32, uy32 = _f32(ex - bx), _f32(ey - by)
    n32 = _f32(_f32(ux32 * ux32) + _f32(uy32 * uy32))
    if math.isinf(ux32) or math.isinf(uy32) or math.isinf(n32):
        return "regular", invalid

    B = (Fraction(bx), Fraction(by))
    U = (Fraction(ux32), Fraction(uy32))
    fr, fR = Fraction(r), Fraction(R)
    n = U[0] * U[0] + U[1] * U[1]
    if n == 0:
        return "regular", {"status": ZERO}
    # Outside these ranges float32 intermediates overflow or lose all
    # precision in every solver; results there are unspecified.
    if (fr + fR) ** 2 > FLT_MAX / 4:
        return "float32 overflow range", None
    if max(n, fr * fr) < FLT_MIN * 2 ** 24 or fr * fr / n > FLT_MAX / 4:
        return "float32 underflow range", None

    s2, d2 = (fr + fR) ** 2, (fr - fR) ** 2
    exact = TOO_FAR if n > s2 else TOO_CLOSE if n < d2 else REACHABLE
    dist = math.sqrt(float(n))
    scale = abs(bx) + abs(by)
    # Rounding band: how far |u| may be from a threshold before every correct
    # float32 implementation must agree with the exact status (n, (r+R)^2 and
    # (r-R)^2 each carry a few ulps of rounding).
    band = 8 * EPS * (r + R)
    near = set()
    if abs(dist - (r + R)) <= band:
        near |= {REACHABLE, TOO_FAR}
    if abs(dist - abs(r - R)) <= band:
        near |= {REACHABLE, TOO_CLOSE}
    # |u| so small that float32 |u|^2 can round to 0
    if float(n) < FLT_MIN * 2 ** 8:
        near |= {ZERO}
    ref = {"status": exact, "allowed": near | {exact}, "dist": dist}

    # Accept a reachable answer near a boundary even if exact says otherwise,
    # and compute the reference pose for the clamped (boundary) geometry.
    if exact == REACHABLE or REACHABLE in near:
        a = (n + fr * fr - fR * fR) / (2 * n)
        h2 = fr * fr / n - a * a
        h = math.sqrt(max(float(h2), 0.0))
        ux, uy = float(U[0]), float(U[1])
        ref["a_u"] = (float(B[0] + a * U[0]), float(B[1] + a * U[1]))
        ref["h_perp"] = (-h * uy, h * ux)
        y = h * dist  # perpendicular offset of the midjoint, in length units
        # Error budget: a few ulps of every term, amplified near the reach
        # boundaries where h = sqrt(small) is ill-conditioned (y -> 0).
        ref["tol"] = 16 * EPS * (scale + r + R) * (1 + r / max(y, math.sqrt(EPS) * r))
        ref["base"] = (bx, by)
    return "regular", ref


def _f32(x):
    if abs(x) > FLT_MAX:
        return math.copysign(math.inf, x)
    return struct.unpack("<f", struct.pack("<f", x))[0]


# ---------------------------------------------------------------- checks
def check_impl(impl, cases, cats, situations, refs):
    """Section A for one implementation."""
    stats = defaultdict(Counter)
    worst = defaultdict(lambda: (0.0, None))
    examples = defaultdict(list)
    o = impl["orientation"]
    rel = impl["frame"] == 1
    for i, case in enumerate(cases):
        if situations[i] != "regular":
            continue
        cat = cats[case[0]]
        ref = refs[i]
        st, x, y = impl["status"][i], impl["x"][i], impl["y"][i]
        c = stats[cat]
        c["cases"] += 1
        allowed = ref.get("allowed", {ref["status"]})
        if st != ref["status"]:
            if st in allowed:
                c["boundary status"] += 1
            else:
                c["WRONG STATUS"] += 1
                if len(examples[cat]) < 3:
                    examples[cat].append((i, f"got {status_name(st)}, exact {status_name(ref['status'])}"))
                continue
        if st != REACHABLE or "a_u" not in ref:
            continue
        if rel:  # base-relative output: compare against the relative reference
            x, y = x + ref["base"][0], y + ref["base"][1]
        if math.isnan(x) or math.isnan(y) or math.isinf(x) or math.isinf(y):
            c["NaN/inf POSE"] += 1
            if len(examples[cat]) < 3:
                examples[cat].append((i, f"pose ({x}, {y})"))
            continue
        rx = ref["a_u"][0] + o * ref["h_perp"][0]
        ry = ref["a_u"][1] + o * ref["h_perp"][1]
        err = max(abs(x - rx), abs(y - ry))
        ratio = err / ref["tol"]
        if ratio > worst[cat][0]:
            worst[cat] = (ratio, i)
        if ratio > 1:
            c["INACCURATE POSE"] += 1
            if len(examples[cat]) < 3:
                examples[cat].append((i, f"pose ({x:.9g}, {y:.9g}) vs ({rx:.9g}, {ry:.9g}), {ratio:.1f}x tolerance"))
    return stats, worst, examples


def _same_nans(a, b, i):
    """Equal apart from NaN encoding (x86 and arm64 generate NaNs with
    different sign bits), i.e. every differing coordinate is NaN in both."""
    for k in ("x", "y"):
        if a[k + "bits"][i] != b[k + "bits"][i] and not (math.isnan(a[k][i]) and math.isnan(b[k][i])):
            return False
    return True


def fmt_case(case):
    _, bx, by, ex, ey, r, R = case
    return f"base=({bx:.9g}, {by:.9g}) end=({ex:.9g}, {ey:.9g}) r={r:.9g} R={R:.9g}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cases")
    ap.add_argument("results", nargs="+")
    ap.add_argument("--quiet", action="store_true", help="only print the summary table")
    args = ap.parse_args()

    cats, cases = load_cases(args.cases)
    situations, refs = [], []
    for case in cases:
        s, ref = classify(case)
        situations.append(s)
        refs.append(ref)

    runs = []
    for path in args.results:
        platform, impls = load_results(path, len(cases))
        runs.append((path, platform, impls))

    hard_fail = False
    # Reference solvers kept to compare against, known to fail section A:
    # their rows print as usual but do not fail the run.
    EXPECTED_FAIL = {"c circles quilez", "c3 circles quilez"}

    print(f"{len(cases)} cases, {Counter(situations)['regular']} regular "
          f"(checked against exact geometry), {len(cases) - Counter(situations)['regular']} special")

    # ---- Section A
    print("\n== A. Correctness against exact geometry (regular cases) ==")
    print(f"{'platform':24} {'implementation':22} {'wrong status':>12} {'bad pose':>9} "
          f"{'boundary':>9} {'worst/tol':>9}")
    for path, platform, impls in runs:
        for impl in impls:
            stats, worst, examples = check_impl(impl, cases, cats, situations, refs)
            total = Counter()
            for c in stats.values():
                total.update(c)
            bad_pose = total["INACCURATE POSE"] + total["NaN/inf POSE"]
            w = max(worst.values(), key=lambda t: t[0], default=(0.0, None))
            flag = "  <-- FAIL" if total["WRONG STATUS"] or bad_pose else ""
            if flag and impl["name"].removesuffix(" neg") in EXPECTED_FAIL:
                flag = "  (expected: published form)"
            else:
                hard_fail |= bool(flag)
            print(f"{platform:24} {impl['name']:22} {total['WRONG STATUS']:12} {bad_pose:9} "
                  f"{total['boundary status']:9} {w[0]:9.3f}{flag}")
            if flag and not args.quiet:
                for cat, c in stats.items():
                    if c["WRONG STATUS"] or c["INACCURATE POSE"] or c["NaN/inf POSE"]:
                        print(f"      {cat}: {dict((k, v) for k, v in c.items() if k.isupper() or k.startswith('NaN'))}")
                        for i, why in examples[cat]:
                            print(f"        case {i}: {fmt_case(cases[i])}: {why}")

    # ---- Section B: agreement with the original C, and across platforms
    path0, platform0, impls0 = runs[0]
    baseline = next((im for im in impls0 if im["name"] == "c circles"), None)
    if baseline is not None:
        print(f"\n== B1. Status agreement with original 'c circles' ({platform0}), all cases ==")
        print(f"{'platform':24} {'implementation':22} {'regular':>9} {'special':>9}")
        for path, platform, impls in runs:
            for impl in impls:
                if impl["orientation"] != 1:
                    continue
                d_reg = d_spec = 0
                mine, theirs = impl["status"], baseline["status"]
                for i in range(len(cases)):
                    if mine[i] != theirs[i]:
                        if situations[i] == "regular":
                            d_reg += 1
                        else:
                            d_spec += 1
                print(f"{platform:24} {impl['name']:22} {d_reg:9} {d_spec:9}")

    # Baseline for each implementation: the first run that has it.
    first = {}
    for path, platform, impls in runs:
        for impl in impls:
            first.setdefault(impl["name"], (platform, impl))
    rows = []
    for path, platform, impls in runs:
        for impl in impls:
            base_platform, ref_impl = first[impl["name"]]
            if ref_impl is impl:
                continue
            d_status = d_bits = 0
            max_diff = 0.0
            a_s, b_s = impl["status"], ref_impl["status"]
            for i in range(len(cases)):
                if a_s[i] != b_s[i]:
                    d_status += 1
                elif ((impl["xbits"][i] != ref_impl["xbits"][i] or impl["ybits"][i] != ref_impl["ybits"][i])
                      and not _same_nans(impl, ref_impl, i)):
                    d_bits += 1
                    # Only reachable regular cases have a meaningful pose scale;
                    # elsewhere the midjoint is unspecified.
                    r = refs[i]
                    if a_s[i] == REACHABLE and r and "tol" in r:
                        x1, y1, x2, y2 = impl["x"][i], impl["y"][i], ref_impl["x"][i], ref_impl["y"][i]
                        if not any(math.isnan(v) for v in (x1, y1, x2, y2)):
                            max_diff = max(max_diff, max(abs(x1 - x2), abs(y1 - y2)) / r["tol"])
            rows.append((platform, impl["name"], base_platform, d_status, d_bits, max_diff))
    if rows:
        print("\n== B2. Cross-platform: differences from the first run of the same implementation ==")
        print(f"{'platform':24} {'implementation':22} {'vs':22} {'status':>7} {'pose bits':>10} {'max diff':>9}")
        for platform, name, base_platform, d_status, d_bits, max_diff in rows:
            print(f"{platform:24} {name:22} {base_platform:22} {d_status:7} {d_bits:10} {max_diff:8.3f}t")
        print("   (pose bits = cases with the same status but different midjoint bits;"
              " max diff in units of the accuracy tolerance t)")

    # ---- Section A2: accuracy near full stretch (informational)
    # Section A's tolerance widens by up to ~1/sqrt(eps) as y -> 0, so it
    # cannot tell solvers apart here. This reports the worst pose error as a
    # fraction of the leg length r + R, binned by the exact gap
    # 1 - |u| / (r + R). Output rounding alone is ~eps/2 of |base| + r + R.
    if "near_extension" in cats:
        cat_id = cats.index("near_extension")
        bins = [1e-1, 1e-3, 1e-5, 1e-6, 1e-7]
        idx = [i for i, c in enumerate(cases) if c[0] == cat_id and situations[i] == "regular"
               and refs[i] and refs[i]["status"] == REACHABLE and "a_u" in refs[i]]
        def bin_of(i):
            c, ref = cases[i], refs[i]
            gap = 1 - ref["dist"] / (c[5] + c[6])
            return min(range(len(bins)), key=lambda b: abs(math.log10(max(gap, 1e-12)) - math.log10(bins[b])))
        bin_idx = {i: bin_of(i) for i in idx}
        print("\n== A2. Accuracy near full stretch: worst pose error / (r + R), by gap (informational) ==")
        print(f"{'platform':24} {'implementation':22} " + " ".join(f"{'gap ' + format(b, '.0e'):>9}" for b in bins))
        for path, platform, impls in runs:
            for impl in impls:
                if impl["orientation"] != 1:
                    continue
                worst = [0.0] * len(bins)
                for i in idx:
                    if impl["status"][i] != REACHABLE:
                        continue
                    ref, c = refs[i], cases[i]
                    x, y = impl["x"][i], impl["y"][i]
                    if impl["frame"] == 1:
                        x, y = x + ref["base"][0], y + ref["base"][1]
                    rx = ref["a_u"][0] + ref["h_perp"][0]
                    ry = ref["a_u"][1] + ref["h_perp"][1]
                    err = max(abs(x - rx), abs(y - ry)) / (c[5] + c[6])
                    if math.isnan(err):
                        err = math.inf
                    b = bin_idx[i]
                    worst[b] = max(worst[b], err)
                print(f"{platform:24} {impl['name']:22} " + " ".join(f"{w:9.1e}" for w in worst))

    # ---- Section C: behavior where implementations' rules differ
    print("\n== C. Behavior on special inputs (status counts per situation) ==")
    special = sorted({s for s in situations if s != "regular"})
    for path, platform, impls in runs:
        for impl in impls:
            if impl["orientation"] != 1:
                continue
            row = []
            for s in special:
                idx = [i for i in range(len(cases)) if situations[i] == s]
                cnt = Counter(impl["status"][i] for i in idx)
                nan_pose = sum(1 for i in idx if impl["status"][i] == REACHABLE
                               and any(math.isnan(v) or math.isinf(v) for v in (impl["x"][i], impl["y"][i])))
                summary = ", ".join(f"{status_name(k)} {v}" for k, v in sorted(cnt.items()))
                if nan_pose:
                    summary += f" [{nan_pose} NaN/inf poses]"
                row.append((s, summary))
            print(f"  {platform} / {impl['name']}")
            for s, summary in row:
                print(f"      {s:24} {summary}")

    print("\nRESULT:", "FAIL" if hard_fail else "PASS", "(section A)")
    return 1 if hard_fail else 0


if __name__ == "__main__":
    sys.exit(main())
