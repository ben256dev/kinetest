// adapted from https://github.com/ben256dev/kinetest/blob/main/ik_speed_test.c
// originally from ~/c3-experiments/ik.c3, solvers exported for linking into ik_speed_test.c

module limb;
import std::math;

enum Reachability : int
{
    REACHABLE,
    INVALID_LIMB_LENGTH,
    ZERO_DISTANCE,
    TOO_FAR,
    TOO_CLOSE,
}

alias Vec2 = float[<2>];

// Input only: the solvers never write to it.
struct Limb {
    Vec2  base;
    Vec2  end_effector;
    float r;
    float rr;
}

fn Reachability Limb.check_reachability(Limb* limb, Vec2* u, float* n)
{
    // Written as !(x > 0) so NaN lengths fail too.
    if (!(limb.r > 0.0f && limb.rr > 0.0f)) return INVALID_LIMB_LENGTH;

    *u = limb.end_effector - limb.base;
    *n = u.length_sq();

    // One check for an infinite length and a NaN/inf/overflowing |u|^2: with
    // both lengths > 0, r + R + n is finite exactly when all three are.
    float radii_sum = limb.r + limb.rr;
    if (!(radii_sum + *n <= (float)math::FLOAT_MAX)) return INVALID_LIMB_LENGTH;

    if (*n == 0.0f) return ZERO_DISTANCE;

    if (*n > radii_sum * radii_sum) return TOO_FAR;

    float radii_diff = math::abs(limb.r - limb.rr);
    if (*n < radii_diff * radii_diff) return TOO_CLOSE;

    return REACHABLE;
}

// Both solvers: the midjoint has two solutions, mirror images across the
// base -> end_effector line. midjoint_pos is rotated counterclockwise from that
// line in y-up coordinates, midjoint_neg is its mirror. Either may be null to
// skip it. Outputs are written only when the result is REACHABLE.
fn Reachability planar_two_link_solve_circles(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_circles")
{
    Vec2 u;
    float n;
    Reachability reachability = limb.check_reachability(&u, &n);
    if (reachability != REACHABLE) return reachability;

    // Never computes d = sqrt(n): a = x/d and h = y/d scale u directly,
    // so d only appears as d^2 = n. One divide and one sqrt.
    float inv_n = 1.0f / n;
    // (r - R)(r + R) instead of r*r - R*R: exact cancellation when r ~= R.
    float a = ((limb.r - limb.rr) * (limb.r + limb.rr) + n) * inv_n * 0.5f;
    float h = math::sqrt(math::max(limb.r * limb.r * inv_n - a * a, 0.0f));

    Vec2 pp = { -u.y, u.x };

    if (midjoint_pos) *midjoint_pos = limb.base + a * u + h * pp;
    if (midjoint_neg) *midjoint_neg = limb.base + a * u - h * pp;
    return REACHABLE;
}

// The same circles solve written with K (ben256 circle_ik "Making It Faster"):
// K = ((r + R)^2 - n)(n - (r - R)^2), midjoint = base + s((r^2 - R^2 + n) u +- sqrt(K) p),
// s = 1 / 2n. K's factors are the reach checks (as subtractions, so the
// statuses match check_reachability), so K >= 0 without a clamp.
fn Reachability circles_k_core(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg, bool guard) @inline
{
    float r = limb.r;
    float rr = limb.rr;
    if (!(r > 0.0f && rr > 0.0f)) return INVALID_LIMB_LENGTH;

    Vec2 u = limb.end_effector - limb.base;
    float n = u.length_sq();

    float radii_sum = r + rr;
    if (!(radii_sum + n <= (float)math::FLOAT_MAX)) return INVALID_LIMB_LENGTH;
    // guard: a subnormal n makes s = 0.5f / n overflow to inf, so the pose
    // would be NaN/inf under a REACHABLE status. Treat it as zero distance.
    if (guard ? n < (float)math::FLOAT_MIN : n == 0.0f) return ZERO_DISTANCE;

    float radii_diff = r - rr;
    float far = radii_sum * radii_sum - n;
    if (far < 0.0f) return TOO_FAR;
    float close = n - radii_diff * radii_diff;
    if (close < 0.0f) return TOO_CLOSE;

    float s = 0.5f / n;
    float a = (radii_diff * radii_sum + n) * s;
    float h = math::sqrt((far * s) * (close * s)); // scaled: K itself overflows

    Vec2 pp = { -u.y, u.x };

    if (midjoint_pos) *midjoint_pos = limb.base + a * u + h * pp;
    if (midjoint_neg) *midjoint_neg = limb.base + a * u - h * pp;
    return REACHABLE;
}

fn Reachability planar_two_link_solve_circles_k(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_circles_k")
{
    return circles_k_core(limb, midjoint_pos, midjoint_neg, false);
}

fn Reachability planar_two_link_solve_circles_k_guard(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_circles_k_guard")
{
    return circles_k_core(limb, midjoint_pos, midjoint_neg, true);
}

// K with the leg's constants computed once (leg_make) instead of on every
// solve. Same operations on the same values, so bit-identical to circles_k.
struct Leg
{
    float radii_sum; // r + R
    float sum_sq;    // (r + R)^2
    float diff_sq;   // (r - R)^2
    float rr_diff;   // r^2 - R^2, as (r - R)(r + R)
    float radii_diff; // r - R (for fused (r - R)^2 in the fma asm)
    bool  valid;     // both lengths positive (and not NaN)
}

fn Leg leg_make(float r, float rr) @export("c3_planar_two_link_leg_make")
{
    float radii_sum = r + rr;
    return {
        .radii_sum = radii_sum,
        .sum_sq = radii_sum * radii_sum,
        .diff_sq = (r - rr) * (r - rr),
        .rr_diff = (r - rr) * radii_sum,
        .radii_diff = r - rr,
        .valid = r > 0.0f && rr > 0.0f,
    };
}

fn Reachability planar_two_link_solve_circles_k_leg(Leg* leg, Vec2* base, Vec2* end_effector, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_circles_k_leg")
{
    if (!leg.valid) return INVALID_LIMB_LENGTH;
    Vec2 u = *end_effector - *base;
    float n = u.length_sq();
    if (!(leg.radii_sum + n <= (float)math::FLOAT_MAX)) return INVALID_LIMB_LENGTH;
    if (n == 0.0f) return ZERO_DISTANCE;
    float far = leg.sum_sq - n;
    if (far < 0.0f) return TOO_FAR;
    float close = n - leg.diff_sq;
    if (close < 0.0f) return TOO_CLOSE;

    float s = 0.5f / n;
    float a = (leg.rr_diff + n) * s;
    float h = math::sqrt((far * s) * (close * s));

    Vec2 pp = { -u.y, u.x };
    if (midjoint_pos) *midjoint_pos = *base + a * u + h * pp;
    if (midjoint_neg) *midjoint_neg = *base + a * u - h * pp;
    return REACHABLE;
}

// K with its two factors computed in double: float products and r +- R are
// exact in double, so far and close are each rounded once, from exact inputs.
// Everything after stays float.
fn Reachability planar_two_link_solve_circles_k_dbl(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_circles_k_dbl")
{
    float r = limb.r;
    float rr = limb.rr;
    if (!(r > 0.0f && rr > 0.0f)) return INVALID_LIMB_LENGTH;

    Vec2 u = limb.end_effector - limb.base;
    double nd = (double)u.x * (double)u.x + (double)u.y * (double)u.y;
    float n = (float)nd;

    float radii_sum = r + rr;
    if (!(radii_sum + n <= (float)math::FLOAT_MAX)) return INVALID_LIMB_LENGTH;
    if (n == 0.0f) return ZERO_DISTANCE;

    double big_s = (double)r + (double)rr;
    double big_d = (double)r - (double)rr;
    double far = big_s * big_s - nd;
    if (far < 0.0) return TOO_FAR;
    double close = nd - big_d * big_d;
    if (close < 0.0) return TOO_CLOSE;

    float s = 0.5f / n;
    float a = ((r - rr) * radii_sum + n) * s;
    float h = math::sqrt(((float)far * s) * ((float)close * s));

    Vec2 pp = { -u.y, u.x };
    if (midjoint_pos) *midjoint_pos = limb.base + a * u + h * pp;
    if (midjoint_neg) *midjoint_neg = limb.base + a * u - h * pp;
    return REACHABLE;
}

// The double-factor K with the leg's constants made once.
struct LegDbl
{
    double sum_sq;    // (r + R)^2, exact
    double diff_sq;   // (r - R)^2, exact
    float  radii_sum; // r + R (float, for the finiteness check)
    float  rr_diff;   // r^2 - R^2, as (r - R)(r + R) in float
    bool   valid;
}

fn LegDbl leg_dbl_make(float r, float rr) @export("c3_planar_two_link_leg_dbl_make")
{
    double big_s = (double)r + (double)rr;
    double big_d = (double)r - (double)rr;
    float radii_sum = r + rr;
    return {
        .sum_sq = big_s * big_s,
        .diff_sq = big_d * big_d,
        .radii_sum = radii_sum,
        .rr_diff = (r - rr) * radii_sum,
        .valid = r > 0.0f && rr > 0.0f,
    };
}

fn Reachability planar_two_link_solve_circles_k_leg_dbl(LegDbl* leg, Vec2* base, Vec2* end_effector, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_circles_k_leg_dbl")
{
    if (!leg.valid) return INVALID_LIMB_LENGTH;
    Vec2 u = *end_effector - *base;
    double nd = (double)u.x * (double)u.x + (double)u.y * (double)u.y;
    float n = (float)nd;
    if (!(leg.radii_sum + n <= (float)math::FLOAT_MAX)) return INVALID_LIMB_LENGTH;
    if (n == 0.0f) return ZERO_DISTANCE;
    double far = leg.sum_sq - nd;
    if (far < 0.0) return TOO_FAR;
    double close = nd - leg.diff_sq;
    if (close < 0.0) return TOO_CLOSE;

    float s = 0.5f / n;
    float a = (leg.rr_diff + n) * s;
    float h = math::sqrt(((float)far * s) * ((float)close * s));

    Vec2 pp = { -u.y, u.x };
    if (midjoint_pos) *midjoint_pos = *base + a * u + h * pp;
    if (midjoint_neg) *midjoint_neg = *base + a * u - h * pp;
    return REACHABLE;
}

// Inigo Quilez's form (iquilezles.org/articles/simpleik), as published:
// K before factoring, with a clamp. Quilez has no reach check; this adds the
// shared one so statuses match the other solvers.
fn Reachability planar_two_link_solve_circles_quilez(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_circles_quilez")
{
    Vec2 u;
    float n;
    Reachability reachability = limb.check_reachability(&u, &n);
    if (reachability != REACHABLE) return reachability;

    float r = limb.r;
    float rr = limb.rr;
    float w = n + r * r - rr * rr;
    float t = math::sqrt(math::max(4.0f * r * r * n - w * w, 0.0f));
    float sc = 0.5f / n;

    Vec2 pp = { -u.y, u.x };
    if (midjoint_pos) *midjoint_pos = limb.base + (w * u + t * pp) * sc;
    if (midjoint_neg) *midjoint_neg = limb.base + (w * u - t * pp) * sc;
    return REACHABLE;
}

fn Reachability planar_two_link_solve_cosines(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @export("c3_planar_two_link_solve_cosines")
{
    Vec2 u;
    float n;
    Reachability reachability = limb.check_reachability(&u, &n);
    if (reachability != REACHABLE) return reachability;

    float d = math::sqrt(n);
    float numerator = (limb.r - limb.rr) * (limb.r + limb.rr) + n;
    float denominator = 2.0f * limb.r * d;

    // Clamp: rounding can push the ratio past +-1 (NaN from acos), and at the
    // folded boundary treating NaN as 0 straightens a limb that should fold.
    float theta = math::acos(math::max(-1.0f, math::min(1.0f, numerator / denominator)));

    float end_effector_angle = math::atan2(u.y, u.x);

    // Each requested solution costs its own cos/sin pair.
    if (midjoint_pos)
    {
        float angle = end_effector_angle + theta;
        *midjoint_pos = limb.base + limb.r * (Vec2){ math::cos(angle), math::sin(angle) };
    }
    if (midjoint_neg)
    {
        float angle = end_effector_angle - theta;
        *midjoint_neg = limb.base + limb.r * (Vec2){ math::cos(angle), math::sin(angle) };
    }
    return REACHABLE;
}

// Hand-written solvers from asm/ik_x86_64.S and asm/ik_aarch64.S (same API).
// Only referenced when called, so c3/limb.a still builds without the asm.
extern fn Reachability asm_planar_two_link_solve_circles(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @cname("asm_planar_two_link_solve_circles");
// x86-64 only.
extern fn Reachability asm_planar_two_link_solve_circles_fast(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @cname("asm_planar_two_link_solve_circles_fast");
// Needs AVX2 + FMA3 on x86-64; baseline on arm64.
extern fn Reachability asm_planar_two_link_solve_circles_fma(Limb* limb, Vec2* midjoint_pos, Vec2* midjoint_neg) @cname("asm_planar_two_link_solve_circles_fma");
