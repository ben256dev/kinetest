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
