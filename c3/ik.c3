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
struct Limb {
    Vec2  base;
    Vec2  midjoint;
    Vec2  end_effector;
    Vec2  u;
    float n;
    float r;
    float rr;
    Reachability reachability;
}

fn void Limb.check_reachability(Limb* limb)
{
    // Written as !(x > 0) so NaN lengths fail too.
    if (!(limb.r > 0.0f && limb.rr > 0.0f)) {
        limb.reachability = INVALID_LIMB_LENGTH;
        return;
    }

    limb.u = limb.end_effector - limb.base;
    limb.n = limb.u.length_sq();

    // One check for an infinite length and a NaN/inf/overflowing |u|^2: with
    // both lengths > 0, r + R + n is finite exactly when all three are.
    float radii_sum = limb.r + limb.rr;
    if (!(radii_sum + limb.n <= (float)math::FLOAT_MAX)) {
        limb.reachability = INVALID_LIMB_LENGTH;
        return;
    }

    if (limb.n == 0.0f) {
        limb.reachability = ZERO_DISTANCE;
        return;
    }

    if (limb.n > radii_sum * radii_sum) {
        limb.reachability = TOO_FAR;
        return;
    }

    float radii_diff = math::abs(limb.r - limb.rr);
    if (limb.n < radii_diff * radii_diff) {
        limb.reachability = TOO_CLOSE;
        return;
    }

    limb.reachability = REACHABLE;
}

fn void planar_two_link_solve_circles(Limb* limb) @export("c3_planar_two_link_solve_circles")
{
    limb.check_reachability();
    if (limb.reachability != REACHABLE) return;

    // Never computes d = sqrt(n): a = x/d and h = y/d scale u directly,
    // so d only appears as d^2 = n. One divide and one sqrt.
    float inv_n = 1.0f / limb.n;
    // (r - R)(r + R) instead of r*r - R*R: exact cancellation when r ~= R.
    float a = ((limb.r - limb.rr) * (limb.r + limb.rr) + limb.n) * inv_n * 0.5f;
    float h = math::sqrt(math::max(limb.r * limb.r * inv_n - a * a, 0.0f));

    Vec2 pp = { -limb.u.y, limb.u.x };

    limb.midjoint = limb.base + a * limb.u + h * pp;
}

fn void planar_two_link_solve_cosines(Limb* limb) @export("c3_planar_two_link_solve_cosines")
{
    limb.check_reachability();
    if (limb.reachability != REACHABLE) return;

    float d = math::sqrt(limb.n);
    float numerator = (limb.r - limb.rr) * (limb.r + limb.rr) + limb.n;
    float denominator = 2.0f * limb.r * d;

    // Clamp: rounding can push the ratio past +-1 (NaN from acos), and at the
    // folded boundary treating NaN as 0 straightens a limb that should fold.
    float theta = math::acos(math::max(-1.0f, math::min(1.0f, numerator / denominator)));

    float end_effector_angle = math::atan2(limb.u.y, limb.u.x);
    float midjoint_angle = end_effector_angle + theta;

    limb.midjoint = limb.base + limb.r * (Vec2){ math::cos(midjoint_angle), math::sin(midjoint_angle) };
}

// Hand-written x86-64 solvers from asm/ik_x86_64.S (same Limb layout).
// Only referenced when called, so c3/limb.a still builds without the asm.
extern fn void asm_planar_two_link_solve_circles(Limb* limb) @cname("asm_planar_two_link_solve_circles");
extern fn void asm_planar_two_link_solve_circles_fast(Limb* limb) @cname("asm_planar_two_link_solve_circles_fast");
// Needs AVX2 + FMA3.
extern fn void asm_planar_two_link_solve_circles_fma(Limb* limb) @cname("asm_planar_two_link_solve_circles_fma");
