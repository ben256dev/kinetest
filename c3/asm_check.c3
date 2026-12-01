// Calls the hand-written asm solvers from C3 and measures them (and the C3
// circles solver) against a double-precision reference over random limbs.
// Assumes AVX2 + FMA for the fma variant (see cpu_has_avx2_fma in ik_speed_test.c).
module asm_check;
import limb, std::io, std::math;

uint seed = 12345;
fn float rnd(float lo, float hi)
{
    seed = seed * 1664525 + 1013904223;       // LCG, deterministic
    return lo + (hi - lo) * (float)(seed >> 8) / (float)(1 << 24);
}

alias SolveFn = fn Reachability(Limb*, limb::Vec2*, limb::Vec2*);

// Original circles formula, in double (positive solution).
fn double[<2>] reference(Limb* l)
{
    double[<2>] base = { l.base.x, l.base.y };
    double[<2>] u = { (double)l.end_effector.x - l.base.x, (double)l.end_effector.y - l.base.y };
    double r = l.r;
    double rr = l.rr;
    double n = u.x * u.x + u.y * u.y;
    double d = math::sqrt(n);
    double x = (n + r * r - rr * rr) / (2.0 * d);
    double y = math::sqrt(math::max(r * r - x * x, 0.0));
    double[<2>] uu = u / d;
    double[<2>] pp = { -uu.y, uu.x };
    return base + x * uu + y * pp;
}

fn void main()
{
    const int COUNT = 1_000_000;
    SolveFn[4] solvers = { &limb::planar_two_link_solve_circles,
                           &limb::asm_planar_two_link_solve_circles,
                           &limb::asm_planar_two_link_solve_circles_fast,
                           &limb::asm_planar_two_link_solve_circles_fma };
    String[4] names = { "c3 circles", "asm circles", "asm circles fast", "asm circles fma" };
    double[4] max_err;
    int[4] status_mismatch;
    int[4] nan_count;

    for (int i = 0; i < COUNT; i++)
    {
        float r = rnd(0.5f, 5.0f);
        float rr = rnd(0.5f, 5.0f);
        float lo = math::abs(r - rr);
        float hi = r + rr;
        // mostly reachable targets, plus some just outside either bound
        float dist = rnd(lo * 0.95f, hi * 1.05f);
        float ang = rnd(-3.14159265f, 3.14159265f);

        Limb ref;
        ref.base = { rnd(-10.0f, 10.0f), rnd(-10.0f, 10.0f) };
        ref.end_effector = ref.base + dist * (limb::Vec2){ math::cos(ang), math::sin(ang) };
        ref.r = r;
        ref.rr = rr;

        Reachability expected = limb::planar_two_link_solve_circles(&ref, null, null);
        double[<2>] want = reference(&ref);

        for (int s = 0; s < 4; s++)
        {
            limb::Vec2 mid;
            Reachability status = solvers[s](&ref, &mid, null);
            if (status != expected)
            {
                status_mismatch[s]++;
                continue;
            }
            if (expected != REACHABLE) continue;
            float mx = mid.x;
            float my = mid.y;
            if (mx != mx || my != my)
            {
                nan_count[s]++;
                continue;
            }
            double e = math::max(math::abs(mx - want.x), math::abs(my - want.y)) / math::max((double)r, 1.0);
            if (e > max_err[s]) max_err[s] = e;
        }
    }

    io::printfn("%d random limbs, max error relative to max(r, 1) vs double reference:", COUNT);
    for (int s = 0; s < 4; s++)
    {
        io::printfn("  %-17s max_err=%.3e nan=%d status_mismatches=%d",
                    names[s], max_err[s], nan_count[s], status_mismatch[s]);
    }
}
