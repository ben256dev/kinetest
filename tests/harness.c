/* Runs every C-callable IK implementation over tests/out/cases.bin and writes
 * the raw results for tests/check.py.
 *
 *   harness <cases.bin> <results.bin>
 *
 * Optional parts (pass the matching -D and sources/libraries):
 *   KINETEST_C3   C3 solvers from c3/limb.a (needs -Ic3/headers/<platform>)
 * Each C/C3/asm solver is recorded twice: its positive midjoint as "<name>"
 * and its negative (mirror) midjoint as "<name> neg".
 *
 *   KINETEST_FASM fasmg port of the x86-64 asm (asm/build_fasmg.sh object)
 *   KINETEST_ASM  hand-written asm: asm/ik_x86_64.S (fma variant only runs
 *                 when the CPU has AVX2 + FMA) or asm/ik_aarch64.S
 *
 * Results file (little-endian):
 *   b"IKR1", uint32 case_count, uint32 impl_count,
 *   impl_count x { 32-byte name, uint8 frame (0 absolute, 1 base-relative),
 *                  int8 orientation (+1/-1) }, 32-byte platform string,
 *   then per impl: case_count x { int32 status, float32 x, float32 y }
 */
#define KINETEST_NO_MAIN
#include "../ik_speed_test.c"        /* c: planar_two_link_solve_circles/cosines */
#include "../godot/native/solvers.c" /* godot: ik_circles / ik_cosines */

#include <stdint.h>

typedef struct { uint32_t category; float bx, by, ex, ey, r, R; } Case;
typedef struct { int32_t status; float x, y; } Out;

typedef struct {
    const char *name;
    uint8_t frame;
    int8_t orientation;
    void (*run)(const Case *c, Out *o, int orientation);
} Impl;

/* Every C/C3/asm solver is called four ways per case: (pos, neg), (pos, NULL),
 * (NULL, neg), (NULL, NULL). All four must return the same status and the
 * same bits whichever outputs are requested, and nothing may be written
 * unless the status is reachable. Violations are counted in api_errors. */
static long api_errors;
static const float SENTINEL[2] = { 12345.0f, -6789.0f };

#define CHECK_FOUR_WAYS(f, l, vec_t)                                              \
    do {                                                                          \
        vec_t p1, n1, p2, n2;                                                     \
        memcpy(&p1, SENTINEL, 8); memcpy(&n1, SENTINEL, 8);                       \
        memcpy(&p2, SENTINEL, 8); memcpy(&n2, SENTINEL, 8);                       \
        int s_both = (int)f(&l, &p1, &n1);                                        \
        int s_pos = (int)f(&l, &p2, NULL);                                        \
        int s_neg = (int)f(&l, NULL, &n2);                                        \
        int s_none = (int)f(&l, NULL, NULL);                                      \
        if (s_both != s_pos || s_both != s_neg || s_both != s_none)               \
            api_errors++;                                                         \
        else if (s_both == 0 && (memcmp(&p1, &p2, 8) || memcmp(&n1, &n2, 8)))     \
            api_errors++;                                                         \
        else if (s_both != 0 && (memcmp(&p1, SENTINEL, 8) || memcmp(&n1, SENTINEL, 8) || \
                                 memcmp(&p2, SENTINEL, 8) || memcmp(&n2, SENTINEL, 8)))  \
            api_errors++;                                                         \
        float m[2] = { 0, 0 };                                                    \
        if (s_both == 0) memcpy(m, orientation > 0 ? (void *)&p1 : (void *)&n1, 8); \
        o->status = s_both; o->x = m[0]; o->y = m[1];                             \
    } while (0)

typedef int (*c_solver)(const planar_two_link_limb *, vec2 *, vec2 *);
static void run_c(const Case *c, Out *o, int orientation, c_solver f) {
    planar_two_link_limb l = { {c->bx, c->by}, {c->ex, c->ey}, c->r, c->R };
    CHECK_FOUR_WAYS(f, l, vec2);
}
static void run_c_circles(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, planar_two_link_solve_circles); }
static void run_c_circles_k(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, planar_two_link_solve_circles_k); }
static void run_c_circles_k_guard(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, planar_two_link_solve_circles_k_guard); }
static void run_c_circles_quilez(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, planar_two_link_solve_circles_quilez); }
/* Leg API: the case's constants are made per case, then the solver is checked the same four ways. */
static int leg_call(const planar_two_link_limb *l, vec2 *p, vec2 *n) {
    planar_two_link_leg leg = planar_two_link_leg_make(l->r, l->R);
    return planar_two_link_solve_circles_k_leg(&leg, &l->base, &l->end_effector, p, n);
}
static void run_c_circles_k_leg(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, leg_call); }
static void run_c_circles_k_dbl(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, planar_two_link_solve_circles_k_dbl); }
static int leg_dbl_call(const planar_two_link_limb *l, vec2 *p, vec2 *n) {
    planar_two_link_leg_dbl leg = planar_two_link_leg_dbl_make(l->r, l->R);
    return planar_two_link_solve_circles_k_leg_dbl(&leg, &l->base, &l->end_effector, p, n);
}
static void run_c_circles_k_leg_dbl(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, leg_dbl_call); }
static void run_c_cosines(const Case *c, Out *o, int orientation) { run_c(c, o, orientation, planar_two_link_solve_cosines); }

static void run_godot(const Case *c, Out *o, int orientation, IKResult (*f)(const IKInput *)) {
    /* Godot passes the target relative to the limb base; Vector2 math is float32. */
    volatile float tx = c->ex - c->bx, ty = c->ey - c->by;
    IKInput in = { tx, ty, c->r, c->R, (float)orientation };
    IKResult res = f(&in);
    o->status = res.status; o->x = res.x; o->y = res.y;
}
static void run_godot_circles(const Case *c, Out *o, int orientation) { run_godot(c, o, orientation, ik_circles); }
static void run_godot_cosines(const Case *c, Out *o, int orientation) { run_godot(c, o, orientation, ik_cosines); }

#ifdef KINETEST_C3
typedef limb__Reachability (*limb_solver)(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);
static void run_limb(const Case *c, Out *o, int orientation, limb_solver f) {
    limb__Limb l = { 0 };
    l.base = (limb__Vec2){ c->bx, c->by };
    l.end_effector = (limb__Vec2){ c->ex, c->ey };
    l.r = c->r; l.rr = c->R;
    CHECK_FOUR_WAYS(f, l, limb__Vec2);
}
/* The C3 exports take a non-const Limb* in the generated header; they never write it. */
static void run_c3_circles(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, (limb_solver)c3_planar_two_link_solve_circles); }
static void run_c3_circles_k(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, (limb_solver)c3_planar_two_link_solve_circles_k); }
static void run_c3_circles_k_guard(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, (limb_solver)c3_planar_two_link_solve_circles_k_guard); }
static void run_c3_circles_quilez(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, (limb_solver)c3_planar_two_link_solve_circles_quilez); }
static limb__Reachability c3_leg_call(const limb__Limb *l, limb__Vec2 *p, limb__Vec2 *n) {
    limb__Leg leg = c3_planar_two_link_leg_make(l->r, l->rr);
    limb__Vec2 base = l->base, end = l->end_effector;
    return c3_planar_two_link_solve_circles_k_leg(&leg, &base, &end, p, n);
}
static void run_c3_circles_k_leg(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, c3_leg_call); }
static void run_c3_circles_k_dbl(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, (limb_solver)c3_planar_two_link_solve_circles_k_dbl); }
static limb__Reachability c3_leg_dbl_call(const limb__Limb *l, limb__Vec2 *p, limb__Vec2 *n) {
    limb__LegDbl leg = c3_planar_two_link_leg_dbl_make(l->r, l->rr);
    limb__Vec2 base = l->base, end = l->end_effector;
    return c3_planar_two_link_solve_circles_k_leg_dbl(&leg, &base, &end, p, n);
}
static void run_c3_circles_k_leg_dbl(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, c3_leg_dbl_call); }
static void run_c3_cosines(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, (limb_solver)c3_planar_two_link_solve_cosines); }
#endif
#ifdef KINETEST_ASM
static void run_asm_circles(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_planar_two_link_solve_circles); }
#if KINETEST_ASM_X86_64
static void run_asm_fast(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_planar_two_link_solve_circles_fast); }
#endif
static void run_asm_fma(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_planar_two_link_solve_circles_fma); }
static void run_asm_k(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_planar_two_link_solve_circles_k); }
static void run_asm_k_fma(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_planar_two_link_solve_circles_k_fma); }
static void run_asm_k_dbl(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_planar_two_link_solve_circles_k_dbl); }
/* Leg asm: the case's leg is made per case (by the C3 maker), then the
 * solver is checked the same four ways as the others. */
#define ASM_LEG_CALL(name, leg_t, make, solve)                                    \
    static limb__Reachability name(const limb__Limb *l, limb__Vec2 *p, limb__Vec2 *n) { \
        leg_t leg = make(l->r, l->rr);                                            \
        limb__Vec2 base = l->base, end = l->end_effector;                         \
        return solve(&leg, &base, &end, p, n);                                    \
    }
ASM_LEG_CALL(asm_leg_call, limb__Leg, c3_planar_two_link_leg_make, asm_planar_two_link_solve_circles_k_leg)
ASM_LEG_CALL(asm_leg_fma_call, limb__Leg, c3_planar_two_link_leg_make, asm_planar_two_link_solve_circles_k_leg_fma)
ASM_LEG_CALL(asm_leg_dbl_call, limb__LegDbl, c3_planar_two_link_leg_dbl_make, asm_planar_two_link_solve_circles_k_leg_dbl)
static void run_asm_k_leg(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_leg_call); }
static void run_asm_k_leg_fma(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_leg_fma_call); }
static void run_asm_k_leg_dbl(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, asm_leg_dbl_call); }
#endif
#ifdef KINETEST_FASM
static void run_fasm_circles(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, fasm_planar_two_link_solve_circles); }
static void run_fasm_fast(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, fasm_planar_two_link_solve_circles_fast); }
static void run_fasm_fma(const Case *c, Out *o, int orientation) { run_limb(c, o, orientation, fasm_planar_two_link_solve_circles_fma); }
#endif

#ifndef HARNESS_PLATFORM
#define HARNESS_PLATFORM "unknown"
#endif

static void write_name(FILE *f, const char *s) {
    char buf[32] = { 0 };
    strncpy(buf, s, sizeof(buf) - 1);
    fwrite(buf, 1, sizeof(buf), f);
}

int main(int argc, char **argv) {
    if (argc != 3) {
        fprintf(stderr, "usage: %s cases.bin results.bin\n", argv[0]);
        return 2;
    }
    FILE *in = fopen(argv[1], "rb");
    if (!in) die("cannot open %s", argv[1]);
    char magic[4];
    uint32_t count, categories;
    if (fread(magic, 1, 4, in) != 4 || memcmp(magic, "IKC1", 4) != 0 ||
        fread(&count, 4, 1, in) != 1 || fread(&categories, 4, 1, in) != 1)
        die("%s: not an IKC1 case file", argv[1]);
    fseek(in, 32L * categories, SEEK_CUR);
    Case *cases = xcalloc(count, sizeof(Case));
    for (uint32_t i = 0; i < count; ++i) {
        uint32_t raw[7];
        if (fread(raw, 4, 7, in) != 7) die("%s: truncated", argv[1]);
        cases[i].category = raw[0];
        memcpy(&cases[i].bx, &raw[1], 6 * sizeof(float));
    }
    fclose(in);

    Impl impls[96];
    int n = 0;
    /* "<name>" is the positive solution, "<name> neg" the mirror. */
#define BOTH(name, fn)                                    \
    do {                                                  \
        impls[n++] = (Impl){ name, 0, 1, fn };            \
        impls[n++] = (Impl){ name " neg", 0, -1, fn };    \
    } while (0)
    BOTH("c circles", run_c_circles);
    BOTH("c circles k", run_c_circles_k);
    BOTH("c circles k guard", run_c_circles_k_guard);
    BOTH("c circles k leg", run_c_circles_k_leg);
    BOTH("c circles k dbl", run_c_circles_k_dbl);
    BOTH("c circles k leg dbl", run_c_circles_k_leg_dbl);
    BOTH("c circles quilez", run_c_circles_quilez);
    BOTH("c cosines", run_c_cosines);
#ifdef KINETEST_C3
    BOTH("c3 circles", run_c3_circles);
    BOTH("c3 circles k", run_c3_circles_k);
    BOTH("c3 circles k guard", run_c3_circles_k_guard);
    BOTH("c3 circles k leg", run_c3_circles_k_leg);
    BOTH("c3 circles k dbl", run_c3_circles_k_dbl);
    BOTH("c3 circles k leg dbl", run_c3_circles_k_leg_dbl);
    BOTH("c3 circles quilez", run_c3_circles_quilez);
    BOTH("c3 cosines", run_c3_cosines);
#endif
#ifdef KINETEST_ASM
    BOTH("asm circles", run_asm_circles);
#if KINETEST_ASM_X86_64
    BOTH("asm circles fast", run_asm_fast);
#endif
    if (cpu_has_avx2_fma())
        BOTH("asm circles fma", run_asm_fma);
    else
        fprintf(stderr, "note: CPU lacks AVX2/FMA, skipping asm circles fma\n");
    BOTH("asm circles k", run_asm_k);
    BOTH("asm circles k dbl", run_asm_k_dbl);
    BOTH("asm circles k leg", run_asm_k_leg);
    BOTH("asm circles k leg dbl", run_asm_k_leg_dbl);
    if (cpu_has_avx2_fma()) {
        BOTH("asm circles k fma", run_asm_k_fma);
        BOTH("asm circles k leg fma", run_asm_k_leg_fma);
    }
#endif
#ifdef KINETEST_FASM
    BOTH("fasm circles", run_fasm_circles);
    BOTH("fasm circles fast", run_fasm_fast);
    if (cpu_has_avx2_fma())
        BOTH("fasm circles fma", run_fasm_fma);
#endif
    impls[n++] = (Impl){ "godot_c circles", 1, 1, run_godot_circles };
    impls[n++] = (Impl){ "godot_c cosines", 1, 1, run_godot_cosines };
    impls[n++] = (Impl){ "godot_c circles flip", 1, -1, run_godot_circles };
    impls[n++] = (Impl){ "godot_c cosines flip", 1, -1, run_godot_cosines };

    FILE *out = fopen(argv[2], "wb");
    if (!out) die("cannot open %s", argv[2]);
    uint32_t impl_count = (uint32_t)n;
    fwrite("IKR1", 1, 4, out);
    fwrite(&count, 4, 1, out);
    fwrite(&impl_count, 4, 1, out);
    for (int k = 0; k < n; ++k) {
        write_name(out, impls[k].name);
        fwrite(&impls[k].frame, 1, 1, out);
        fwrite(&impls[k].orientation, 1, 1, out);
    }
    write_name(out, HARNESS_PLATFORM);
    Out *results = xcalloc(count, sizeof(Out));
    for (int k = 0; k < n; ++k) {
        for (uint32_t i = 0; i < count; ++i) {
            results[i] = (Out){ 0, 0, 0 };
            impls[k].run(&cases[i], &results[i], impls[k].orientation);
        }
        fwrite(results, sizeof(Out), count, out);
    }
    fclose(out);
    printf("%s: %u cases x %d implementations -> %s\n", HARNESS_PLATFORM, count, n, argv[2]);
    if (api_errors) {
        fprintf(stderr, "FAIL: %ld nullable-output API violations (status or bits depend on which "
                        "outputs were requested, or outputs written when not reachable)\n", api_errors);
        return 1;
    }
    printf("nullable outputs: every solver agrees whichever midjoints are requested\n");
    return 0;
}
