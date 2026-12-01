/* Runs every C-callable IK implementation over tests/out/cases.bin and writes
 * the raw results for tests/check.py.
 *
 *   harness <cases.bin> <results.bin>
 *
 * Optional parts (pass the matching -D and sources/libraries):
 *   KINETEST_C3   C3 solvers from c3/limb.a (needs -Ic3/headers/<platform>)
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

static void run_c_circles(const Case *c, Out *o, int orientation) {
    (void)orientation;
    planar_two_link_limb l = { {c->bx, c->by}, {c->ex, c->ey}, {0, 0}, c->r, c->R };
    o->status = planar_two_link_solve_circles(&l);
    o->x = l.midjoint.x; o->y = l.midjoint.y;
}
static void run_c_cosines(const Case *c, Out *o, int orientation) {
    (void)orientation;
    planar_two_link_limb l = { {c->bx, c->by}, {c->ex, c->ey}, {0, 0}, c->r, c->R };
    o->status = planar_two_link_solve_cosines(&l);
    o->x = l.midjoint.x; o->y = l.midjoint.y;
}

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
static void run_limb(const Case *c, Out *o, void (*f)(limb__Limb *)) {
    limb__Limb l = { 0 };
    l.base = (limb__Vec2){ c->bx, c->by };
    l.end_effector = (limb__Vec2){ c->ex, c->ey };
    l.r = c->r; l.rr = c->R;
    f(&l);
    o->status = (int32_t)l.reachability;
    o->x = l.midjoint[0]; o->y = l.midjoint[1];
}
static void run_c3_circles(const Case *c, Out *o, int orientation) { (void)orientation; run_limb(c, o, c3_planar_two_link_solve_circles); }
static void run_c3_cosines(const Case *c, Out *o, int orientation) { (void)orientation; run_limb(c, o, c3_planar_two_link_solve_cosines); }
#endif
#ifdef KINETEST_ASM
static void run_asm_circles(const Case *c, Out *o, int orientation) { (void)orientation; run_limb(c, o, asm_planar_two_link_solve_circles); }
#if KINETEST_ASM_X86_64
static void run_asm_fast(const Case *c, Out *o, int orientation) { (void)orientation; run_limb(c, o, asm_planar_two_link_solve_circles_fast); }
#endif
static void run_asm_fma(const Case *c, Out *o, int orientation) { (void)orientation; run_limb(c, o, asm_planar_two_link_solve_circles_fma); }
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

    Impl impls[16];
    int n = 0;
    impls[n++] = (Impl){ "c circles", 0, 1, run_c_circles };
    impls[n++] = (Impl){ "c cosines", 0, 1, run_c_cosines };
#ifdef KINETEST_C3
    impls[n++] = (Impl){ "c3 circles", 0, 1, run_c3_circles };
    impls[n++] = (Impl){ "c3 cosines", 0, 1, run_c3_cosines };
#endif
#ifdef KINETEST_ASM
    impls[n++] = (Impl){ "asm circles", 0, 1, run_asm_circles };
#if KINETEST_ASM_X86_64
    impls[n++] = (Impl){ "asm circles fast", 0, 1, run_asm_fast };
#endif
    if (cpu_has_avx2_fma())
        impls[n++] = (Impl){ "asm circles fma", 0, 1, run_asm_fma };
    else
        fprintf(stderr, "note: CPU lacks AVX2/FMA, skipping asm circles fma\n");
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
    return 0;
}
