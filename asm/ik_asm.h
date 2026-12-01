#pragma once

/* Hand-written solvers: asm/ik_x86_64.S or asm/ik_aarch64.S.
 * Requires the c3c-generated limb.h (limb__Limb, limb__Vec2) to be included first.
 * Same API as the C and C3 solvers: returns the reachability and, only when
 * reachable, writes each midjoint solution whose pointer is not NULL. */
typedef limb__Reachability (*asm_ik_solver)(const limb__Limb *limb, limb__Vec2 *midjoint_pos, limb__Vec2 *midjoint_neg);

#if defined(__x86_64__) || defined(_M_X64)
#define KINETEST_ASM_X86_64 1
limb__Reachability asm_planar_two_link_solve_circles(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);      /* divss + sqrtss */
limb__Reachability asm_planar_two_link_solve_circles_fast(const limb__Limb *, limb__Vec2 *, limb__Vec2 *); /* rcpss/rsqrtss + Newton */
limb__Reachability asm_planar_two_link_solve_circles_fma(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);  /* AVX2 + FMA3: check the CPU first */
#elif defined(__aarch64__) || defined(_M_ARM64)
#define KINETEST_ASM_AARCH64 1
limb__Reachability asm_planar_two_link_solve_circles(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);      /* fdiv + fsqrt */
limb__Reachability asm_planar_two_link_solve_circles_fma(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);  /* fmadd/fmla: FMA is baseline on arm64 */
#else
#error "no hand-written asm for this architecture: build without KINETEST_ASM"
#endif

/* Factored-K solvers (see the K section of asm/ik_x86_64.S), on both
 * architectures. The leg variants take a C3 Leg / LegDbl made once per leg
 * (c3_planar_two_link_leg_make / _leg_dbl_make). On x86-64 the _fma ones
 * need AVX2 + FMA3: check the CPU first. */
limb__Reachability asm_planar_two_link_solve_circles_k(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);
limb__Reachability asm_planar_two_link_solve_circles_k_fma(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);
limb__Reachability asm_planar_two_link_solve_circles_k_dbl(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);
limb__Reachability asm_planar_two_link_solve_circles_k_leg(limb__Leg *, limb__Vec2 *, limb__Vec2 *, limb__Vec2 *, limb__Vec2 *);
limb__Reachability asm_planar_two_link_solve_circles_k_leg_fma(limb__Leg *, limb__Vec2 *, limb__Vec2 *, limb__Vec2 *, limb__Vec2 *);
limb__Reachability asm_planar_two_link_solve_circles_k_leg_dbl(limb__LegDbl *, limb__Vec2 *, limb__Vec2 *, limb__Vec2 *, limb__Vec2 *);

/* fasmg port of the x86-64 solvers (asm/ik_x86_64_fasmg.asm), assembled
 * separately with asm/build_fasmg.sh. Same API, fasm_ prefix. */
#if defined(KINETEST_FASM)
#if !(defined(__x86_64__) || defined(_M_X64))
#error "KINETEST_FASM: the fasmg solvers are x86-64 only"
#endif
limb__Reachability fasm_planar_two_link_solve_circles(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);
limb__Reachability fasm_planar_two_link_solve_circles_fast(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);
limb__Reachability fasm_planar_two_link_solve_circles_fma(const limb__Limb *, limb__Vec2 *, limb__Vec2 *);
#endif
