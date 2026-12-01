#pragma once

/* Hand-written solvers: asm/ik_x86_64.S or asm/ik_aarch64.S.
 * Requires the c3c-generated limb.h (limb__Limb) to be included first. */

#if defined(__x86_64__) || defined(_M_X64)
#define KINETEST_ASM_X86_64 1
void asm_planar_two_link_solve_circles(limb__Limb *limb);      /* divss + sqrtss */
void asm_planar_two_link_solve_circles_fast(limb__Limb *limb); /* rcpss/rsqrtss + Newton */
void asm_planar_two_link_solve_circles_fma(limb__Limb *limb);  /* AVX2 + FMA3: check the CPU first */
#elif defined(__aarch64__) || defined(_M_ARM64)
#define KINETEST_ASM_AARCH64 1
void asm_planar_two_link_solve_circles(limb__Limb *limb);      /* fdiv + fsqrt */
void asm_planar_two_link_solve_circles_fma(limb__Limb *limb);  /* fmadd/fmla: FMA is baseline on arm64 */
#else
#error "no hand-written asm for this architecture: build without KINETEST_ASM"
#endif
