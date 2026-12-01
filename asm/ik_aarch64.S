/* Hand-written arm64 (AArch64) circle-intersection solvers: the same two
 * algorithms as asm/ik_x86_64.S, for Apple Silicon macOS, Linux arm64 and
 * Windows on arm. Same API and reachability rules (see that file):
 *
 *   int fn(const Limb *limb, Vec2 *midjoint_pos, Vec2 *midjoint_neg)
 *   Limb (read-only): offset 0 base, 8 end_effector, 16 r, 20 rr
 *   returns 0 ok, 1 invalid, 2 zero dist, 3 too far, 4 too close; writes the
 *   non-NULL midjoint outputs only when reachable
 *
 *   a = ((r - R)(r + R) + n) / (2n),  h = sqrt(max(r^2/n - a^2, 0))
 *   midjoint_pos/neg = base + a*u +/- h*perp(u),  perp(u) = (-u.y, u.x)
 *
 * asm_planar_two_link_solve_circles      separate fmul/fadd, like the SSE2 one
 * asm_planar_two_link_solve_circles_fma  fused ops in the same places as the
 *                                        AVX2 + FMA3 x86-64 variant
 *
 * Arguments arrive in x0, x1, x2 and the status returns in w0 (AAPCS64,
 * Apple and Windows arm64 alike). Only v0-v7 and v16-v31 are used, so the
 * callee-saved v8-v15 are never touched.
 * After fcmp, "le" and "hi" are also taken for unordered (NaN) operands.
 */
#if defined(__APPLE__)
#  define SYM(name) _##name
#  define FUNC_TYPE(name)
#  define FUNC_SIZE(name)
#elif defined(_WIN32)
#  define SYM(name) name
#  define FUNC_TYPE(name) .def name; .scl 2; .type 32; .endef
#  define FUNC_SIZE(name)
#else
#  define SYM(name) name
#  define FUNC_TYPE(name) .type name, %function
#  define FUNC_SIZE(name) .size name, . - name
#endif

    .text

/* Reachability checks. On success: s1 = r, s2 = R, d3 = base, d4 = u,
 * s5 = n, s0 = 0, s16 = FLT_MAX; on failure jumps to \fail with the status
 * already in w9. */
.macro CHECK_REACHABILITY fail
    ldp     s1, s2, [x0, #16]           /* r, R */
    movi    d0, #0
    mov     w9, #1
    fcmp    s1, #0.0
    b.le    \fail                       /* r <= 0 or NaN */
    fcmp    s2, #0.0
    b.le    \fail                       /* R <= 0 or NaN */

    ldr     d3, [x0]                    /* base (x, y) */
    ldr     d4, [x0, #8]                /* end effector */
    fsub    v4.2s, v4.2s, v3.2s         /* u = end - base */
    fmul    v5.2s, v4.2s, v4.2s         /* (ux^2, uy^2) */
    faddp   s5, v5.2s                   /* n = ux^2 + uy^2 (not fused) */

    /* With r, R > 0, r + R + n is finite exactly when all three are: one
     * check for inf lengths and a NaN/inf/overflowing n. */
    movz    w10, #0xffff
    movk    w10, #0x7f7f, lsl #16
    fmov    s16, w10                    /* FLT_MAX */
    fadd    s6, s1, s2                  /* r + R */
    fadd    s7, s6, s5
    fcmp    s7, s16
    b.hi    \fail                       /* > FLT_MAX or NaN: status 1 */

    mov     w9, #2
    fcmp    s5, #0.0
    b.eq    \fail                       /* n == 0 */
    mov     w9, #3
    fmul    s7, s6, s6                  /* (r + R)^2 */
    fcmp    s5, s7
    b.gt    \fail                       /* n > (r + R)^2 */
    mov     w9, #4
    fsub    s17, s1, s2                 /* r - R */
    fmul    s7, s17, s17                /* (r - R)^2 */
    fcmp    s5, s7
    b.mi    \fail                       /* n < (r - R)^2 */
.endm

/* int asm_planar_two_link_solve_circles(const Limb *, Vec2 *pos, Vec2 *neg) */
    .globl  SYM(asm_planar_two_link_solve_circles)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles))
    .p2align 4
SYM(asm_planar_two_link_solve_circles):
    CHECK_REACHABILITY 9f
    fmul    s17, s17, s6                /* (r - R)(r + R) */
    fadd    s17, s17, s5                /* + n */
    fmov    s20, #1.0
    fdiv    s20, s20, s5                /* inv_n */
    fmul    s17, s17, s20
    fmov    s21, #0.5
    fmul    s17, s17, s21               /* a */
    fmul    s1, s1, s1                  /* r^2 */
    fmul    s1, s1, s20                 /* r^2 / n */
    fmul    s22, s17, s17               /* a^2 */
    fsub    s1, s1, s22                 /* h^2 */
    fmaxnm  s1, s1, s0                  /* clamp at 0 (NaN -> 0, like maxss) */
    fsqrt   s1, s1                      /* h */

    rev64   v23.2s, v4.2s               /* (uy, ux) */
    fneg    v24.2s, v23.2s
    mov     v23.s[0], v24.s[0]          /* perp(u) = (-uy, ux) */
    dup     v17.2s, v17.s[0]
    dup     v1.2s, v1.s[0]
    fmul    v17.2s, v17.2s, v4.2s       /* a * u */
    fmul    v1.2s, v1.2s, v23.2s        /* h * perp(u) */
    cbz     x1, 1f
    fadd    v25.2s, v17.2s, v1.2s
    fadd    v25.2s, v25.2s, v3.2s       /* base + a*u + h*perp(u) */
    str     d25, [x1]
1:
    cbz     x2, 2f
    fsub    v26.2s, v17.2s, v1.2s
    fadd    v26.2s, v26.2s, v3.2s       /* base + a*u - h*perp(u) */
    str     d26, [x2]
2:
    mov     w0, #0
    ret
9:
    mov     w0, w9
    ret
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles))

/* int asm_planar_two_link_solve_circles_fma(const Limb *, Vec2 *pos, Vec2 *neg) */
    .globl  SYM(asm_planar_two_link_solve_circles_fma)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_fma))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_fma):
    CHECK_REACHABILITY 9f
    fmov    s20, #1.0
    fdiv    s20, s20, s5                /* inv_n */
    fmadd   s17, s17, s6, s5            /* (r - R)(r + R) + n, one rounding */
    fmul    s17, s17, s20
    fmov    s21, #0.5
    fmul    s17, s17, s21               /* a */
    fmul    s1, s1, s1                  /* r^2 */
    fmul    s22, s17, s17               /* a^2 */
    fnmsub  s1, s1, s20, s22            /* h^2 = r^2 * inv_n - a^2 */
    fmaxnm  s1, s1, s0
    fsqrt   s1, s1                      /* h */

    rev64   v23.2s, v4.2s
    fneg    v24.2s, v23.2s
    mov     v23.s[0], v24.s[0]          /* perp(u) */
    mov     v25.8b, v3.8b               /* base */
    fmla    v25.2s, v4.2s, v17.s[0]     /* base + a*u */
    cbz     x1, 1f
    mov     v26.8b, v25.8b
    fmla    v26.2s, v23.2s, v1.s[0]     /* + h*perp(u) */
    str     d26, [x1]
1:
    cbz     x2, 2f
    fmls    v25.2s, v23.2s, v1.s[0]     /* - h*perp(u) */
    str     d25, [x2]
2:
    mov     w0, #0
    ret
9:
    mov     w0, w9
    ret
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_fma))

#if defined(__ELF__)
    .section .note.GNU-stack, "", %progbits
#endif
