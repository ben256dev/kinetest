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


/* ==== Factored-K solvers (same math as asm/ik_x86_64.S) ================
 *   S = r + R, D = r - R, n = |u|^2, far = S^2 - n, close = n - D^2
 *   s = 0.5 / n, a = (D*S + n) s, h = sqrt((far s)(close s))
 *   midjoint = (base + a u) +- h perp(u)
 * Unlike x86-64, the core is scalar: arm64 multiplies a vector by one lane
 * (fmul v.2s, v.2s, v.s[0]), so nothing needs broadcasting, and scalar
 * fdiv/fsqrt and fcmp branches are cheaper than their vector forms (a
 * broadcast-lane version of this file measured ~0.4 ns slower than C3 on
 * Neoverse). The plain variants match the C/C3 solvers bit for bit; the
 * fma variants match the x86-64 AVX2 + FMA3 ones. */

/* K_FAIL: status exits. */
.macro K_FAIL
6:
    mov     w0, #1
    ret
7:
    mov     w0, #2
    ret
8:
    mov     w0, #3
    ret
9:
    mov     w0, #4
    ret
.endm

/* K_CHECK_N: s5 = n, s6 = S (float), s16/s17 scratch. Status 1 if S + n is
 * not <= FLT_MAX (inf/NaN length, n inf/NaN), 2 if n == 0. */
.macro K_CHECK_N
    fadd    s16, s6, s5
    mov     w9, #0x7f7fffff
    fmov    s17, w9
    fcmp    s16, s17
    b.hi    6f                          /* > FLT_MAX or unordered */
    fcmp    s5, #0.0
    b.eq    7f
.endm

/* K_STORE: s7 = a, s16 = h, v3 = base, v4 = u; x1 pos, x2 neg. Plain
 * multiply-then-add, as in C. Returns 0. */
.macro K_STORE
    fneg    v18.2s, v4.2s
    ext     v18.8b, v18.8b, v4.8b, #4   /* perp(u) = (-uy, ux) */
    fmul    v19.2s, v4.2s, v7.s[0]
    fadd    v19.2s, v19.2s, v3.2s       /* m = base + a*u */
    fmul    v18.2s, v18.2s, v16.s[0]    /* h * perp(u) */
    cbz     x1, 1f
    fadd    v20.2s, v19.2s, v18.2s
    str     d20, [x1]
1:
    cbz     x2, 2f
    fsub    v19.2s, v19.2s, v18.2s
    str     d19, [x2]
2:
    mov     w0, #0
    ret
.endm

/* K_SOLVE: s16 = far, s17 = close (both >= 0), s5 = n, s7 = D*S + n.
 * Leaves s7 = a, s16 = h. */
.macro K_SOLVE
    fmov    s18, #0.5
    fdiv    s18, s18, s5                /* s */
    fmul    s7, s7, s18                 /* a */
    fmul    s16, s16, s18
    fmul    s17, s17, s18
    fmul    s16, s16, s17
    fsqrt   s16, s16                    /* h */
.endm

/* K_FMA: s6 = S, s7 = D, s5 = n -> far/close (fused, sign-checked), then
 * a and h, then fused stores; returns 0. */
.macro K_FMA
    fnmsub  s16, s6, s6, s5             /* far = S*S - n, one rounding */
    fcmp    s16, #0.0
    b.mi    8f
    fmsub   s17, s7, s7, s5             /* close = n - D*D */
    fcmp    s17, #0.0
    b.mi    9f
    fmadd   s7, s7, s6, s5              /* D*S + n */
    K_SOLVE
    fneg    v18.2s, v4.2s
    ext     v18.8b, v18.8b, v4.8b, #4   /* perp(u) */
    mov     v19.8b, v3.8b
    fmla    v19.2s, v4.2s, v7.s[0]      /* m = base + a*u, fused */
    cbz     x1, 1f
    mov     v20.8b, v19.8b
    fmla    v20.2s, v18.2s, v16.s[0]    /* m + h*perp(u) */
    str     d20, [x1]
1:
    cbz     x2, 2f
    fmls    v19.2s, v18.2s, v16.s[0]    /* m - h*perp(u) */
    str     d19, [x2]
2:
    mov     w0, #0
    ret
.endm

/* K_LIMB: x0 = Limb -> s1 = r, s2 = R (status 1 unless both > 0: fmin
 * propagates NaN and fcmp-unordered takes b.le), v3 = base, v4 = u,
 * s5 = n (= ux^2 + uy^2, faddp adds lane 0 + lane 1). */
.macro K_LIMB
    ldp     s1, s2, [x0, #16]           /* r, R */
    fmin    s6, s1, s2
    fcmp    s6, #0.0
    b.le    6f
    ldp     d3, d4, [x0]                /* base, end effector */
    fsub    v4.2s, v4.2s, v3.2s         /* u */
    fmul    v5.2s, v4.2s, v4.2s
    faddp   s5, v5.2s                   /* n */
.endm

/* K_LEG_UV: x1 base, x2 end -> v3 = base, v4 = u, s5 = n; then x1 = pos,
 * x2 = neg (from x3, x4). */
.macro K_LEG_UV
    ldr     d3, [x1]
    ldr     d4, [x2]
    fsub    v4.2s, v4.2s, v3.2s
    mov     x1, x3
    mov     x2, x4
    fmul    v5.2s, v4.2s, v4.2s
    faddp   s5, v5.2s
.endm

/* int asm_planar_two_link_solve_circles_k(const Limb *, Vec2 *pos, Vec2 *neg) */
    .globl  SYM(asm_planar_two_link_solve_circles_k)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k):
    K_LIMB
    fadd    s6, s1, s2                  /* S */
    fsub    s7, s1, s2                  /* D */
    K_CHECK_N
    fmul    s16, s6, s6
    fsub    s16, s16, s5                /* far */
    fcmp    s16, #0.0
    b.mi    8f
    fmul    s17, s7, s7
    fsub    s17, s5, s17                /* close */
    fcmp    s17, #0.0
    b.mi    9f
    fmul    s7, s7, s6
    fadd    s7, s7, s5                  /* D*S + n */
    K_SOLVE
    K_STORE
    K_FAIL
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k))

/* int asm_planar_two_link_solve_circles_k_dbl(const Limb *, Vec2 *pos, Vec2 *neg)
 * far and close in double (exact products and r +- R, one rounding each). */
    .globl  SYM(asm_planar_two_link_solve_circles_k_dbl)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k_dbl))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k_dbl):
    ldp     s1, s2, [x0, #16]
    fmin    s6, s1, s2
    fcmp    s6, #0.0
    b.le    6f
    ldp     d3, d4, [x0]
    fsub    v4.2s, v4.2s, v3.2s         /* u */
    fcvtl   v21.2d, v4.2s
    fmul    v21.2d, v21.2d, v21.2d
    faddp   d21, v21.2d                 /* nd */
    fcvt    s5, d21                     /* n = (float)nd */
    fadd    s6, s1, s2                  /* S float */
    fsub    s7, s1, s2                  /* D float */
    K_CHECK_N
    fcvt    d22, s1
    fcvt    d23, s2
    fadd    d24, d22, d23               /* S exact */
    fsub    d25, d22, d23               /* D exact */
    fmul    d24, d24, d24
    fsub    d24, d24, d21               /* far */
    fcmp    d24, #0.0
    b.mi    8f
    fmul    d25, d25, d25
    fsub    d25, d21, d25               /* close */
    fcmp    d25, #0.0
    b.mi    9f
    fcvt    s16, d24
    fcvt    s17, d25
    fmul    s7, s7, s6
    fadd    s7, s7, s5                  /* D*S + n (float) */
    K_SOLVE
    K_STORE
    K_FAIL
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k_dbl))

/* int asm_planar_two_link_solve_circles_k_leg(const Leg *, const Vec2 *base,
 *     const Vec2 *end_effector, Vec2 *pos, Vec2 *neg)
 * Leg: 0 radii_sum, 4 sum_sq, 8 diff_sq, 12 rr_diff, 16 radii_diff, 20 valid. */
    .globl  SYM(asm_planar_two_link_solve_circles_k_leg)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k_leg))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k_leg):
    ldrb    w9, [x0, #20]
    cbz     w9, 6f
    K_LEG_UV
    ldr     s6, [x0]                    /* S */
    K_CHECK_N
    ldp     s16, s17, [x0, #4]          /* S^2, D^2 */
    fsub    s16, s16, s5                /* far */
    fcmp    s16, #0.0
    b.mi    8f
    fsub    s17, s5, s17                /* close */
    fcmp    s17, #0.0
    b.mi    9f
    ldr     s7, [x0, #12]
    fadd    s7, s7, s5                  /* (r^2 - R^2) + n */
    K_SOLVE
    K_STORE
    K_FAIL
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k_leg))

/* int asm_planar_two_link_solve_circles_k_leg_dbl(const LegDbl *, const Vec2 *base,
 *     const Vec2 *end_effector, Vec2 *pos, Vec2 *neg)
 * LegDbl: 0 sum_sq (double), 8 diff_sq, 16 radii_sum, 20 rr_diff, 24 valid. */
    .globl  SYM(asm_planar_two_link_solve_circles_k_leg_dbl)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k_leg_dbl))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k_leg_dbl):
    ldrb    w9, [x0, #24]
    cbz     w9, 6f
    ldr     d3, [x1]
    ldr     d4, [x2]
    fsub    v4.2s, v4.2s, v3.2s         /* u */
    mov     x1, x3
    mov     x2, x4
    fcvtl   v21.2d, v4.2s
    fmul    v21.2d, v21.2d, v21.2d
    faddp   d21, v21.2d                 /* nd */
    fcvt    s5, d21                     /* n */
    ldr     s6, [x0, #16]               /* S */
    K_CHECK_N
    ldp     d24, d25, [x0]              /* S^2, D^2 */
    fsub    d24, d24, d21               /* far */
    fcmp    d24, #0.0
    b.mi    8f
    fsub    d25, d21, d25               /* close */
    fcmp    d25, #0.0
    b.mi    9f
    fcvt    s16, d24
    fcvt    s17, d25
    ldr     s7, [x0, #20]
    fadd    s7, s7, s5                  /* (r^2 - R^2) + n */
    K_SOLVE
    K_STORE
    K_FAIL
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k_leg_dbl))

/* int asm_planar_two_link_solve_circles_k_fma(const Limb *, Vec2 *pos, Vec2 *neg) */
    .globl  SYM(asm_planar_two_link_solve_circles_k_fma)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k_fma))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k_fma):
    K_LIMB
    fadd    s6, s1, s2                  /* S */
    fsub    s7, s1, s2                  /* D */
    K_CHECK_N
    K_FMA
    K_FAIL
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k_fma))

/* int asm_planar_two_link_solve_circles_k_leg_fma(const Leg *, const Vec2 *base,
 *     const Vec2 *end_effector, Vec2 *pos, Vec2 *neg)
 * Uses radii_sum and radii_diff: bit-identical to the k_fma variant. */
    .globl  SYM(asm_planar_two_link_solve_circles_k_leg_fma)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k_leg_fma))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k_leg_fma):
    ldrb    w9, [x0, #20]
    cbz     w9, 6f
    K_LEG_UV
    ldr     s6, [x0]                    /* S */
    ldr     s7, [x0, #16]               /* D */
    K_CHECK_N
    K_FMA
    K_FAIL
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k_leg_fma))

#if defined(__ELF__)
    .section .note.GNU-stack, "", %progbits
#endif
