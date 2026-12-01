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


/* ==== Factored-K solvers (same math and layout as asm/ik_x86_64.S) =====
 *   S = r + R, D = r - R, n = |u|^2, far = S^2 - n, close = n - D^2
 *   s = 0.5 / n, a = (D*S + n) s, h = sqrt((far s)(close s))
 *   midjoint = (base + a u) +- h perp(u)
 * Values stay broadcast in both lanes, so nothing between the fdiv and the
 * stores is a permute. The plain variants match the C/C3 solvers bit for
 * bit; the fma variants match the x86-64 AVX2 + FMA3 ones. */

/* K_STATUS: failure exits off the hot path: 6 invalid, 7 zero distance,
 * 8 a negative factor (w10 bit 31 = far's sign: set = too far). */
.macro K_STATUS
6:
    mov     w0, #1
    ret
7:
    mov     w0, #2
    ret
8:
    mov     w0, #3
    tbnz    w10, #31, 9f
    mov     w0, #4
9:
    ret
.endm

/* K_FLT_MAX: s16 = FLT_MAX. */
.macro K_FLT_MAX
    movz    w9, #0xffff
    movk    w9, #0x7f7f, lsl #16
    fmov    s16, w9
.endm

/* K_SIGNS: v2 = (far, ..), v6 = (close, ..) float: branch to 8 if either is
 * negative (exact zeros are +0). */
.macro K_SIGNS
    fmov    w10, s2
    fmov    w11, s6
    orr     w11, w11, w10
    tbnz    w11, #31, 8f
.endm

/* K_N: v4 = u -> v5 = (n, n), n = ux^2 + uy^2 (bit-equal lanes). */
.macro K_N
    fmul    v5.2s, v4.2s, v4.2s
    rev64   v6.2s, v5.2s
    fadd    v5.2s, v5.2s, v6.2s
.endm

/* K_ND: v4 = u -> v5 = (nd, nd) double (exact products), v16 = (n, n) float. */
.macro K_ND
    fcvtl   v5.2d, v4.2s
    fmul    v5.2d, v5.2d, v5.2d
    ext     v6.16b, v5.16b, v5.16b, #8
    fadd    v5.2d, v5.2d, v6.2d
    fcvtn   v16.2s, v5.2d
.endm

/* K_PERP: v4 = u -> v17 = perp(u) = (-uy, ux). */
.macro K_PERP
    rev64   v17.2s, v4.2s
    fneg    v18.2s, v17.2s
    mov     v17.s[0], v18.s[0]
.endm

/* K_TAIL: v2 = (far, ..), v6 = (close, ..), v5 = (n, n), v7 = (D*S + n, ..),
 * v3 = base, v4 = u; x1 pos, x2 neg (NULL skips). Returns 0. */
.macro K_TAIL
    fmov    v16.2s, #0.5
    fdiv    v16.2s, v16.2s, v5.2s       /* (s, s) */
    fmul    v7.2s, v7.2s, v16.2s        /* (a, a) */
    fmul    v2.2s, v2.2s, v16.2s
    fmul    v6.2s, v6.2s, v16.2s
    fmul    v2.2s, v2.2s, v6.2s
    fsqrt   v2.2s, v2.2s                /* (h, h) */
    fmul    v7.2s, v7.2s, v4.2s
    fadd    v7.2s, v7.2s, v3.2s         /* m = base + a*u */
    K_PERP
    fmul    v17.2s, v17.2s, v2.2s       /* h * perp(u) */
    cbz     x1, 1f
    fadd    v18.2s, v7.2s, v17.2s
    str     d18, [x1]
1:
    cbz     x2, 2f
    fsub    v19.2s, v7.2s, v17.2s
    str     d19, [x2]
2:
    mov     w0, #0
    ret
.endm

/* K_FMA_TAIL: v6 = (S, ..), v7 = (D, ..), v5 = (n, n), v3 = base, v4 = u.
 * far = S*S - n, close = n - D*D, a = (D*S + n) s, each fused. */
.macro K_FMA_TAIL
    fneg    v2.2s, v5.2s
    fmla    v2.2s, v6.2s, v6.2s         /* (far, ..) */
    mov     v1.8b, v5.8b
    fmls    v1.2s, v7.2s, v7.2s         /* (close, ..) */
    mov     v20.8b, v5.8b
    fmla    v20.2s, v7.2s, v6.2s        /* (D*S + n, ..) */
    fmov    w10, s2
    fmov    w11, s1
    orr     w11, w11, w10
    tbnz    w11, #31, 8f

    fmov    v16.2s, #0.5
    fdiv    v16.2s, v16.2s, v5.2s       /* (s, s) */
    fmul    v20.2s, v20.2s, v16.2s      /* (a, a) */
    fmul    v2.2s, v2.2s, v16.2s
    fmul    v1.2s, v1.2s, v16.2s
    fmul    v2.2s, v2.2s, v1.2s
    fsqrt   v2.2s, v2.2s                /* (h, h) */
    mov     v7.8b, v3.8b
    fmla    v7.2s, v20.2s, v4.2s        /* m = base + a*u */
    K_PERP
    cbz     x1, 1f
    mov     v18.8b, v7.8b
    fmla    v18.2s, v2.2s, v17.2s       /* m + h*perp(u) */
    str     d18, [x1]
1:
    cbz     x2, 2f
    fmls    v7.2s, v2.2s, v17.2s        /* m - h*perp(u) */
    str     d7, [x2]
2:
    mov     w0, #0
    ret
.endm

/* K_PROLOGUE: limb in x0 -> v1 = (r, R), v2 = (R, r), v3 = base, v4 = u.
 * Rejects r or R <= 0; fmin propagates NaN, and fcmp with NaN takes b.le. */
.macro K_PROLOGUE
    ldr     d1, [x0, #16]               /* (r, R) */
    rev64   v2.2s, v1.2s                /* (R, r) */
    fmin    s6, s1, s2
    fcmp    s6, #0.0
    b.le    6f
    ldr     d3, [x0]                    /* base */
    ldr     d4, [x0, #8]
    fsub    v4.2s, v4.2s, v3.2s         /* u */
.endm

/* int asm_planar_two_link_solve_circles_k(const Limb *, Vec2 *pos, Vec2 *neg) */
    .globl  SYM(asm_planar_two_link_solve_circles_k)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k):
    K_PROLOGUE
    K_N
    fadd    v6.2s, v1.2s, v2.2s         /* (S, S) */
    fsub    v1.2s, v1.2s, v2.2s         /* (D, -D) */
    fadd    s7, s6, s5                  /* S + n */
    K_FLT_MAX
    fcmp    s7, s16
    b.hi    6f                          /* > FLT_MAX or NaN: 1 */
    fcmp    s5, #0.0
    b.eq    7f
    fmul    s7, s1, s6                  /* D*S */
    dup     v7.2s, v7.s[0]
    fadd    v7.2s, v7.2s, v5.2s         /* (D*S + n, ..) */
    fmul    v2.2s, v6.2s, v6.2s         /* (S^2, ..) */
    fmul    v1.2s, v1.2s, v1.2s         /* (D^2, ..) */
    fsub    v2.2s, v2.2s, v5.2s         /* (far, ..) */
    fsub    v6.2s, v5.2s, v1.2s         /* (close, ..) */
    K_SIGNS
    K_TAIL
    K_STATUS
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k))

/* int asm_planar_two_link_solve_circles_k_dbl(const Limb *, Vec2 *pos, Vec2 *neg) */
    .globl  SYM(asm_planar_two_link_solve_circles_k_dbl)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k_dbl))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k_dbl):
    K_PROLOGUE
    K_ND                                /* v5 = (nd, nd), v16 = (n, n) */
    fadd    v21.2s, v1.2s, v2.2s        /* (S, S) float */
    fsub    v22.2s, v1.2s, v2.2s        /* D float */
    fadd    s7, s21, s16
    movz    w9, #0xffff
    movk    w9, #0x7f7f, lsl #16
    fmov    s23, w9
    fcmp    s7, s23
    b.hi    6f
    fcmp    s16, #0.0
    b.eq    7f
    fcvtl   v17.2d, v1.2s               /* (r, R) double */
    ext     v18.16b, v17.16b, v17.16b, #8 /* (R, r) */
    fadd    v19.2d, v17.2d, v18.2d      /* (S, S) exact */
    fsub    v17.2d, v17.2d, v18.2d      /* (D, -D) exact */
    zip1    v19.2d, v19.2d, v17.2d      /* (S, D) */
    fmul    v19.2d, v19.2d, v19.2d      /* (S^2, D^2) exact */
    mov     v20.16b, v5.16b
    mov     v20.d[0], v19.d[0]          /* (S^2, nd) */
    mov     v19.d[0], v5.d[0]           /* (nd, D^2) */
    fsub    v20.2d, v20.2d, v19.2d      /* (far, close) double */
    mov     w10, v20.s[1]               /* far's high word (sign bit 31) */
    mov     w11, v20.s[3]               /* close's high word */
    orr     w11, w11, w10
    tbnz    w11, #31, 8f
    fcvtn   v20.2s, v20.2d              /* (far, close) float */
    dup     v2.2s, v20.s[0]
    dup     v6.2s, v20.s[1]
    fmul    s22, s22, s21               /* D*S float */
    dup     v7.2s, v22.s[0]
    fadd    v7.2s, v7.2s, v16.2s        /* (D*S + n, ..) */
    mov     v5.8b, v16.8b               /* (n, n) float */
    K_TAIL
    K_STATUS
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
    ldr     d3, [x1]                    /* base */
    ldr     d4, [x2]
    fsub    v4.2s, v4.2s, v3.2s         /* u */
    mov     x1, x3                      /* pos */
    mov     x2, x4                      /* neg */
    K_N
    ldr     s7, [x0]
    fadd    s7, s7, s5                  /* S + n */
    K_FLT_MAX
    fcmp    s7, s16
    b.hi    6f
    fcmp    s5, #0.0
    b.eq    7f
    ldr     d1, [x0, #4]                /* (S^2, D^2) */
    dup     v2.2s, v1.s[0]
    dup     v1.2s, v1.s[1]
    fsub    v2.2s, v2.2s, v5.2s         /* (far, ..) */
    fsub    v6.2s, v5.2s, v1.2s         /* (close, ..) */
    ldr     s7, [x0, #12]
    dup     v7.2s, v7.s[0]
    fadd    v7.2s, v7.2s, v5.2s         /* ((r^2 - R^2) + n, ..) */
    K_SIGNS
    K_TAIL
    K_STATUS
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
    K_ND                                /* v5 = (nd, nd), v16 = (n, n) */
    ldr     s7, [x0, #16]
    fadd    s7, s7, s16                 /* S + n */
    movz    w9, #0xffff
    movk    w9, #0x7f7f, lsl #16
    fmov    s23, w9
    fcmp    s7, s23
    b.hi    6f
    fcmp    s16, #0.0
    b.eq    7f
    ldr     q19, [x0]                   /* (S^2, D^2) double */
    mov     v20.16b, v5.16b
    mov     v20.d[0], v19.d[0]          /* (S^2, nd) */
    mov     v19.d[0], v5.d[0]           /* (nd, D^2) */
    fsub    v20.2d, v20.2d, v19.2d      /* (far, close) */
    mov     w10, v20.s[1]               /* far's high word (sign bit 31) */
    mov     w11, v20.s[3]               /* close's high word */
    orr     w11, w11, w10
    tbnz    w11, #31, 8f
    fcvtn   v20.2s, v20.2d
    dup     v2.2s, v20.s[0]
    dup     v6.2s, v20.s[1]
    ldr     s7, [x0, #20]
    dup     v7.2s, v7.s[0]
    fadd    v7.2s, v7.2s, v16.2s        /* ((r^2 - R^2) + n, ..) */
    mov     v5.8b, v16.8b
    K_TAIL
    K_STATUS
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k_leg_dbl))

/* int asm_planar_two_link_solve_circles_k_fma(const Limb *, Vec2 *pos, Vec2 *neg) */
    .globl  SYM(asm_planar_two_link_solve_circles_k_fma)
    FUNC_TYPE(SYM(asm_planar_two_link_solve_circles_k_fma))
    .p2align 4
SYM(asm_planar_two_link_solve_circles_k_fma):
    K_PROLOGUE
    K_N
    fadd    v6.2s, v1.2s, v2.2s         /* (S, S) */
    fsub    s7, s1, s2
    dup     v7.2s, v7.s[0]              /* (D, D) */
    fadd    s1, s6, s5                  /* S + n */
    K_FLT_MAX
    fcmp    s1, s16
    b.hi    6f
    fcmp    s5, #0.0
    b.eq    7f
    K_FMA_TAIL
    K_STATUS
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
    ldr     d3, [x1]
    ldr     d4, [x2]
    fsub    v4.2s, v4.2s, v3.2s         /* u */
    mov     x1, x3
    mov     x2, x4
    K_N
    ld1r    {v6.2s}, [x0]               /* (S, S) */
    add     x9, x0, #16
    ld1r    {v7.2s}, [x9]               /* (D, D) */
    fadd    s1, s6, s5                  /* S + n */
    K_FLT_MAX
    fcmp    s1, s16
    b.hi    6f
    fcmp    s5, #0.0
    b.eq    7f
    K_FMA_TAIL
    K_STATUS
    FUNC_SIZE(SYM(asm_planar_two_link_solve_circles_k_leg_fma))

#if defined(__ELF__)
    .section .note.GNU-stack, "", %progbits
#endif
