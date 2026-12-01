/* Hand-written x86-64 circle-intersection solvers (SSE2; the fma variant
 * needs AVX2 + FMA3). Builds for Linux (ELF, SysV ABI), macOS (Mach-O, SysV
 * ABI) and Windows (COFF, Microsoft x64 ABI) from this one file.
 *
 * Same API as the C and C3 solvers:
 *
 *   int fn(const Limb *limb, Vec2 *midjoint_pos, Vec2 *midjoint_neg)
 *
 * returns the reachability (0 reachable, 1 invalid, 2 zero distance, 3 too
 * far, 4 too close) and, only when reachable, writes each midjoint solution
 * whose pointer is not NULL. Limb is read-only (C3 `Limb`, C `limb__Limb`):
 *
 *   offset  0  base          float x, y
 *   offset  8  end_effector  float x, y
 *   offset 16  r             float
 *   offset 20  rr            float
 *
 * The reachability checks match Limb.check_reachability exactly. The solve
 * avoids d = sqrt(n) entirely:
 *
 *   a = ((r - R)(r + R) + n) / (2n)   (= x/d in the original)
 *   h = sqrt(r^2/n - a^2)             (= y/d in the original)
 *   midjoint_pos = base + a*u + h*perp(u),  perp(u) = (-u.y, u.x)
 *   midjoint_neg = base + a*u - h*perp(u)   (the mirror solution)
 *
 * so the exact variant needs one divide and one sqrt instead of two of each,
 * and the fast variant replaces those with rcpss/rsqrtss + one Newton step.
 * h^2 is clamped at 0, so rounding at the reach boundary gives a straight
 * limb instead of NaN.
 */
/* ---- Platform layer -------------------------------------------------
 * The bodies are written for the SysV ABI (arguments in rdi, rsi, rdx; all
 * xmm registers caller-saved). On Windows the arguments arrive in rcx, rdx,
 * r8, and rdi, rsi and xmm6-xmm15 are callee-saved, so FUNC_BEGIN saves rdi,
 * rsi and the xmm registers a function uses (with SEH unwind info), moves the
 * arguments into the SysV registers, and EPILOGUE restores everything. */
#if defined(__APPLE__)
#  define SYM(name) _##name
#  define RODATA .section __TEXT,__const
#elif defined(_WIN32)
#  define SYM(name) name
#  define RODATA .section .rdata,"dr"
#else
#  define SYM(name) name
#  define RODATA .section .rodata
#endif

    .intel_syntax noprefix

/* FUNC_BEGIN name, nxmm: nxmm = how many of xmm6.. the body clobbers. */
.macro FUNC_BEGIN name, nxmm
    .globl  \name
#if defined(_WIN32)
    .def    \name; .scl 2; .type 32; .endef
#elif !defined(__APPLE__)
    .type   \name, @function
#endif
    .p2align 4
\name:
#if defined(_WIN32)
    .seh_proc \name
    push    rdi
    .seh_pushreg rdi
    push    rsi
    .seh_pushreg rsi
    sub     rsp, 16 * \nxmm + 8             /* re-aligns rsp to 16 bytes */
    .seh_stackalloc 16 * \nxmm + 8
    .if \nxmm > 0
    movaps  xmmword ptr [rsp + 0], xmm6
    .seh_savexmm xmm6, 0
    .endif
    .if \nxmm > 1
    movaps  xmmword ptr [rsp + 16], xmm7
    .seh_savexmm xmm7, 16
    .endif
    .if \nxmm > 2
    movaps  xmmword ptr [rsp + 32], xmm8
    .seh_savexmm xmm8, 32
    .endif
    .if \nxmm > 3
    movaps  xmmword ptr [rsp + 48], xmm9
    .seh_savexmm xmm9, 48
    .endif
    .if \nxmm > 4
    movaps  xmmword ptr [rsp + 64], xmm10
    .seh_savexmm xmm10, 64
    .endif
    .seh_endprologue
    mov     rdi, rcx
    mov     rsi, rdx
    mov     rdx, r8
#endif
.endm

.macro EPILOGUE nxmm
#if defined(_WIN32)
    .if \nxmm > 0
    movaps  xmm6, xmmword ptr [rsp + 0]
    .endif
    .if \nxmm > 1
    movaps  xmm7, xmmword ptr [rsp + 16]
    .endif
    .if \nxmm > 2
    movaps  xmm8, xmmword ptr [rsp + 32]
    .endif
    .if \nxmm > 3
    movaps  xmm9, xmmword ptr [rsp + 48]
    .endif
    .if \nxmm > 4
    movaps  xmm10, xmmword ptr [rsp + 64]
    .endif
    add     rsp, 16 * \nxmm + 8
    pop     rsi
    pop     rdi
#endif
    ret
.endm

.macro FUNC_END name
#if defined(_WIN32)
    .seh_endproc
#elif !defined(__APPLE__)
    .size   \name, . - \name
#endif
.endm

    RODATA
    .p2align 4
sign_x:                         /* flips the sign of lane 0 only */
    .long 0x80000000, 0, 0, 0
half4:      .float 0.5, 0.5, 0.5, 0.5
one:        .float 1.0
two:        .float 2.0
half:       .float 0.5
three_half: .float 1.5
tiny:       .float 1.0e-30
flt_max:    .long 0x7f7fffff            /* largest finite float */
zero:       .float 0.0

    .text

/* Shared prologue: reachability checks.
 * On exit (reachable): xmm0 = 0, xmm1 = r, xmm2 = R, xmm3 = base,
 *                      xmm4 = u, xmm5 = n. On failure jumps to \fail.
 * Invalid (1) unless 0 < r, R <= FLT_MAX and |u|^2 <= FLT_MAX. ucomiss sets
 * CF=ZF=PF=1 for NaN, so the jbe/jb branches below reject NaN as well.
 * The three upper bounds share one branch: with r, R > 0, r + R + n is
 * finite exactly when all three are (and NaN propagates through the adds).
 * Same check as the C, C3 and arm64 solvers. */
.macro CHECK_REACHABILITY fail
    movss   xmm1, dword ptr [rdi + 16]      /* r */
    movss   xmm2, dword ptr [rdi + 20]      /* R */
    movss   xmm7, dword ptr [rip + flt_max]
    xorps   xmm0, xmm0
    mov     eax, 1
    ucomiss xmm1, xmm0
    jbe     \fail                           /* r <= 0 or NaN */
    ucomiss xmm2, xmm0
    jbe     \fail                           /* R <= 0 or NaN */

    movsd   xmm3, qword ptr [rdi]           /* base (x, y, 0, 0) */
    movsd   xmm4, qword ptr [rdi + 8]       /* end effector */
    subps   xmm4, xmm3                      /* u = end - base */
    movaps  xmm5, xmm4
    mulps   xmm5, xmm5                      /* (ux^2, uy^2, 0, 0) */
    pshufd  xmm6, xmm5, 0x55                /* uy^2 */
    addss   xmm5, xmm6                      /* n = ux^2 + uy^2 */
    movaps  xmm6, xmm1
    addss   xmm6, xmm2                      /* r + R */
    addss   xmm6, xmm5                      /* r + R + n, NaN if n is */
    ucomiss xmm7, xmm6
    jb      \fail                           /* inf length, n inf or NaN */

    mov     eax, 2
    ucomiss xmm5, xmm0                      /* n == 0 ? (n is finite here) */
    je      \fail
    movaps  xmm6, xmm1
    addss   xmm6, xmm2
    mulss   xmm6, xmm6                      /* (r + R)^2 */
    mov     eax, 3
    ucomiss xmm5, xmm6                      /* n > (r + R)^2 ? */
    ja      \fail

    movaps  xmm6, xmm1
    subss   xmm6, xmm2
    mulss   xmm6, xmm6                      /* (r - R)^2, sign irrelevant */
    mov     eax, 4
    ucomiss xmm6, xmm5                      /* n < (r - R)^2 ? */
    ja      \fail
.endm

/* Shared epilogue: xmm6 = a, xmm1 = h, xmm3 = base, xmm4 = u. Writes the
 * requested solutions (rsi: positive, rdx: negative; NULL skips one) and
 * returns 0 (reachable). */
.macro STORE_MIDJOINTS nxmm
    pshufd  xmm2, xmm4, 0xE1                /* (uy, ux) */
    xorps   xmm2, xmmword ptr [rip + sign_x] /* perp(u) = (-uy, ux) */
    shufps  xmm6, xmm6, 0                   /* broadcast a */
    shufps  xmm1, xmm1, 0                   /* broadcast h */
    mulps   xmm6, xmm4                      /* a * u */
    mulps   xmm1, xmm2                      /* h * perp(u) */
    test    rsi, rsi
    jz      1f
    movaps  xmm0, xmm6
    addps   xmm0, xmm1
    addps   xmm0, xmm3                      /* base + a*u + h*perp(u) */
    movlps  qword ptr [rsi], xmm0
1:
    test    rdx, rdx
    jz      2f
    subps   xmm6, xmm1
    addps   xmm6, xmm3                      /* base + a*u - h*perp(u) */
    movlps  qword ptr [rdx], xmm6
2:
    xor     eax, eax
    EPILOGUE \nxmm
.endm

/* int asm_planar_two_link_solve_circles(const Limb *, Vec2 *pos, Vec2 *neg)
 * One divss + one sqrtss, IEEE-exact operations. */
    FUNC_BEGIN SYM(asm_planar_two_link_solve_circles), 2
    CHECK_REACHABILITY 9f

    /* (r - R)(r + R) + n instead of n + r^2 - R^2: exact cancellation when
     * r ~= R, so a small n is not rounded away against a large r^2. */
    movaps  xmm6, xmm1
    subss   xmm6, xmm2                      /* r - R */
    addss   xmm2, xmm1                      /* r + R (R no longer needed) */
    mulss   xmm6, xmm2
    addss   xmm6, xmm5                      /* (r - R)(r + R) + n */
    mulss   xmm1, xmm1                      /* r^2 */
    movss   xmm7, dword ptr [rip + one]
    divss   xmm7, xmm5                      /* inv_n = 1 / n */
    mulss   xmm6, xmm7
    mulss   xmm6, dword ptr [rip + half]    /* a */

    mulss   xmm1, xmm7                      /* r^2 / n */
    movaps  xmm2, xmm6
    mulss   xmm2, xmm2                      /* a^2 */
    subss   xmm1, xmm2                      /* h^2 */
    maxss   xmm1, xmm0                      /* clamp at 0 */
    sqrtss  xmm1, xmm1                      /* h */

    STORE_MIDJOINTS 2
9:
    EPILOGUE 2                       /* eax = status */
    FUNC_END SYM(asm_planar_two_link_solve_circles)

/* int asm_planar_two_link_solve_circles_fast(const Limb *, Vec2 *pos, Vec2 *neg)
 * No divide or sqrt: rcpss / rsqrtss (12-bit estimates) refined by one
 * Newton-Raphson step each (~22-23 bits, close to full float precision). */
    FUNC_BEGIN SYM(asm_planar_two_link_solve_circles_fast), 5
    CHECK_REACHABILITY 9f

    movaps  xmm6, xmm1
    subss   xmm6, xmm2                      /* r - R */
    addss   xmm2, xmm1                      /* r + R */
    mulss   xmm6, xmm2
    addss   xmm6, xmm5                      /* (r - R)(r + R) + n */
    mulss   xmm1, xmm1                      /* r^2 */

    /* rcpss/rsqrtss only write lane 0, so they would depend on the old
     * xmm7 (last written by the previous call) and chain every call into
     * one long serial dependency (~13.7 ns vs ~3 ns measured). xorps
     * breaks that false dependency. */
    xorps   xmm7, xmm7
    rcpss   xmm7, xmm5                      /* x0 ~ 1/n */
    movaps  xmm8, xmm5
    mulss   xmm8, xmm7                      /* n * x0 */
    movss   xmm9, dword ptr [rip + two]
    subss   xmm9, xmm8                      /* 2 - n*x0 */
    mulss   xmm7, xmm9                      /* inv_n = x0 * (2 - n*x0) */

    mulss   xmm6, xmm7
    mulss   xmm6, dword ptr [rip + half]    /* a */

    mulss   xmm1, xmm7                      /* r^2 / n */
    movaps  xmm2, xmm6
    mulss   xmm2, xmm2                      /* a^2 */
    subss   xmm1, xmm2                      /* h^2 */
    maxss   xmm1, xmm0                      /* clamp at 0 */

    /* h = h^2 * rsqrt(h^2); estimate taken on max(h^2, tiny) so h^2 == 0
     * gives 0 * finite = 0 instead of 0 * inf = NaN. */
    movaps  xmm8, xmm1
    maxss   xmm8, dword ptr [rip + tiny]
    xorps   xmm7, xmm7
    rsqrtss xmm7, xmm8                      /* y0 ~ 1/sqrt(h^2) */
    movaps  xmm9, xmm7
    mulss   xmm9, xmm7                      /* y0^2 */
    mulss   xmm9, xmm8                      /* h^2 * y0^2 */
    mulss   xmm9, dword ptr [rip + half]    /* 0.5 * h^2 * y0^2 */
    movss   xmm10, dword ptr [rip + three_half]
    subss   xmm10, xmm9                     /* 1.5 - ... */
    mulss   xmm7, xmm10                     /* y1 */
    mulss   xmm1, xmm7                      /* h */

    STORE_MIDJOINTS 5
9:
    EPILOGUE 5                       /* eax = status */
    FUNC_END SYM(asm_planar_two_link_solve_circles_fast)

/* int asm_planar_two_link_solve_circles_fma(const Limb *, Vec2 *pos, Vec2 *neg)
 * Same algorithm as the exact variant, VEX-encoded with FMA3 (needs a CPU
 * with AVX2 + FMA; callers must check). Fused multiply-adds round once, so n
 * and the result can differ from the SSE version in the last bit. */
    FUNC_BEGIN SYM(asm_planar_two_link_solve_circles_fma), 3
    vmovss  xmm1, dword ptr [rdi + 16]      /* r */
    vmovss  xmm2, dword ptr [rdi + 20]      /* R */
    vmovss  xmm7, dword ptr [rip + flt_max]
    vxorps  xmm0, xmm0, xmm0
    mov     eax, 1
    vucomiss xmm1, xmm0
    jbe     9f                              /* r <= 0 or NaN */
    vucomiss xmm2, xmm0
    jbe     9f                              /* R <= 0 or NaN */

    vmovsd  xmm3, qword ptr [rdi]           /* base */
    vmovsd  xmm4, qword ptr [rdi + 8]       /* end effector */
    vsubps  xmm4, xmm4, xmm3                /* u */
    /* n is deliberately not fused: rounding it the same way as the other
     * solvers keeps reachability decisions identical at the boundaries. */
    vmulps  xmm5, xmm4, xmm4                /* (ux^2, uy^2) */
    vmovshdup xmm6, xmm5
    vaddss  xmm5, xmm5, xmm6                /* n = ux^2 + uy^2 */
    vaddss  xmm6, xmm1, xmm2                /* r + R */
    vaddss  xmm6, xmm6, xmm5                /* r + R + n, NaN if n is */
    vucomiss xmm7, xmm6
    jb      9f                              /* inf length, n inf or NaN */

    mov     eax, 2
    vucomiss xmm5, xmm0                     /* n == 0 ? (n is finite here) */
    je      9f
    vaddss  xmm6, xmm1, xmm2
    vmulss  xmm6, xmm6, xmm6                /* (r + R)^2 */
    mov     eax, 3
    vucomiss xmm5, xmm6                     /* n > (r + R)^2 ? */
    ja      9f
    vsubss  xmm6, xmm1, xmm2
    vmulss  xmm6, xmm6, xmm6                /* (r - R)^2 */
    mov     eax, 4
    vucomiss xmm6, xmm5                     /* n < (r - R)^2 ? */
    ja      9f

    vmovss  xmm7, dword ptr [rip + one]
    vdivss  xmm7, xmm7, xmm5                /* inv_n */
    /* Fusing r*r and R*R separately rounds them asymmetrically, so r == R
     * would not cancel. (r - R)(r + R) + n cancels exactly. */
    vsubss  xmm6, xmm1, xmm2                /* r - R */
    vaddss  xmm8, xmm1, xmm2                /* r + R */
    vfmadd213ss xmm6, xmm8, xmm5            /* (r - R)(r + R) + n */
    vmulss  xmm5, xmm6, xmm7
    vmulss  xmm6, xmm5, dword ptr [rip + half] /* a */
    vmulss  xmm1, xmm1, xmm1                /* r^2 */
    vmulss  xmm2, xmm6, xmm6                /* a^2 */
    vfmsub231ss xmm2, xmm7, xmm1            /* h^2 = r^2 * inv_n - a^2 */
    vmaxss  xmm2, xmm2, xmm0                /* clamp at 0 */
    vsqrtss xmm2, xmm2, xmm2                /* h */

    vpermilps xmm1, xmm4, 0xE1              /* (uy, ux) */
    vxorps  xmm1, xmm1, xmmword ptr [rip + sign_x] /* perp(u) */
    vbroadcastss xmm6, xmm6                 /* a */
    vbroadcastss xmm2, xmm2                 /* h */
    vfmadd213ps xmm6, xmm4, xmm3            /* base + a*u */
    test    rsi, rsi
    jz      1f
    vmovaps xmm0, xmm6
    vfmadd231ps xmm0, xmm2, xmm1            /* + h*perp(u) */
    vmovlps qword ptr [rsi], xmm0
1:
    test    rdx, rdx
    jz      2f
    vfnmadd231ps xmm6, xmm2, xmm1           /* - h*perp(u) */
    vmovlps qword ptr [rdx], xmm6
2:
    xor     eax, eax
    EPILOGUE 3
9:
    EPILOGUE 3                       /* eax = status */
    FUNC_END SYM(asm_planar_two_link_solve_circles_fma)


/* ==== Factored-K solvers ==============================================
 *
 *   S = r + R, D = r - R, n = |u|^2
 *   far = S^2 - n (< 0: too far), close = n - D^2 (< 0: too close)
 *   s = 0.5 / n,  a = (D*S + n) * s,  h = sqrt((far*s) * (close*s))
 *   midjoint = (base + a*u) +- h*perp(u)
 *
 * The reach checks ARE the two factors of K = far * close: (far, close) is
 * formed with one subps and both signs tested with one movmskps branch; a
 * cold path picks status 3 or 4. Both factors are >= 0 past that branch, so
 * no clamp before the sqrt. Scaling each factor by s before multiplying
 * keeps K (~4 r^2 R^2) from overflowing float32.
 * The SSE2 variants do the same IEEE operations in the same order as the C
 * and C3 solvers (planar_two_link_solve_circles_k / _k_dbl / _k_leg /
 * _k_leg_dbl), so the results are bit-identical to them. */

/* Layout: every value is kept broadcast in lanes 0 and 1 from the start,
 * so nothing between the divide and the stores is a shuffle (the solve is
 * latency-bound: ~5 calls fit in the out-of-order window). (r, R) + (R, r)
 * = (S, S) and u^2 + swap(u^2) = (n, n) are bit-equal in both lanes
 * (commutative); far and close each get their own broadcast register; s
 * comes from divps. Lanes 2-3 hold only harmless values (0/inf/NaN or a
 * copy) and are never stored.
 *
 * Unlike the solvers above, these are written for both ABIs directly:
 * arguments through KA0..KA4 and only xmm0-xmm5 (volatile on Windows too;
 * base is re-read at the store instead of being kept live), so they are
 * leaf functions with no prologue, no saves and no unwind data on either
 * ABI. */
#if defined(_WIN32)
#  define KA0 rcx
#  define KA1 rdx
#  define KA2 r8
#  define KA3 r9
#  define KA4 r11                       /* loaded from [rsp + 40] */
#  define LOAD_KA4 mov r11, qword ptr [rsp + 40]
#else
#  define KA0 rdi
#  define KA1 rsi
#  define KA2 rdx
#  define KA3 rcx
#  define KA4 r8
#  define LOAD_KA4
#endif

.macro KFUNC name
    .globl  \name
#if defined(_WIN32)
    .def    \name; .scl 2; .type 32; .endef
#elif !defined(__APPLE__)
    .type   \name, @function
#endif
    .p2align 4
\name:
.endm

.macro KFUNC_END name
#if !defined(_WIN32) && !defined(__APPLE__)
    .size   \name, . - \name
#endif
.endm

/* K_STATUS: the failure exits, off the hot path (which sets no status
 * until it succeeds): 6 invalid, 7 zero distance, 8 a negative factor
 * (r10d = sign mask, bit 0 = far < 0: too far, else close < 0: too close). */
.macro K_STATUS
6:
    mov     eax, 1
    ret
7:
    mov     eax, 2
    ret
8:
    mov     eax, 3
    test    r10d, 1
    jnz     9f
    mov     eax, 4
9:
    ret
.endm

/* K_FINITE x, t: xmm\x = S + n; status 1 unless it is <= FLT_MAX (an
 * inf/NaN length or an inf/NaN/overflowing n makes it inf or NaN; jb is
 * also taken when unordered). Clobbers xmm\t, which must differ from
 * xmm\x. Then status 2 if n (xmm5 lane 0) == 0, against a constant so no
 * zero register is held. */
.macro K_FINITE x, t
    movss   xmm\t, dword ptr [rip + flt_max]
    ucomiss xmm\t, xmm\x
    jb      6f
    ucomiss xmm5, dword ptr [rip + zero]
    je      7f                              /* n == 0 */
.endm

/* K_SIGNS: xmm2 = (far, ..), xmm0 = (close, ..): branch to 8 if either is
 * negative (exact zeros are +0). Clobbers xmm1. */
.macro K_SIGNS
    movaps  xmm1, xmm2
    unpcklps xmm1, xmm0                     /* (far, close, ..) */
    movmskps r10d, xmm1
    test    r10d, 3
    jnz     8f
.endm

/* K_TAIL (SSE2): xmm2 = (far, ..), xmm0 = (close, ..), xmm5 = (n, n),
 * xmm3 = (D*S + n, ..), xmm4 = u; \base points at base. Writes the
 * requested midjoints (\pos, \neg may be NULL) and returns 0. */
.macro K_TAIL base, pos, neg
    movaps  xmm1, xmmword ptr [rip + half4]
    divps   xmm1, xmm5                      /* (s, s) = 0.5 / n */
    mulps   xmm3, xmm1                      /* (a, a) */
    mulps   xmm2, xmm1                      /* far * s */
    mulps   xmm0, xmm1                      /* close * s */
    mulps   xmm2, xmm0
    sqrtps  xmm2, xmm2                      /* (h, h) */
    mulps   xmm3, xmm4
    movsd   xmm5, qword ptr [\base]
    addps   xmm3, xmm5                      /* m = base + a*u */
    pshufd  xmm0, xmm4, 0xE1
    xorps   xmm0, xmmword ptr [rip + sign_x] /* perp(u) = (-uy, ux) */
    mulps   xmm0, xmm2                      /* h * perp(u) */
    test    \pos, \pos
    jz      1f
    movaps  xmm1, xmm3
    addps   xmm1, xmm0                      /* m + h*perp(u) */
    movlps  qword ptr [\pos], xmm1
1:
    test    \neg, \neg
    jz      2f
    subps   xmm3, xmm0                      /* m - h*perp(u) */
    movlps  qword ptr [\neg], xmm3
2:
    xor     eax, eax
    ret
.endm

/* K_N (SSE2): xmm4 = u -> xmm5 = (n, n), n = ux^2 + uy^2. Clobbers xmm0. */
.macro K_N
    movaps  xmm5, xmm4
    mulps   xmm5, xmm5
    pshufd  xmm0, xmm5, 0xE1
    addps   xmm5, xmm0
.endm

/* K_ND (SSE2): xmm4 = u -> xmm0 = (nd, nd) double (exact products),
 * xmm5 = (n, n, 0, 0) float = (float)nd. */
.macro K_ND
    cvtps2pd xmm0, xmm4
    mulpd   xmm0, xmm0
    movapd  xmm5, xmm0
    shufpd  xmm5, xmm5, 1
    addpd   xmm0, xmm5                      /* (nd, nd), bit-equal lanes */
    cvtpd2ps xmm5, xmm0
.endm

/* K_DBL_FACTORS: xmm0 = (nd, nd), xmm2 = (S^2, D^2) double -> status 3/4
 * from their signs, else xmm2 = (far, ..), xmm0 = (close, ..) float. */
.macro K_DBL_FACTORS
    movapd  xmm3, xmm0
    movsd   xmm3, xmm2                      /* (S^2, nd) */
    movsd   xmm2, xmm0                      /* (nd, D^2) */
    subpd   xmm3, xmm2                      /* (far, close) double */
    movmskpd r10d, xmm3
    test    r10d, r10d
    jnz     8f
    cvtpd2ps xmm3, xmm3                     /* (far, close) float */
    pshufd  xmm2, xmm3, 0x00
    pshufd  xmm0, xmm3, 0x55
.endm

/* int asm_planar_two_link_solve_circles_k(const Limb *, Vec2 *pos, Vec2 *neg) */
    KFUNC SYM(asm_planar_two_link_solve_circles_k)
    movsd   xmm1, qword ptr [KA0 + 16]      /* (r, R, 0, 0) */
    pshufd  xmm2, xmm1, 0xE1                /* (R, r, 0, 0) */
    /* min(r, R) > 0: both positive unless one is NaN, and a NaN length
     * fails the S + n check below with the same status 1. */
    movaps  xmm0, xmm1
    minss   xmm0, xmm2
    xorps   xmm3, xmm3
    ucomiss xmm0, xmm3
    jbe     6f
    movsd   xmm4, qword ptr [KA0 + 8]
    movsd   xmm0, qword ptr [KA0]
    subps   xmm4, xmm0                      /* u */
    K_N
    movaps  xmm0, xmm1
    addps   xmm0, xmm2                      /* (S, S) */
    subps   xmm1, xmm2                      /* (D, -D) */
    movaps  xmm2, xmm0
    addss   xmm2, xmm5                      /* S + n */
    K_FINITE 2, 3
    movaps  xmm3, xmm1
    mulss   xmm3, xmm0                      /* D*S */
    shufps  xmm3, xmm3, 0
    addps   xmm3, xmm5                      /* (D*S + n, ..) */
    movaps  xmm2, xmm0
    mulps   xmm2, xmm0
    subps   xmm2, xmm5                      /* (far, ..) = S^2 - n */
    mulps   xmm1, xmm1                      /* (D^2, ..) */
    movaps  xmm0, xmm5
    subps   xmm0, xmm1                      /* (close, ..) = n - D^2 */
    K_SIGNS
    K_TAIL  KA0, KA1, KA2
    K_STATUS
    KFUNC_END SYM(asm_planar_two_link_solve_circles_k)

/* int asm_planar_two_link_solve_circles_k_dbl(const Limb *, Vec2 *pos, Vec2 *neg)
 * far and close in double: products of floats and r +- R are exact there,
 * so each factor is rounded once, from exact inputs (n to 53 bits). */
    KFUNC SYM(asm_planar_two_link_solve_circles_k_dbl)
    movsd   xmm1, qword ptr [KA0 + 16]      /* (r, R, 0, 0) */
    pshufd  xmm2, xmm1, 0xE1                /* (R, r, 0, 0) */
    movaps  xmm0, xmm1
    minss   xmm0, xmm2                      /* min(r, R) > 0 (see the k variant) */
    xorps   xmm3, xmm3
    ucomiss xmm0, xmm3
    jbe     6f
    movsd   xmm4, qword ptr [KA0 + 8]
    movsd   xmm0, qword ptr [KA0]
    subps   xmm4, xmm0                      /* u */
    cvtps2pd xmm0, xmm1                     /* (r, R) double */
    movaps  xmm3, xmm1
    addss   xmm3, xmm2                      /* S float */
    subss   xmm1, xmm2                      /* D float */
    mulss   xmm1, xmm3                      /* D*S float */
    movapd  xmm5, xmm0
    shufpd  xmm5, xmm5, 1                   /* (R, r) */
    movapd  xmm2, xmm0
    addsd   xmm2, xmm5                      /* S exact */
    subsd   xmm0, xmm5                      /* D exact */
    unpcklpd xmm2, xmm0
    mulpd   xmm2, xmm2                      /* (S^2, D^2) exact */
    K_ND                                    /* xmm0 = (nd, nd), xmm5 = (n, n) */
    addss   xmm3, xmm5                      /* S + n */
    /* No register is free here for K_FINITE: compare against memory. */
    ucomiss xmm3, dword ptr [rip + flt_max]
    ja      6f
    jp      6f                              /* unordered: NaN */
    ucomiss xmm5, dword ptr [rip + zero]
    je      7f
    K_DBL_FACTORS
    movaps  xmm3, xmm1
    shufps  xmm3, xmm3, 0
    addps   xmm3, xmm5                      /* (D*S + n, ..) */
    K_TAIL  KA0, KA1, KA2
    K_STATUS
    KFUNC_END SYM(asm_planar_two_link_solve_circles_k_dbl)

/* int asm_planar_two_link_solve_circles_k_leg(const Leg *, const Vec2 *base,
 *     const Vec2 *end_effector, Vec2 *pos, Vec2 *neg)
 * Leg (C3 Leg / C planar_two_link_leg): 0 radii_sum, 4 sum_sq, 8 diff_sq,
 * 12 rr_diff, 16 radii_diff, 20 valid (byte). */
    KFUNC SYM(asm_planar_two_link_solve_circles_k_leg)
    LOAD_KA4
    cmp     byte ptr [KA0 + 20], 0
    je      6f                              /* invalid lengths */
    movsd   xmm4, qword ptr [KA2]
    movsd   xmm0, qword ptr [KA1]
    subps   xmm4, xmm0                      /* u */
    K_N
    movss   xmm0, dword ptr [KA0]
    addss   xmm0, xmm5                      /* S + n */
    K_FINITE 0, 1
    movsd   xmm1, qword ptr [KA0 + 4]       /* (S^2, D^2) */
    pshufd  xmm2, xmm1, 0x00
    pshufd  xmm1, xmm1, 0x55
    subps   xmm2, xmm5                      /* (far, ..) */
    movaps  xmm0, xmm5
    subps   xmm0, xmm1                      /* (close, ..) */
    movss   xmm3, dword ptr [KA0 + 12]
    shufps  xmm3, xmm3, 0
    addps   xmm3, xmm5                      /* ((r^2 - R^2) + n, ..) */
    K_SIGNS
    K_TAIL  KA1, KA3, KA4
    K_STATUS
    KFUNC_END SYM(asm_planar_two_link_solve_circles_k_leg)

/* int asm_planar_two_link_solve_circles_k_leg_dbl(const LegDbl *, const Vec2 *base,
 *     const Vec2 *end_effector, Vec2 *pos, Vec2 *neg)
 * LegDbl: 0 sum_sq (double), 8 diff_sq (double), 16 radii_sum, 20 rr_diff,
 * 24 valid (byte). */
    KFUNC SYM(asm_planar_two_link_solve_circles_k_leg_dbl)
    LOAD_KA4
    cmp     byte ptr [KA0 + 24], 0
    je      6f
    movsd   xmm4, qword ptr [KA2]
    movsd   xmm0, qword ptr [KA1]
    subps   xmm4, xmm0                      /* u */
    K_ND                                    /* xmm0 = (nd, nd), xmm5 = (n, n) */
    movss   xmm3, dword ptr [KA0 + 16]
    addss   xmm3, xmm5                      /* S + n */
    K_FINITE 3, 2
    movupd  xmm2, xmmword ptr [KA0]         /* (S^2, D^2) double */
    K_DBL_FACTORS
    movss   xmm3, dword ptr [KA0 + 20]
    shufps  xmm3, xmm3, 0
    addps   xmm3, xmm5                      /* ((r^2 - R^2) + n, ..) */
    K_TAIL  KA1, KA3, KA4
    K_STATUS
    KFUNC_END SYM(asm_planar_two_link_solve_circles_k_leg_dbl)

/* K_FMA_TAIL (AVX2 + FMA3): xmm0 = (S, ..), xmm1 = (D, ..), xmm5 = (n, n),
 * xmm4 = u; \base points at base.
 *   far = fma(S, S, -n), close = fnma(D, D, n), a = fma(D, S, n) * s:
 * S^2 and D^2 are never rounded on their own. Exact zeros come out +0, so
 * the sign bits are a valid "< 0" test. Stores use fused multiply-adds. */
.macro K_FMA_TAIL base, pos, neg
    vmovaps xmm2, xmm0
    vfmsub213ps xmm2, xmm0, xmm5            /* (far, ..) = S*S - n */
    vmovaps xmm3, xmm5
    vfnmadd231ps xmm3, xmm1, xmm1           /* (close, ..) = n - D*D */
    vfmadd213ps xmm1, xmm0, xmm5            /* (D*S + n, ..) */
    vunpcklps xmm0, xmm2, xmm3              /* (far, close, ..) */
    vmovmskps r10d, xmm0
    test    r10d, 3
    jnz     8f

    vmovaps xmm0, xmmword ptr [rip + half4]
    vdivps  xmm0, xmm0, xmm5                /* (s, s) */
    vmulps  xmm1, xmm1, xmm0                /* (a, a) */
    vmulps  xmm2, xmm2, xmm0
    vmulps  xmm3, xmm3, xmm0
    vmulps  xmm2, xmm2, xmm3
    vsqrtps xmm2, xmm2                      /* (h, h) */
    vpermilps xmm0, xmm4, 0xE1
    vxorps  xmm0, xmm0, xmmword ptr [rip + sign_x] /* perp(u) */
    vmovsd  xmm5, qword ptr [\base]
    vfmadd213ps xmm1, xmm4, xmm5            /* m = a*u + base */
    test    \pos, \pos
    jz      1f
    vmovaps xmm3, xmm1
    vfmadd231ps xmm3, xmm2, xmm0            /* m + h*perp(u) */
    vmovlps qword ptr [\pos], xmm3
1:
    test    \neg, \neg
    jz      2f
    vfnmadd231ps xmm1, xmm2, xmm0           /* m - h*perp(u) */
    vmovlps qword ptr [\neg], xmm1
2:
    xor     eax, eax
    ret
.endm

/* int asm_planar_two_link_solve_circles_k_fma(const Limb *, Vec2 *pos, Vec2 *neg)
 * Needs AVX2 + FMA3: callers check the CPU. */
    KFUNC SYM(asm_planar_two_link_solve_circles_k_fma)
    vmovsd  xmm1, qword ptr [KA0 + 16]      /* (r, R, 0, 0) */
    vpermilps xmm2, xmm1, 0xE1              /* (R, r, 0, 0) */
    vminss  xmm0, xmm1, xmm2                /* min(r, R) > 0 (see the k variant) */
    vxorps  xmm3, xmm3, xmm3
    vucomiss xmm0, xmm3
    jbe     6f
    vmovsd  xmm4, qword ptr [KA0 + 8]
    vmovsd  xmm0, qword ptr [KA0]
    vsubps  xmm4, xmm4, xmm0                /* u */
    vmulps  xmm5, xmm4, xmm4                /* n not fused, as elsewhere */
    vpermilps xmm0, xmm5, 0xE1
    vaddps  xmm5, xmm5, xmm0                /* (n, n) */
    vaddps  xmm0, xmm1, xmm2                /* (S, S) */
    vsubss  xmm1, xmm1, xmm2
    vbroadcastss xmm1, xmm1                 /* (D, ..) */
    vaddss  xmm2, xmm0, xmm5                /* S + n */
    vmovss  xmm3, dword ptr [rip + flt_max]
    vucomiss xmm3, xmm2
    jb      6f
    vucomiss xmm5, dword ptr [rip + zero]
    je      7f
    K_FMA_TAIL KA0, KA1, KA2
    K_STATUS
    KFUNC_END SYM(asm_planar_two_link_solve_circles_k_fma)

/* int asm_planar_two_link_solve_circles_k_leg_fma(const Leg *, const Vec2 *base,
 *     const Vec2 *end_effector, Vec2 *pos, Vec2 *neg)
 * Needs AVX2 + FMA3. Uses the leg's radii_sum and radii_diff (not its
 * rounded squares), so it is bit-identical to the k_fma variant. */
    KFUNC SYM(asm_planar_two_link_solve_circles_k_leg_fma)
    LOAD_KA4
    cmp     byte ptr [KA0 + 20], 0
    je      6f
    vmovsd  xmm4, qword ptr [KA2]
    vmovsd  xmm0, qword ptr [KA1]
    vsubps  xmm4, xmm4, xmm0                /* u */
    vmulps  xmm5, xmm4, xmm4
    vpermilps xmm0, xmm5, 0xE1
    vaddps  xmm5, xmm5, xmm0                /* (n, n) */
    vbroadcastss xmm0, dword ptr [KA0]      /* (S, ..) */
    vbroadcastss xmm1, dword ptr [KA0 + 16] /* (D, ..) */
    vaddss  xmm2, xmm0, xmm5                /* S + n */
    vmovss  xmm3, dword ptr [rip + flt_max]
    vucomiss xmm3, xmm2
    jb      6f
    vucomiss xmm5, dword ptr [rip + zero]
    je      7f
    K_FMA_TAIL KA1, KA3, KA4
    K_STATUS
    KFUNC_END SYM(asm_planar_two_link_solve_circles_k_leg_fma)

#if defined(__ELF__)
    .section .note.GNU-stack, "", @progbits
#endif
