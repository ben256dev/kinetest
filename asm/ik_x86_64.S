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
one:        .float 1.0
two:        .float 2.0
half:       .float 0.5
three_half: .float 1.5
tiny:       .float 1.0e-30
flt_max:    .long 0x7f7fffff            /* largest finite float */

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

#if defined(__ELF__)
    .section .note.GNU-stack, "", @progbits
#endif
