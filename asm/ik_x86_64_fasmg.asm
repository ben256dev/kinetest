; fasmg port of asm/ik_x86_64.S: the same three x86-64 circle-intersection
; solvers, instruction for instruction, assembled by flat assembler g.
;
;   fasm_planar_two_link_solve_circles       SSE2: divss + sqrtss
;   fasm_planar_two_link_solve_circles_fast  SSE2: rcpss/rsqrtss + Newton
;   fasm_planar_two_link_solve_circles_fma   AVX2 + FMA3 (callers must check)
;
; Same API as every other solver in the repository:
;
;   int fn(const Limb *limb, Vec2 *midjoint_pos, Vec2 *midjoint_neg)
;
; returns the reachability (0 reachable, 1 invalid, 2 zero distance, 3 too
; far, 4 too close) and, only when reachable, writes each midjoint solution
; whose pointer is not NULL. Limb (read-only): base at 0, end_effector at 8,
; r at 16, rr at 20. See asm/ik_x86_64.S for the math.
;
; One source, three object formats, chosen on the command line:
;
;   INCLUDE=<fasmg>/examples/x86/include fasmg -n -i 'PLATFORM = 1' ik_x86_64_fasmg.asm ik.o
;
;   PLATFORM = 1   ELF64 object        Linux (SysV ABI)
;   PLATFORM = 2   MS64 COFF object    Windows (Microsoft x64 ABI, SEH unwind data)
;   PLATFORM = 3   Mach-O 64 object    macOS (SysV ABI, _-prefixed symbols)
;
; The bodies are written for the SysV ABI (arguments in rdi, rsi, rdx; all
; xmm registers caller-saved). On Windows the arguments arrive in rcx, rdx, r8
; and rdi, rsi, xmm6-xmm15 are callee-saved, so the prologue saves them and
; moves the arguments over; .pdata/.xdata describe the prologue to the
; Windows unwinder, like the .seh_* directives do in the GAS version.

if ~ defined PLATFORM
	err 'define PLATFORM: 1 = ELF64, 2 = MS64 COFF, 3 = Mach-O 64'
end if

include 'format/format.inc'

if PLATFORM = 1
	format ELF64
else if PLATFORM = 2
	format MS64 COFF
else if PLATFORM = 3
	format MachO64				; relocatable object by default
else
	err 'PLATFORM must be 1 (ELF64), 2 (MS64 COFF) or 3 (Mach-O 64)'
end if

include 'ext/avx2.inc'
include 'ext/fma.inc'

; ---- Exported symbols ------------------------------------------------------
if PLATFORM = 3
	public fasm_planar_two_link_solve_circles as '_fasm_planar_two_link_solve_circles'
	public fasm_planar_two_link_solve_circles_fast as '_fasm_planar_two_link_solve_circles_fast'
	public fasm_planar_two_link_solve_circles_fma as '_fasm_planar_two_link_solve_circles_fma'
else
	public fasm_planar_two_link_solve_circles
	public fasm_planar_two_link_solve_circles_fast
	public fasm_planar_two_link_solve_circles_fma
end if

; ---- Constants -------------------------------------------------------------
; On macOS the constants go in __text itself: fasmg's Mach-O package writes
; RIP-relative references to another section as section-relative
; X86_64_RELOC_SIGNED_4 relocations, which zig's linker rejects as bad. Within
; one section the displacements are resolved at assembly time, so the object
; needs no data relocations at all. The instructions are unchanged.
if PLATFORM = 1
	section '.rodata' align 16
else if PLATFORM = 2
	section '.rdata' data readable align 16
else
	section '__TEXT':'__text' align 16
end if

sign_x		dd 0x80000000, 0, 0, 0	; flips the sign of lane 0 only
one		dd 1.0
two		dd 2.0
half		dd 0.5
three_half	dd 1.5
tiny		dd 1.0e-30
flt_max 	dd 0x7f7fffff		; largest finite float

if PLATFORM = 1
	section '.text' executable align 16
else if PLATFORM = 2
	section '.text' code readable executable align 16
end if				; macOS: still in __text

; ---- Platform layer ----------------------------------------------------------
; nxmm = how many of xmm6.. the body clobbers. On Windows each function also
; records the end offset of every prologue instruction for its unwind codes.

; The Windows prologue saves xmm6.. one register at a time; each save gets a
; label so the unwind codes below can record where it ends.
macro WIN_SAVE name, nxmm
	if nxmm > 0
		movaps	[rsp + 0], xmm6
		name.p_x6:
	end if
	if nxmm > 1
		movaps	[rsp + 16], xmm7
		name.p_x7:
	end if
	if nxmm > 2
		movaps	[rsp + 32], xmm8
		name.p_x8:
	end if
	if nxmm > 3
		movaps	[rsp + 48], xmm9
		name.p_x9:
	end if
	if nxmm > 4
		movaps	[rsp + 64], xmm10
		name.p_x10:
	end if
end macro

macro FUNC_BEGIN name, nxmm
	align 16
	name:
	if PLATFORM = 2
		push	rdi
		name.p_rdi:
		push	rsi
		name.p_rsi:
		sub	rsp, 16 * nxmm + 8		; re-aligns rsp to 16 bytes
		name.p_alloc:
		WIN_SAVE name, nxmm
		name.p_end:
		mov	rdi, rcx
		mov	rsi, rdx
		mov	rdx, r8
	end if
end macro

macro EPILOGUE nxmm
	if PLATFORM = 2
		if nxmm > 0
			movaps	xmm6, [rsp + 0]
		end if
		if nxmm > 1
			movaps	xmm7, [rsp + 16]
		end if
		if nxmm > 2
			movaps	xmm8, [rsp + 32]
		end if
		if nxmm > 3
			movaps	xmm9, [rsp + 48]
		end if
		if nxmm > 4
			movaps	xmm10, [rsp + 64]
		end if
		add	rsp, 16 * nxmm + 8
		pop	rsi
		pop	rdi
	end if
	ret
end macro

macro FUNC_END name
	name.end:
end macro

; ---- Shared bodies -----------------------------------------------------------

; Reachability checks. On exit (reachable): xmm0 = 0, xmm1 = r, xmm2 = R,
; xmm3 = base, xmm4 = u, xmm5 = n. On failure jumps to fail with the status
; in eax. ucomiss sets CF=ZF=PF=1 for NaN, so jbe/jb reject NaN as well; the
; three upper bounds share one branch on r + R + n (finite exactly when all
; three are, with r, R > 0).
macro CHECK_REACHABILITY fail
	movss	xmm1, [rdi + 16]		; r
	movss	xmm2, [rdi + 20]		; R
	movss	xmm7, [flt_max]
	xorps	xmm0, xmm0
	mov	eax, 1
	ucomiss xmm1, xmm0
	jbe	fail				; r <= 0 or NaN
	ucomiss xmm2, xmm0
	jbe	fail				; R <= 0 or NaN

	movsd	xmm3, [rdi]			; base (x, y, 0, 0)
	movsd	xmm4, [rdi + 8] 		; end effector
	subps	xmm4, xmm3			; u = end - base
	movaps	xmm5, xmm4
	mulps	xmm5, xmm5			; (ux^2, uy^2, 0, 0)
	pshufd	xmm6, xmm5, 0x55		; uy^2
	addss	xmm5, xmm6			; n = ux^2 + uy^2
	movaps	xmm6, xmm1
	addss	xmm6, xmm2			; r + R
	addss	xmm6, xmm5			; r + R + n, NaN if n is
	ucomiss xmm7, xmm6
	jb	fail				; inf length, n inf or NaN

	mov	eax, 2
	ucomiss xmm5, xmm0			; n == 0 ? (n is finite here)
	je	fail
	movaps	xmm6, xmm1
	addss	xmm6, xmm2
	mulss	xmm6, xmm6			; (r + R)^2
	mov	eax, 3
	ucomiss xmm5, xmm6			; n > (r + R)^2 ?
	ja	fail

	movaps	xmm6, xmm1
	subss	xmm6, xmm2
	mulss	xmm6, xmm6			; (r - R)^2, sign irrelevant
	mov	eax, 4
	ucomiss xmm6, xmm5			; n < (r - R)^2 ?
	ja	fail
end macro

; xmm6 = a, xmm1 = h, xmm3 = base, xmm4 = u. Writes the requested solutions
; (rsi: positive, rdx: negative; NULL skips one) and returns 0.
macro STORE_MIDJOINTS nxmm
	local skip_pos, skip_neg
	pshufd	xmm2, xmm4, 0xE1		; (uy, ux)
	xorps	xmm2, dqword [sign_x]		; perp(u) = (-uy, ux)
	shufps	xmm6, xmm6, 0			; broadcast a
	shufps	xmm1, xmm1, 0			; broadcast h
	mulps	xmm6, xmm4			; a * u
	mulps	xmm1, xmm2			; h * perp(u)
	test	rsi, rsi
	jz	skip_pos
	movaps	xmm0, xmm6
	addps	xmm0, xmm1
	addps	xmm0, xmm3			; base + a*u + h*perp(u)
	movlps	[rsi], xmm0
    skip_pos:
	test	rdx, rdx
	jz	skip_neg
	subps	xmm6, xmm1
	addps	xmm6, xmm3			; base + a*u - h*perp(u)
	movlps	[rdx], xmm6
    skip_neg:
	xor	eax, eax
	EPILOGUE nxmm
end macro

; ---- Solvers -------------------------------------------------------------------

; One divss + one sqrtss, IEEE-exact operations.
FUNC_BEGIN fasm_planar_two_link_solve_circles, 2
	CHECK_REACHABILITY .fail

	; (r - R)(r + R) + n: exact cancellation when r ~= R.
	movaps	xmm6, xmm1
	subss	xmm6, xmm2			; r - R
	addss	xmm2, xmm1			; r + R (R no longer needed)
	mulss	xmm6, xmm2
	addss	xmm6, xmm5			; (r - R)(r + R) + n
	mulss	xmm1, xmm1			; r^2
	movss	xmm7, [one]
	divss	xmm7, xmm5			; inv_n = 1 / n
	mulss	xmm6, xmm7
	mulss	xmm6, [half]			; a

	mulss	xmm1, xmm7			; r^2 / n
	movaps	xmm2, xmm6
	mulss	xmm2, xmm2			; a^2
	subss	xmm1, xmm2			; h^2
	maxss	xmm1, xmm0			; clamp at 0
	sqrtss	xmm1, xmm1			; h

	STORE_MIDJOINTS 2
    .fail:
	EPILOGUE 2				; eax = status
FUNC_END fasm_planar_two_link_solve_circles

; No divide or sqrt: rcpss / rsqrtss estimates refined by one Newton step.
FUNC_BEGIN fasm_planar_two_link_solve_circles_fast, 5
	CHECK_REACHABILITY .fail

	movaps	xmm6, xmm1
	subss	xmm6, xmm2			; r - R
	addss	xmm2, xmm1			; r + R
	mulss	xmm6, xmm2
	addss	xmm6, xmm5			; (r - R)(r + R) + n
	mulss	xmm1, xmm1			; r^2

	; rcpss/rsqrtss only write lane 0: xorps breaks the false dependency on
	; the old xmm7 that would otherwise chain every call together.
	xorps	xmm7, xmm7
	rcpss	xmm7, xmm5			; x0 ~ 1/n
	movaps	xmm8, xmm5
	mulss	xmm8, xmm7			; n * x0
	movss	xmm9, [two]
	subss	xmm9, xmm8			; 2 - n*x0
	mulss	xmm7, xmm9			; inv_n = x0 * (2 - n*x0)

	mulss	xmm6, xmm7
	mulss	xmm6, [half]			; a

	mulss	xmm1, xmm7			; r^2 / n
	movaps	xmm2, xmm6
	mulss	xmm2, xmm2			; a^2
	subss	xmm1, xmm2			; h^2
	maxss	xmm1, xmm0			; clamp at 0

	; h = h^2 * rsqrt(max(h^2, tiny)): h^2 == 0 gives 0, not 0 * inf.
	movaps	xmm8, xmm1
	maxss	xmm8, [tiny]
	xorps	xmm7, xmm7
	rsqrtss xmm7, xmm8			; y0 ~ 1/sqrt(h^2)
	movaps	xmm9, xmm7
	mulss	xmm9, xmm7			; y0^2
	mulss	xmm9, xmm8			; h^2 * y0^2
	mulss	xmm9, [half]			; 0.5 * h^2 * y0^2
	movss	xmm10, [three_half]
	subss	xmm10, xmm9			; 1.5 - ...
	mulss	xmm7, xmm10			; y1
	mulss	xmm1, xmm7			; h

	STORE_MIDJOINTS 5
    .fail:
	EPILOGUE 5
FUNC_END fasm_planar_two_link_solve_circles_fast

; Same algorithm as the exact variant, VEX-encoded with FMA3.
FUNC_BEGIN fasm_planar_two_link_solve_circles_fma, 3
	vmovss	xmm1, [rdi + 16]		; r
	vmovss	xmm2, [rdi + 20]		; R
	vmovss	xmm7, [flt_max]
	vxorps	xmm0, xmm0, xmm0
	mov	eax, 1
	vucomiss xmm1, xmm0
	jbe	.fail				; r <= 0 or NaN
	vucomiss xmm2, xmm0
	jbe	.fail				; R <= 0 or NaN

	vmovsd	xmm3, [rdi]			; base
	vmovsd	xmm4, [rdi + 8] 		; end effector
	vsubps	xmm4, xmm4, xmm3		; u
	; n is deliberately not fused, so reachability matches the others.
	vmulps	xmm5, xmm4, xmm4		; (ux^2, uy^2)
	vmovshdup xmm6, xmm5
	vaddss	xmm5, xmm5, xmm6		; n = ux^2 + uy^2
	vaddss	xmm6, xmm1, xmm2		; r + R
	vaddss	xmm6, xmm6, xmm5		; r + R + n, NaN if n is
	vucomiss xmm7, xmm6
	jb	.fail				; inf length, n inf or NaN

	mov	eax, 2
	vucomiss xmm5, xmm0			; n == 0 ?
	je	.fail
	vaddss	xmm6, xmm1, xmm2
	vmulss	xmm6, xmm6, xmm6		; (r + R)^2
	mov	eax, 3
	vucomiss xmm5, xmm6			; n > (r + R)^2 ?
	ja	.fail
	vsubss	xmm6, xmm1, xmm2
	vmulss	xmm6, xmm6, xmm6		; (r - R)^2
	mov	eax, 4
	vucomiss xmm6, xmm5			; n < (r - R)^2 ?
	ja	.fail

	vmovss	xmm7, [one]
	vdivss	xmm7, xmm7, xmm5		; inv_n
	; (r - R)(r + R) + n as one fused op: cancels exactly when r == R.
	vsubss	xmm6, xmm1, xmm2		; r - R
	vaddss	xmm8, xmm1, xmm2		; r + R
	vfmadd213ss xmm6, xmm8, xmm5		; (r - R)(r + R) + n
	vmulss	xmm5, xmm6, xmm7
	vmulss	xmm6, xmm5, [half]		; a
	vmulss	xmm1, xmm1, xmm1		; r^2
	vmulss	xmm2, xmm6, xmm6		; a^2
	vfmsub231ss xmm2, xmm7, xmm1		; h^2 = r^2 * inv_n - a^2
	vmaxss	xmm2, xmm2, xmm0		; clamp at 0
	vsqrtss xmm2, xmm2, xmm2		; h

	vpermilps xmm1, xmm4, 0xE1		; (uy, ux)
	vxorps	xmm1, xmm1, dqword [sign_x]	; perp(u)
	vbroadcastss xmm6, xmm6 		; a
	vbroadcastss xmm2, xmm2 		; h
	vfmadd213ps xmm6, xmm4, xmm3		; base + a*u
	test	rsi, rsi
	jz	.skip_pos
	vmovaps xmm0, xmm6
	vfmadd231ps xmm0, xmm2, xmm1		; + h*perp(u)
	vmovlps [rsi], xmm0
    .skip_pos:
	test	rdx, rdx
	jz	.skip_neg
	vfnmadd231ps xmm6, xmm2, xmm1		; - h*perp(u)
	vmovlps [rdx], xmm6
    .skip_neg:
	xor	eax, eax
	EPILOGUE 3
    .fail:
	EPILOGUE 3
FUNC_END fasm_planar_two_link_solve_circles_fma

; ---- Windows unwind data ---------------------------------------------------------
; One UNWIND_INFO per function (version 1, no flags, no frame register) with
; its unwind codes in reverse prologue order, and one RUNTIME_FUNCTION in
; .pdata. Offsets come from labels set inside the prologue, so they cannot
; drift from the code. Addresses are image-relative (ADDR32NB relocations).

if PLATFORM = 2
	UWOP_PUSH_NONVOL = 0
	UWOP_ALLOC_SMALL = 2
	UWOP_SAVE_XMM128 = 8

	macro UNWIND_INFO name, nxmm
		local codes
		codes = 3 + 2 * nxmm
		align 4
		name.unwind:
		db 1					; version 1, flags 0
		db name.p_end - name			; size of prologue
		db codes				; count of unwind slots
		db 0					; no frame register
		; xmm saves, last first: two slots each (op, then offset / 16)
		if nxmm > 4
			db name.p_x10 - name, UWOP_SAVE_XMM128 or (10 shl 4)
			dw 4
		end if
		if nxmm > 3
			db name.p_x9 - name, UWOP_SAVE_XMM128 or (9 shl 4)
			dw 3
		end if
		if nxmm > 2
			db name.p_x8 - name, UWOP_SAVE_XMM128 or (8 shl 4)
			dw 2
		end if
		if nxmm > 1
			db name.p_x7 - name, UWOP_SAVE_XMM128 or (7 shl 4)
			dw 1
		end if
		if nxmm > 0
			db name.p_x6 - name, UWOP_SAVE_XMM128 or (6 shl 4)
			dw 0
		end if
		db name.p_alloc - name, UWOP_ALLOC_SMALL or (((16 * nxmm + 8 - 8) / 8) shl 4)
		db name.p_rsi - name, UWOP_PUSH_NONVOL or (6 shl 4)	; rsi
		db name.p_rdi - name, UWOP_PUSH_NONVOL or (7 shl 4)	; rdi
		if codes and 1
			dw 0				; pad to an even slot count
		end if
	end macro

	section '.xdata' data readable align 4
	UNWIND_INFO fasm_planar_two_link_solve_circles, 2
	UNWIND_INFO fasm_planar_two_link_solve_circles_fast, 5
	UNWIND_INFO fasm_planar_two_link_solve_circles_fma, 3

	macro RUNTIME_FUNCTION name
		dd name - COFF.IMAGE_BASE, name.end - COFF.IMAGE_BASE, name.unwind - COFF.IMAGE_BASE
	end macro

	section '.pdata' data readable align 4
	RUNTIME_FUNCTION fasm_planar_two_link_solve_circles
	RUNTIME_FUNCTION fasm_planar_two_link_solve_circles_fast
	RUNTIME_FUNCTION fasm_planar_two_link_solve_circles_fma
end if

; Non-executable stack marker for Linux linkers.
if PLATFORM = 1
	section '.note.GNU-stack'
end if
