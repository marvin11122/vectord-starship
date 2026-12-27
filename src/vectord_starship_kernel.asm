; ============================================================================
; vectord_starship_kernel.asm
; Target: x86-64 Linux (System V AMD64 ABI), NASM syntax
; Purpose: deterministic scalar-SSE2 two-body + J2 semi-implicit Euler step.
;
; ABI:
;   rdi  = StateVector*
;   xmm0 = dt, xmm1 = mu, xmm2 = j2, xmm3 = equatorial radius
; StateVector layout: x,y,z,vx,vy,vz,mass (seven doubles).
; ============================================================================

section .rodata align=16
    const_one:   dq 1.0
    const_neg:   dq -1.0
    const_1_5:   dq 1.5
    const_3_0:   dq 3.0
    const_5_0:   dq 5.0

section .text
    global propagate_step_asm_internal

propagate_step_asm_internal:
    ; Preserve callee-saved XMM6..XMM15 (System V AMD64).
    sub     rsp, 80
    movsd   [rsp + 0],  xmm6
    movsd   [rsp + 8],  xmm7
    movsd   [rsp + 16], xmm8
    movsd   [rsp + 24], xmm9
    movsd   [rsp + 32], xmm10
    movsd   [rsp + 40], xmm11
    movsd   [rsp + 48], xmm12
    movsd   [rsp + 56], xmm13
    movsd   [rsp + 64], xmm14
    movsd   [rsp + 72], xmm15
    ; Preserve input position in xmm4..xmm6.
    movsd   xmm4, [rdi + 0]
    movsd   xmm5, [rdi + 8]
    movsd   xmm6, [rdi + 16]

    ; r^2 and z^2.
    movapd  xmm7, xmm4
    mulsd   xmm7, xmm4
    movapd  xmm8, xmm5
    mulsd   xmm8, xmm5
    addsd   xmm7, xmm8
    movapd  xmm8, xmm6
    mulsd   xmm8, xmm6
    movapd  xmm9, xmm8
    addsd   xmm7, xmm8

    ; Degenerate origin: leave state unchanged.
    xorpd   xmm8, xmm8
    ucomisd xmm7, xmm8
    je      .done

    ; inv_r, inv_r^2, inv_r^3.
    sqrtsd  xmm8, xmm7
    movsd   xmm10, [rel const_one]
    divsd   xmm10, xmm8
    movapd  xmm11, xmm10
    mulsd   xmm11, xmm10
    movapd  xmm12, xmm11
    mulsd   xmm12, xmm10

    ; Base acceleration factor = -mu/r^3.
    movapd  xmm13, xmm1
    mulsd   xmm13, xmm12
    mulsd   xmm13, [rel const_neg]

    ; Positive J2 magnitude = 1.5*j2*mu*re^2/r^5.
    movapd  xmm14, xmm3
    mulsd   xmm14, xmm3
    mulsd   xmm14, xmm11
    mulsd   xmm14, xmm2
    mulsd   xmm14, xmm1
    mulsd   xmm14, xmm12
    mulsd   xmm14, [rel const_1_5]

    ; q = 5*z^2/r^2.
    mulsd   xmm9, xmm11
    mulsd   xmm9, [rel const_5_0]

    ; Correct J2 signs:
    ; a_xy factor = base + J2mag*(q - 1)
    ; a_z  factor = base + J2mag*(q - 3)
    movapd  xmm15, xmm9
    subsd   xmm15, [rel const_one]
    mulsd   xmm15, xmm14
    movapd  xmm11, xmm13
    addsd   xmm11, xmm15

    movapd  xmm15, xmm9
    subsd   xmm15, [rel const_3_0]
    mulsd   xmm15, xmm14
    movapd  xmm13, xmm13
    addsd   xmm13, xmm15

    ; Acceleration components.
    movapd  xmm1, xmm11
    mulsd   xmm1, xmm4
    movapd  xmm2, xmm11
    mulsd   xmm2, xmm5
    movapd  xmm3, xmm13
    mulsd   xmm3, xmm6

    ; Semi-implicit Euler: v[n+1]=v[n]+a(x[n])*dt.
    movsd   xmm7, [rdi + 24]
    movsd   xmm8, [rdi + 32]
    movsd   xmm9, [rdi + 40]
    mulsd   xmm1, xmm0
    addsd   xmm7, xmm1
    mulsd   xmm2, xmm0
    addsd   xmm8, xmm2
    mulsd   xmm3, xmm0
    addsd   xmm9, xmm3

    movsd   [rdi + 24], xmm7
    movsd   [rdi + 32], xmm8
    movsd   [rdi + 40], xmm9

    ; r[n+1]=r[n]+v[n+1]*dt.
    mulsd   xmm7, xmm0
    addsd   xmm4, xmm7
    mulsd   xmm8, xmm0
    addsd   xmm5, xmm8
    mulsd   xmm9, xmm0
    addsd   xmm6, xmm9
    movsd   [rdi + 0], xmm4
    movsd   [rdi + 8], xmm5
    movsd   [rdi + 16], xmm6

.done:
    ; Restore callee-saved XMM6..XMM15.
    movsd   xmm15, [rsp + 72]
    movsd   xmm14, [rsp + 64]
    movsd   xmm13, [rsp + 56]
    movsd   xmm12, [rsp + 48]
    movsd   xmm11, [rsp + 40]
    movsd   xmm10, [rsp + 32]
    movsd   xmm9,  [rsp + 24]
    movsd   xmm8,  [rsp + 16]
    movsd   xmm7,  [rsp + 8]
    movsd   xmm6,  [rsp + 0]
    add     rsp, 80
    ret
