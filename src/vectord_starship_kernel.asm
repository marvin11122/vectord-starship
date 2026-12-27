; ============================================================================
; vectord_starship_kernel.asm 
; Target: x86-64 Linux (System V AMD64 ABI), NASM syntax 
; Purpose: Zero-dependency Bare-Metal Orbital Propagation (Two-Body + J2)
;          using scalar SSE2 instructions (no heap, no libc, deterministic)
;
; C++ Signature:
;   extern "C" void propagate_step_asm(StateVector* state, double dt, double mu, double j2, double re);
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
    ; Load position vector (x, y, z) from StateVector pointer (rdi)
    movsd   xmm4, [rdi + 0]     ; xmm4 = x
    movsd   xmm5, [rdi + 8]     ; xmm5 = y
    movsd   xmm6, [rdi + 16]    ; xmm6 = z

    ; r2 = x*x + y*y + z*z
    movapd  xmm7, xmm4
    mulsd   xmm7, xmm4          ; x^2
    movapd  xmm8, xmm5
    mulsd   xmm8, xmm5          ; y^2
    addsd   xmm7, xmm8          ; x^2 + y^2
    movapd  xmm8, xmm6
    mulsd   xmm8, xmm6          ; z^2
    movapd  xmm9, xmm8          ; save z^2 in xmm9
    addsd   xmm7, xmm8          ; xmm7 = r2

    ; Guard against r2 == 0 (avoid division by zero / NaN)
    xorpd   xmm8, xmm8
    ucomisd xmm7, xmm8
    je      .done

    ; inv_r = 1.0 / sqrt(r2)
    sqrtsd  xmm8, xmm7          ; xmm8 = r
    movsd   xmm10, [rel const_one]
    divsd   xmm10, xmm8         ; xmm10 = inv_r

    ; inv_r2 = 1.0 / r2
    movapd  xmm11, xmm10
    mulsd   xmm11, xmm10        ; xmm11 = inv_r2

    ; inv_r3 = inv_r2 * inv_r
    movapd  xmm12, xmm11
    mulsd   xmm12, xmm10        ; xmm12 = inv_r3

    ; base = -mu * inv_r3 (mu is in xmm2 according to System V ABI for 3rd float arg? Wait:
    ; rdi = state pointer
    ; xmm0 = dt
    ; xmm1 = mu
    ; xmm2 = j2
    ; xmm3 = re
    ; Let's re-map argument registers correctly:
    ; xmm0 = dt
    ; xmm1 = mu
    ; xmm2 = j2
    ; xmm3 = re
    ; We saved nothing yet, so xmm1 is mu, xmm2 is j2, xmm3 is re.
    
    ; Let's adjust register usage:
    ; xmm1 = mu
    ; xmm2 = j2
    ; xmm3 = re
    ; xmm0 = dt

    ; base = -mu * inv_r3
    movapd  xmm13, xmm1         ; mu
    mulsd   xmm13, xmm12        ; mu * inv_r3
    mulsd   xmm13, [rel const_neg] ; xmm13 = -mu * inv_r3

    ; J2 term: j2_factor = 1.5 * j2 * mu * inv_r3 * (re*re * inv_r2)
    movapd  xmm14, xmm3         ; re
    mulsd   xmm14, xmm3         ; re^2
    mulsd   xmm14, xmm11        ; (re / r)^2
    mulsd   xmm14, xmm2         ; j2 * (re/r)^2
    mulsd   xmm14, xmm1         ; mu * j2 * (re/r)^2
    mulsd   xmm14, xmm12        ; mu * j2 * inv_r3 * (re/r)^2
    mulsd   xmm14, [rel const_1_5] ; xmm14 = j2_factor

    ; z2_r2 = (z^2) * inv_r2
    mulsd   xmm9, xmm11         ; xmm9 = z^2 / r^2
    mulsd   xmm9, [rel const_5_0] ; xmm9 = 5.0 * z^2 / r^2

    ; common_xy = base - j2_factor * (5*z^2/r^2 - 1.0)
    movapd  xmm15, xmm9
    subsd   xmm15, [rel const_one]
    mulsd   xmm15, xmm14
    movapd  xmm11, xmm13
    subsd   xmm11, xmm15        ; xmm11 = common_xy factor

    ; common_z = base - j2_factor * (5*z^2/r^2 - 3.0)
    movapd  xmm15, xmm9
    subsd   xmm15, [rel const_3_0]
    mulsd   xmm15, xmm14
    subsd   xmm13, xmm15        ; xmm13 = common_z factor

    ; Accelerations: ax = common_xy * x, ay = common_xy * y, az = common_z * z
    movapd  xmm1, xmm11
    mulsd   xmm1, xmm4          ; ax
    movapd  xmm2, xmm11
    mulsd   xmm2, xmm5          ; ay
    movapd  xmm3, xmm13
    mulsd   xmm3, xmm6          ; az

    ; Load velocities (vx, vy, vz)
    movsd   xmm7, [rdi + 24]    ; vx
    movsd   xmm8, [rdi + 32]    ; vy
    movsd   xmm9, [rdi + 40]    ; vz

    ; Semi-Implicit Euler / Velocity step: v += a * dt (dt is in xmm0)
    mulsd   xmm1, xmm0
    addsd   xmm7, xmm1          ; new vx
    mulsd   xmm2, xmm0
    addsd   xmm8, xmm2          ; new vy
    mulsd   xmm3, xmm0
    addsd   xmm9, xmm3          ; new vz

    ; Store updated velocities
    movsd   [rdi + 24], xmm7
    movsd   [rdi + 32], xmm8
    movsd   [rdi + 40], xmm9

    ; Update positions: x += v * dt (using updated velocity)
    mulsd   xmm7, xmm0
    addsd   xmm4, xmm7          ; new x
    mulsd   xmm8, xmm0
    addsd   xmm5, xmm8          ; new y
    mulsd   xmm9, xmm0
    addsd   xmm6, xmm9          ; new z

    ; Store updated positions
    movsd   [rdi + 0],  xmm4
    movsd   [rdi + 8],  xmm5
    movsd   [rdi + 16], xmm6

.done:
    ret
