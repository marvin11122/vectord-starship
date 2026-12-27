# VECTORD-STARSHIP

**Offline orbital propagation and guidance research stack**  
Bare-metal x86-64 kernel + C++20 reference implementation. Zero external network dependency in the kernel.

---

## Design Constraints

- Kernel path: no heap, no libc, no dynamic allocation, System V AMD64 ABI.
- Propagation is deterministic and offline.
- C++ layer provides reference integrators, burn logic, and test harnesses.

---

## Modules

### 1. Bare-metal NASM kernel (`src/vectord_starship_kernel.asm`)

- Scalar SSE2 two-body + J₂ acceleration.
- Semi-implicit Euler step (velocity updated first, then position).
- Zero heap, zero libc.
- Signature: `propagate_step_asm(StateVector*, double dt, double mu, double j2, double re)`.

### 2. C++20 flight dynamics (`include/starship/flight_dynamics.h`)

- Cowell formulation.
- Constants: μ = 398600.4418 km³/s², J₂ = 1.08262668e-3, Rₑ = 6378.137 km.
- Velocity Verlet available in the compatibility test harness.
- Burn delta and tower-catch report structures.

### 3. Neural optimizer (`include/starship/neural_optimizer.h`)

- 64-dimensional memory with entropy-driven perturbation.
- Uses standard library containers and RNG (not bare-metal zero-allocation).
- Interface for guidance correction experiments.

### 4. Tower catch predictor (`src/tower_catch.cpp`)

- Miss distance and closing velocity calculation.

### 5. Lean 4 sketches (`lean/StarshipFlightDynamics.lean`)

- Algebraic bounds and trivial statements. Not a complete formal verification of the integrator or energy conservation.

---

## Build

Requirements: GCC 10+, NASM 2.15+, Make.

```bash
git clone https://github.com/marvin11122/vectord-starship.git
cd vectord-starship
make clean && make
./vectord-starship
```

Compatibility test (ASM semi-implicit Euler vs C++ Velocity Verlet):

```bash
g++ -O3 -march=native -std=c++20 -Wall -Wextra -Iinclude \
  src/flight_dynamics.cpp src/neural_optimizer.cpp src/tower_catch.cpp \
  src/test_compat.cpp build/vectord_starship_kernel.o -o test_compat
./test_compat
```

Current test thresholds: position delta < 5 km, velocity delta < 0.05 km/s after 1000 steps of dt = 0.1 s.

---

## Status

- Kernel implements two-body + J₂ semi-implicit Euler, zero-dependency.
- Compatibility numbers in prior documentation were tighter than the test currently enforces.
- No published pure-kernel timing for 10 000 ticks in the source tree.
- Formal verification is incomplete.

---

## License

MIT
