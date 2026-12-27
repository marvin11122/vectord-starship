# Validation scope

This branch hardens selected components; it does not certify the complete VECTORD STARSHIP flight stack.

## NASM orbital propagation

The NASM step is scalar SSE2 semi-implicit Euler with a J2 perturbation. The previous compatibility test compared it with Velocity Verlet, an invalid apples-to-oranges comparison. The assembly J2 correction also had the opposite sign from the C++ equations. This branch corrects that sign and compares all six state variables against an independently written scalar C++ implementation of the same one-step method.

The orbit-reference test adds a separate RK4 integrator with a 1 ms reference step. It checks that halving the NASM integration step from 0.2 s to 0.1 s approximately halves position and velocity error over 60 s, as expected for a first-order global method. This is a convergence check, not a proof of long-term orbital accuracy or a high-fidelity ephemeris.

make test-compat checks NASM/C++ one-step-method agreement. make test-orbit-reference checks convergence against the independent RK4 reference. make test-safe-kernel checks the safe-wrapper contract, make test-canary checks memory boundaries, and make test-orbit-cases exercises several orbit regimes and long-duration behavior. The complete CPU/assembly suite is make test, compiled with -Wall -Wextra -Werror. CUDA remains a separate hardware-dependent target.

The propagation wrapper rejects misaligned/null pointers, non-finite state values, invalid parameters, singular radii, and unsafe intermediate magnitudes. It executes the assembly step against an aligned candidate state and commits only if every output component remains finite; rejection leaves the caller's state unchanged. The safe-kernel regression suite covers invalid inputs, no-mutation behavior, and an overflowing finite time step. FlightDynamics::propagate rejects non-positive/non-finite step sizes, invalid total durations, steps below its conservative epsilon-scaled threshold, non-advancing time, and safe-kernel rejection instead of silently continuing.

## CUDA debris screening

The CUDA kernel computes, for each satellite position, the minimum Euclidean distance to supplied debris positions at one instant. All coordinates must use the same Cartesian frame and distance unit. This is a snapshot broad-phase primitive. It does not propagate orbits, compute time of closest approach (TCA), estimate collision probability, use covariance/uncertainty, or account for object size. Its work is O(N_sat*N_debris), with one thread scanning the debris catalog serially.

make test-debris compares every GPU result against an independent CPU double-precision reference with explicit tolerances. It targets Pascal sm_61. GPU hardware validation still requires running that target on a compatible NVIDIA machine.

## Production scheduler

schedule_production is a deterministic greedy list-scheduling heuristic for a DAG of tasks on identical machines. It validates IDs, dependency references, duplicate/self dependencies, finite nonnegative durations, machine count, and cycles. The fixture test asserts makespan 28, precedence constraints, and seven invalid-input cases.

It is not an exact optimizer and does not guarantee globally minimum makespan. The fixture's value 28 is a regression expectation for this heuristic, not a proof of optimality.

## Explicitly not yet verified

- GPU execution on a GTX 1070 / CUDA sm_61.
- Time-dependent conjunction/TCA or collision probability.
- Global optimality of the production schedule.
- Lean formal proofs. The current Lean file contains tautological/evaluation checks and must not be described as a proof of physical correctness.
- End-to-end flight safety or real launch/recovery guidance.
