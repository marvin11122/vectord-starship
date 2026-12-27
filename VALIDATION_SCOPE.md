# Validation scope: conjunction screening and production scheduling

This branch hardens two experimental components. It does not certify the complete
VECTORD STARSHIP flight stack.

## CUDA debris screening

`conjunction_screen_kernel` computes, for each satellite position, the minimum
Euclidean distance to the supplied debris positions at one instant:

\[
d_i = \min_j \|s_i-d_j\|_2.
\]

All coordinates must be expressed in the same Cartesian frame and distance unit.
The kernel is a snapshot broad-phase primitive. It does **not** propagate orbits,
compute time of closest approach (TCA), estimate collision probability, use
covariance/uncertainty, or account for object size. Its work is
\(O(N_{sat}N_{debris})\), with one thread scanning the debris catalog serially.

The CUDA test compares every satellite output with an independent CPU double-
precision reference and fails on a tolerance violation. The test is built for
Pascal `sm_61` by `make test-debris`. A successful compile/run on a machine with
a compatible NVIDIA toolchain and GPU is still required before claiming hardware
validation.

## Production scheduler

`schedule_production` is a deterministic greedy list-scheduling heuristic for
a DAG of tasks on identical machines. It validates IDs, dependency references,
duplicate/self dependencies, finite nonnegative durations, machine count, and
cycles. The fixture test asserts its expected makespan of 28 and checks precedence
constraints and invalid-input cases.

The algorithm is **not** an exact optimizer and does not guarantee globally
minimum makespan. The fixture's value 28 is a regression expectation for this
heuristic, not a proof of optimality.

## Reproduction

- `make test-supply`: compile and run the scheduler regression tests.
- `make test-debris`: compile and run the CUDA-vs-CPU screening test with
  `nvcc` targeting `sm_61`.
- `make test`: currently runs the CPU scheduler test only.

No result from these focused tests should be generalized to NASM/C++ orbital
propagation equivalence, physical conjunction prediction, Lean formal
verification, or end-to-end flight safety.
