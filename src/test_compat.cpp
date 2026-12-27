// NASM SSE2 kernel vs independent scalar C++ semi-implicit Euler reference.
#include "starship/flight_dynamics.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <stdexcept>

using namespace VectorD::Starship;

static void reference_step(StateVector& s, double dt, double mu, double j2, double re) {
    const double r2 = s.x*s.x + s.y*s.y + s.z*s.z;
    const double r = std::sqrt(r2);
    const double r3 = r2*r;
    const double r5 = r3*r2;
    const double base = -mu/r3;
    const double z2_r2 = (s.z*s.z)/r2;
    const double j2_factor = -1.5*j2*mu*re*re/r5;
    const double xy_term = 1.0 - 5.0*z2_r2;

    const double ax = base*s.x + j2_factor*s.x*xy_term;
    const double ay = base*s.y + j2_factor*s.y*xy_term;
    const double az = base*s.z + j2_factor*s.z*(3.0 - 5.0*z2_r2);

    s.vx += ax*dt;
    s.vy += ay*dt;
    s.vz += az*dt;
    s.x += s.vx*dt;
    s.y += s.vy*dt;
    s.z += s.vz*dt;
}

static double max_abs_state_error(const StateVector& a, const StateVector& b) {
    const double d[] = {
        std::fabs(a.x-b.x), std::fabs(a.y-b.y), std::fabs(a.z-b.z),
        std::fabs(a.vx-b.vx), std::fabs(a.vy-b.vy), std::fabs(a.vz-b.vz)
    };
    double out = 0.0;
    for (double v : d) if (v > out) out = v;
    return out;
}

int main() {
    constexpr double dt = 0.1;
    constexpr unsigned steps = 1000U;
    constexpr double tolerance = 2.0e-8;

    StateVector asm_state = {6500.0, 100.0, 50.0, 0.5, 7.5, 0.2, 100000.0};
    StateVector ref_state = asm_state;

    for (unsigned i = 0; i < steps; ++i) {
        if (!propagate_step_safe(&asm_state, dt, MU_EARTH, J2_EARTH, RE_EARTH)) {
            std::fprintf(stderr, "ASM_CPP FAIL: safe kernel rejected valid test state\\n");
            return EXIT_FAILURE;
        }
        reference_step(ref_state, dt, MU_EARTH, J2_EARTH, RE_EARTH);
    }

    // Invalid input must be reported and must not mutate the state.
    const StateVector before_invalid = asm_state;
    if (propagate_step_safe(&asm_state, 0.0, MU_EARTH, J2_EARTH, RE_EARTH) ||
        max_abs_state_error(asm_state, before_invalid) != 0.0) {
        std::fprintf(stderr, "SAFE_KERNEL FAIL: invalid dt was not rejected atomically\\n");
        return EXIT_FAILURE;
    }

    // A positive dt too small to advance the accumulated time must throw, not spin forever.
    const StateVector stalled_initial = {6500.0, 100.0, 50.0, 0.5, 7.5, 0.2, 100000.0};
    FlightDynamics stalled(stalled_initial);
    bool stalled_rejected = false;
    try {
        stalled.propagate(std::numeric_limits<double>::denorm_min(), 1.0);
    } catch (const std::exception&) {
        stalled_rejected = true;
    }
    if (!stalled_rejected) {
        std::fprintf(stderr, "PROPAGATE FAIL: non-advancing time step was not rejected\\n");
        return EXIT_FAILURE;
    }

    const double error = max_abs_state_error(asm_state, ref_state);
    if (!std::isfinite(error) || error > tolerance) {
        std::fprintf(stderr, "ASM_CPP FAIL: max_abs_state_error=%.17g tolerance=%.3g\n",
                     error, tolerance);
        return EXIT_FAILURE;
    }

    std::printf("ASM_CPP PASS: %u steps, dt=%.3f s, max_abs_state_error=%.3g\n",
                steps, dt, error);
    return EXIT_SUCCESS;
}
