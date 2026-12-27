// Safe-kernel contract tests: rejection, no-mutation, and time-step boundaries.
#include "starship/flight_dynamics.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>

using namespace VectorD::Starship;

static int failures = 0;

static void check(bool condition, const char* label) {
    if (!condition) {
        std::fprintf(stderr, "SAFE_KERNEL FAIL: %s\n", label);
        ++failures;
    }
}

static bool matches_snapshot(const StateVector& state, const unsigned char* snapshot) {
    return std::memcmp(&state, snapshot, sizeof(StateVector)) == 0;
}

int main() {
    alignas(64) StateVector state = {
        6500.0, 100.0, 50.0, 0.5, 7.5, 0.2, 100000.0
    };
    const double mu = MU_EARTH;
    const double j2 = J2_EARTH;
    const double re = RE_EARTH;

    check(propagate_step_safe(&state, 0.1, mu, j2, re),
          "valid call returns true");

    check(!propagate_step_safe(nullptr, 0.1, mu, j2, re),
          "nullptr rejected");

    // Supply storage that is sufficiently aligned for the byte copy, but not
    // for StateVector. The wrapper must reject the address before dereferencing it.
    {
        alignas(64) unsigned char storage[sizeof(StateVector) + 64] = {};
        unsigned char* const bytes = storage + 8;
        std::memcpy(bytes, &state, sizeof(state));
        StateVector* const misaligned = reinterpret_cast<StateVector*>(bytes);
        unsigned char snapshot[sizeof(StateVector)];
        std::memcpy(snapshot, bytes, sizeof(snapshot));
        check(!propagate_step_safe(misaligned, 0.1, mu, j2, re),
              "misaligned pointer rejected");
        check(std::memcmp(snapshot, bytes, sizeof(snapshot)) == 0,
              "misaligned rejection does not mutate storage");
    }

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const double denorm = std::numeric_limits<double>::denorm_min();

    check(!propagate_step_safe(&state, 0.0, mu, j2, re), "zero dt rejected");
    check(!propagate_step_safe(&state, -0.1, mu, j2, re), "negative dt rejected");
    check(!propagate_step_safe(&state, nan, mu, j2, re), "NaN dt rejected");
    check(!propagate_step_safe(&state, inf, mu, j2, re), "positive infinity dt rejected");
    check(!propagate_step_safe(&state, -inf, mu, j2, re), "negative infinity dt rejected");
    check(!propagate_step_safe(&state, denorm, mu, j2, re), "denormal dt rejected");

    check(!propagate_step_safe(&state, 0.1, 0.0, j2, re), "zero mu rejected");
    check(!propagate_step_safe(&state, 0.1, -mu, j2, re), "negative mu rejected");
    check(!propagate_step_safe(&state, 0.1, nan, j2, re), "NaN mu rejected");
    check(!propagate_step_safe(&state, 0.1, inf, j2, re), "infinite mu rejected");
    check(!propagate_step_safe(&state, 0.1, mu, nan, re), "NaN J2 rejected");
    check(!propagate_step_safe(&state, 0.1, mu, inf, re), "infinite J2 rejected");
    check(!propagate_step_safe(&state, 0.1, mu, -j2, re), "negative J2 rejected");
    check(!propagate_step_safe(&state, 0.1, mu, j2, 0.0), "zero equatorial radius rejected");
    check(!propagate_step_safe(&state, 0.1, mu, j2, -re), "negative equatorial radius rejected");
    check(!propagate_step_safe(&state, 0.1, mu, j2, nan), "NaN equatorial radius rejected");
    check(!propagate_step_safe(&state, 0.1, mu, j2, inf), "infinite equatorial radius rejected");

    // Every state field is independently checked for non-finite values.
    for (unsigned field = 0; field < 7; ++field) {
        StateVector bad = state;
        double* const values[] = {&bad.x, &bad.y, &bad.z, &bad.vx, &bad.vy, &bad.vz, &bad.mass};
        *values[field] = (field % 2U == 0U) ? nan : inf;
        unsigned char before[sizeof(StateVector)];
        std::memcpy(before, &bad, sizeof(bad));
        check(!propagate_step_safe(&bad, 0.1, mu, j2, re),
              "non-finite state component rejected");
        check(matches_snapshot(bad, before),
              "rejected non-finite state remains unchanged");
    }

    // A finite but enormous step can overflow the position update. The safe
    // wrapper must reject the candidate and preserve the caller's original state.
    {
        unsigned char before[sizeof(StateVector)];
        std::memcpy(before, &state, sizeof(state));
        check(!propagate_step_safe(&state, std::numeric_limits<double>::max(),
                                   mu, j2, re),
              "overflowing finite dt rejected");
        check(matches_snapshot(state, before),
              "overflow rejection leaves original state unchanged");
    }

    // Rejected calls must leave valid state bytes untouched.
    {
        unsigned char before[sizeof(StateVector)];
        std::memcpy(before, &state, sizeof(state));
        check(!propagate_step_safe(&state, 0.0, mu, j2, re),
              "invalid dt rejected for no-mutation test");
        check(matches_snapshot(state, before), "invalid dt does not mutate state");
    }
    {
        unsigned char before[sizeof(StateVector)];
        std::memcpy(before, &state, sizeof(state));
        check(!propagate_step_safe(&state, denorm, mu, j2, re),
              "denormal dt rejected for no-mutation test");
        check(matches_snapshot(state, before), "denormal dt does not mutate state");
    }

    // propagate() uses dt <= epsilon * duration as its conservative
    // non-progress / impractical-step guard. Equality must be rejected.
    {
        FlightDynamics dynamics(state);
        bool threw = false;
        try {
            dynamics.propagate(std::numeric_limits<double>::epsilon(), 1.0);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, "dt at epsilon-duration threshold is rejected");
    }
    {
        FlightDynamics dynamics(state);
        bool threw = false;
        try {
            dynamics.propagate(denorm, 1.0);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, "denorm_min dt is rejected before entering loop");
    }
    {
        // Zero-duration propagation is a no-op; it must not attempt a step.
        FlightDynamics dynamics(state);
        try {
            dynamics.propagate(denorm, 0.0);
        } catch (...) {
            check(false, "zero-duration propagation should be a no-op");
        }
    }

    if (failures != 0) {
        std::fprintf(stderr, "SAFE_KERNEL FAIL: %d failed checks\n", failures);
        return EXIT_FAILURE;
    }
    std::printf("SAFE_KERNEL PASS: all rejection, atomicity, and boundary checks passed\n");
    return EXIT_SUCCESS;
}
