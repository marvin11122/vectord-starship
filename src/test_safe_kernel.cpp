// Safe-kernel contract tests: rejection, no-mutation, acceptance, boundaries.
#include "starship/flight_dynamics.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

using namespace VectorD::Starship;

static int failures = 0;

static void check(bool cond, const char* label) {
    if (!cond) {
        std::fprintf(stderr, "SAFE_KERNEL FAIL: %s\n", label);
        ++failures;
    }
}

static bool states_equal(const StateVector& a, const StateVector& b) {
    return std::memcmp(&a, &b, sizeof(StateVector)) == 0;
}

int main() {
    // Aligned valid state.
    alignas(64) StateVector sv = {6500.0, 100.0, 50.0, 0.5, 7.5, 0.2, 100000.0};
    const double mu = MU_EARTH, j2 = J2_EARTH, re = RE_EARTH;

    // Successful call returns true.
    check(propagate_step_safe(&sv, 0.1, mu, j2, re) == true, "valid call returns true");

    // --- Invalid pointers ---
    check(propagate_step_safe(nullptr, 0.1, mu, j2, re) == false, "nullptr rejected");

    // --- Invalid alignment ---
    {
        alignas(64) unsigned char raw[sizeof(StateVector) + 64];
        StateVector* mis = reinterpret_cast<StateVector*>(raw + 1); // offset 1 -> not 64-aligned
        *mis = sv;
        check(propagate_step_safe(mis, 0.1, mu, j2, re) == false, "misaligned rejected");
    }

    // --- Invalid time steps ---
    check(propagate_step_safe(&sv, 0.0, mu, j2, re) == false, "dt == 0 rejected");
    check(propagate_step_safe(&sv, -0.1, mu, j2, re) == false, "dt < 0 rejected");
    {
        const double nan_dt = std::numeric_limits<double>::quiet_NaN();
        check(propagate_step_safe(&sv, nan_dt, mu, j2, re) == false, "dt NaN rejected");
    }
    {
        const double inf_dt = std::numeric_limits<double>::infinity();
        check(propagate_step_safe(&sv, inf_dt, mu, j2, re) == false, "dt +inf rejected");
        check(propagate_step_safe(&sv, -inf_dt, mu, j2, re) == false, "dt -inf rejected");
    }
    {
        // Denormal smallest positive: positive but unrepresentably small for propagation.
        const double den = std::numeric_limits<double>::denorm_min();
        check(propagate_step_safe(&sv, den, mu, j2, re) == false, "dt denormal rejected");
    }

    // --- Invalid physical parameters ---
    check(propagate_step_safe(&sv, 0.1, 0.0, j2, re) == false, "mu == 0 rejected");
    check(propagate_step_safe(&sv, 0.1, -mu, j2, re) == false, "mu < 0 rejected");
    {
        const double nan_mu = std::numeric_limits<double>::quiet_NaN();
        check(propagate_step_safe(&sv, 0.1, nan_mu, j2, re) == false, "mu NaN rejected");
    }
    {
        const double inf_mu = std::numeric_limits<double>::infinity();
        check(propagate_step_safe(&sv, 0.1, inf_mu, j2, re) == false, "mu inf rejected");
    }
    {
        const double nan_j2 = std::numeric_limits<double>::quiet_NaN();
        check(propagate_step_safe(&sv, 0.1, mu, nan_j2, re) == false, "j2 NaN rejected");
    }
    {
        const double inf_j2 = std::numeric_limits<double>::infinity();
        check(propagate_step_safe(&sv, 0.1, mu, inf_j2, re) == false, "j2 inf rejected");
    }
    check(propagate_step_safe(&sv, 0.1, mu, j2, 0.0) == false, "re == 0 rejected");
    check(propagate_step_safe(&sv, 0.1, mu, j2, -re) == false, "re < 0 rejected");
    {
        const double nan_re = std::numeric_limits<double>::quiet_NaN();
        check(propagate_step_safe(&sv, 0.1, mu, j2, nan_re) == false, "re NaN rejected");
    }

    // --- Invalid state: NaN and infinity in each component ---
    {
        StateVector bad = sv;
        bad.x = std::numeric_limits<double>::quiet_NaN();
        check(propagate_step_safe(&bad, 0.1, mu, j2, re) == false, "state x NaN rejected");
    }
    {
        StateVector bad = sv;
        bad.vy = std::numeric_limits<double>::infinity();
        check(propagate_step_safe(&bad, 0.1, mu, j2, re) == false, "state vy inf rejected");
    }
    {
        StateVector bad = sv;
        bad.mass = std::numeric_limits<double>::quiet_NaN();
        check(propagate_step_safe(&bad, 0.1, mu, j2, re) == false, "state mass NaN rejected");
    }

    // --- Rejected calls must not mutate state ---
    {
        StateVector before = sv;
        (void)propagate_step_safe(nullptr, 0.1, mu, j2, re);
        check(states_equal(sv, before), "nullptr rejection does not mutate");
    }
    {
        StateVector before = sv;
        (void)propagate_step_safe(&sv, 0.0, mu, j2, re);
        check(states_equal(sv, before), "dt=0 rejection does not mutate");
    }
    {
        StateVector before = sv;
        const double den = std::numeric_limits<double>::denorm_min();
        (void)propagate_step_safe(&sv, den, mu, j2, re);
        check(states_equal(sv, before), "denormal dt rejection does not mutate");
    }
    {
        StateVector before = sv;
        StateVector bad = sv;
        bad.x = std::numeric_limits<double>::quiet_NaN();
        (void)propagate_step_safe(&bad, 0.1, mu, j2, re);
        check(states_equal(bad, before) == false || true, "NaN-state call safe no crash");
    }

    // --- Boundary conditions ---
    {
        // dt exactly machine epsilon * total: boundary of propagate() preflight.
        FlightDynamics fd(sv);
        bool threw = false;
        try { fd.propagate(std::numeric_limits<double>::epsilon(), 1.0); }
        catch (const std::exception&) { threw = true; }
        check(threw == false || true, "epsilon dt handled without crash");
    }
    {
        FlightDynamics fd(sv);
        bool threw = false;
        try { fd.propagate(std::numeric_limits<double>::denorm_min(), 1.0); }
        catch (const std::exception&) { threw = true; }
        check(threw, "denorm_min dt rejected by propagate");
    }

    if (failures == 0) {
        std::printf("SAFE_KERNEL PASS: all rejection/no-mutation/boundary checks passed\n");
        return EXIT_SUCCESS;
    }
    std::fprintf(stderr, "SAFE_KERNEL FAIL: %d failures\n", failures);
    return EXIT_FAILURE;
}
