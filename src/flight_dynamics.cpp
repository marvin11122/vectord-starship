#include "starship/flight_dynamics.h"
#include <cmath>
#include <unistd.h>
#include <stdlib.h>
#include <sys/auxv.h>
#include <stdio.h>
#include <cstdint>
#include <stdexcept>
#include <limits>

// Runtime environment sanitization is best-effort only: constructors run after
// the dynamic loader has processed LD_PRELOAD and are not a preload defense.
__attribute__((constructor)) static void secure_library_init(void) {
    const unsigned long secure_flag = getauxval(AT_SECURE);
    if (secure_flag == 0) {
        unsetenv("LD_PRELOAD");
        unsetenv("LD_LIBRARY_PATH");
        unsetenv("LD_AUDIT");
    }
}

extern "C" {
    void propagate_step_asm_internal(VectorD::Starship::StateVector* state, double dt, double mu, double j2, double re);

    __attribute__((visibility("default")))
    bool propagate_step_safe(VectorD::Starship::StateVector* state, double dt, double mu, double j2, double re) {
        if (!state || reinterpret_cast<uintptr_t>(state) % 64U != 0U) return false;
        // dt must be a positive normal number: zero, negative, NaN, inf, and denormals
        // (positive but unrepresentably small) are rejected.
        if (!std::isnormal(dt) || dt <= 0.0) return false;
        if (!std::isnormal(mu) || mu <= 0.0) return false;
        if (!std::isfinite(j2) || j2 < 0.0) return false;
        if (!std::isnormal(re) || re <= 0.0) return false;
        if (!std::isfinite(state->x) || !std::isfinite(state->y) || !std::isfinite(state->z) ||
            !std::isfinite(state->vx) || !std::isfinite(state->vy) || !std::isfinite(state->vz) ||
            !std::isfinite(state->mass)) return false;
        // Exact origin singularity: reject instead of silently no-op propagating.
        const double r2 = state->x*state->x + state->y*state->y + state->z*state->z;
        if (!std::isfinite(r2) || r2 == 0.0) return false;
        // Underflow guards: r3 = r2*sqrt(r2) feeds -mu/r3; r5 = r2*r3 feeds the J2 term.
        // If either underflows to zero/denormal the kernel divides by zero -> inf/NaN state.
        const double r = std::sqrt(r2);
        const double r3 = r2 * r;
        const double r5 = r2 * r3;
        if (!std::isnormal(r3) || !std::isnormal(r5)) return false;
        // Overflow guards: -mu/r3 and 1.5*j2*mu*re^2/r5 must stay finite.
        const double j2_num = 1.5 * j2 * mu * re * re;
        if (r3 < mu / std::numeric_limits<double>::max() ||
            r5 < j2_num / std::numeric_limits<double>::max()) return false;
        // Run the assembly kernel on an aligned candidate. If arithmetic
        // overflows, reject atomically instead of exposing a partially updated
        // state containing infinities or NaNs.
        VectorD::Starship::StateVector candidate = *state;
        propagate_step_asm_internal(&candidate, dt, mu, j2, re);
        if (!std::isfinite(candidate.x) || !std::isfinite(candidate.y) ||
            !std::isfinite(candidate.z) || !std::isfinite(candidate.vx) ||
            !std::isfinite(candidate.vy) || !std::isfinite(candidate.vz) ||
            !std::isfinite(candidate.mass)) return false;
        *state = candidate;
        return true;
    }
}

namespace VectorD::Starship {

FlightDynamics::FlightDynamics(const StateVector& initial, double mu)
    : state_(initial), mu_(mu) {}

void FlightDynamics::accel(double& ax, double& ay, double& az) const {
    const double r2 = state_.x*state_.x + state_.y*state_.y + state_.z*state_.z;
    const double r = std::sqrt(r2);
    const double r3 = r2 * r;
    const double r5 = r3 * r2;
    const double factor = -mu_ / r3;

    const double z2 = state_.z * state_.z;
    const double j2factor = -1.5 * J2_EARTH * mu_ * RE_EARTH * RE_EARTH / r5;
    const double term = 1.0 - 5.0 * z2 / r2;

    ax = factor * state_.x + j2factor * state_.x * term;
    ay = factor * state_.y + j2factor * state_.y * term;
    az = factor * state_.z + j2factor * state_.z * (3.0 - 5.0 * z2 / r2);
}

void FlightDynamics::propagate(double dt, double total_time_s) {
    if (!std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("propagate: dt must be finite and > 0");
    if (!std::isfinite(total_time_s) || total_time_s < 0.0)
        throw std::invalid_argument("propagate: total_time_s must be finite and >= 0");
    if (!std::isfinite(mu_) || mu_ <= 0.0)
        throw std::invalid_argument("propagate: mu must be finite and > 0");
    // Ensure dt remains representable as a time increment even near total_time_s.
    // Otherwise the loop could require an impractical number of iterations before
    // floating-point addition finally stops advancing.
    if (total_time_s > 0.0 &&
        dt <= std::numeric_limits<double>::epsilon() * total_time_s)
        throw std::invalid_argument("propagate: dt is too small relative to total duration");

    double t = 0.0;
    while (t < total_time_s) {
        const double step = (dt < total_time_s - t) ? dt : total_time_s - t;
        if (!(step > 0.0) || !std::isfinite(step))
            throw std::runtime_error("propagate: invalid integration step");
        const double next_t = t + step;
        if (!(next_t > t) || !std::isfinite(next_t))
            throw std::runtime_error("propagate: integration step cannot advance time");
        if (!propagate_step_safe(&state_, step, mu_, J2_EARTH, RE_EARTH))
            throw std::runtime_error("propagate: state or step rejected by safe kernel");
        t = next_t;
    }
}

void FlightDynamics::apply_burn(const BurnDelta& burn, double dt) {
    const double impulse = burn.duration_s > 0 ? burn.duration_s : dt;
    state_.vx += burn.dvx * impulse;
    state_.vy += burn.dvy * impulse;
    state_.vz += burn.dvz * impulse;
    state_.mass -= burn.propellant_kg * impulse;
}

CatchReport FlightDynamics::predict_tower_catch(const StateVector& tower, double closure_threshold_kms) const {
    CatchReport report;
    const double dx = tower.x - state_.x;
    const double dy = tower.y - state_.y;
    const double dz = tower.z - state_.z;
    const double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

    const double rvx = tower.vx - state_.vx;
    const double rvy = tower.vy - state_.vy;
    const double rvz = tower.vz - state_.vz;
    const double closing = std::sqrt(rvx*rvx + rvy*rvy + rvz*rvz);

    report.miss_distance_km = dist;
    report.closing_velocity_kms = closing;
    report.time_to_intercept_s = (closing > 1e-9) ? dist / closing : 0.0;
    report.catchable = (dist < closure_threshold_kms * 10.0) && (closing < closure_threshold_kms);
    return report;
}

StateVector FlightDynamics::get_state() const { return state_; }

} // namespace VectorD::Starship
