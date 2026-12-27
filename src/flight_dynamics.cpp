#include "starship/flight_dynamics.h"
#include <cmath>
#include <unistd.h>
#include <stdlib.h>
#include <sys/auxv.h>
#include <stdio.h>
#include <cstdint>

// 1. Runtime Environment Sanitization constructor
__attribute__((constructor)) static void secure_library_init(void) {
    unsigned long secure_flag = getauxval(AT_SECURE);
    if (secure_flag == 0) {
        unsetenv("LD_PRELOAD");
        unsetenv("LD_LIBRARY_PATH");
        unsetenv("LD_AUDIT");
    }
}

extern "C" {
    void propagate_step_asm_internal(VectorD::Starship::StateVector* state, double dt, double mu, double j2, double re);

    // 3. Hardened entry wrapper with pointer, alignment, and NaN sanity checks
    __attribute__((visibility("default")))
    void propagate_step_safe(VectorD::Starship::StateVector* state, double dt, double mu, double j2, double re) {
        if (!state) return;
        if (reinterpret_cast<uintptr_t>(state) % 64 != 0) return;
        if (__builtin_isnan(state->x) || __builtin_isnan(state->y) || __builtin_isnan(state->z) ||
            __builtin_isinf(state->x) || __builtin_isinf(state->y) || __builtin_isinf(state->z)) {
            state->x = 0.0; state->y = 0.0; state->z = 0.0;
            return;
        }
        propagate_step_asm_internal(state, dt, mu, j2, re);
    }
}

namespace VectorD::Starship {

FlightDynamics::FlightDynamics(const StateVector& initial, double mu)
    : state_(initial), mu_(mu) {}

void FlightDynamics::accel(double& ax, double& ay, double& az) const {
    double r2 = state_.x*state_.x + state_.y*state_.y + state_.z*state_.z;
    double r = std::sqrt(r2);
    double r3 = r2 * r;
    double r5 = r3 * r2;
    double factor = -mu_ / r3;

    double z2 = state_.z * state_.z;
    double j2factor = -1.5 * J2_EARTH * mu_ * RE_EARTH * RE_EARTH / r5;
    double term = 1.0 - 5.0 * z2 / r2;

    ax = factor * state_.x + j2factor * state_.x * term;
    ay = factor * state_.y + j2factor * state_.y * term;
    az = factor * state_.z + j2factor * state_.z * (3.0 - 5.0 * z2 / r2);
}

void FlightDynamics::propagate(double dt, double total_time_s) {
    double t = 0.0;
    while (t < total_time_s) {
        double step = (dt < total_time_s - t) ? dt : total_time_s - t;
        propagate_step_safe(&state_, step, mu_, J2_EARTH, RE_EARTH);
        t += step;
    }
}

void FlightDynamics::apply_burn(const BurnDelta& burn, double dt) {
    double impulse = burn.duration_s > 0 ? burn.duration_s : dt;
    state_.vx += burn.dvx * impulse;
    state_.vy += burn.dvy * impulse;
    state_.vz += burn.dvz * impulse;
    state_.mass -= burn.propellant_kg * impulse;
}

CatchReport FlightDynamics::predict_tower_catch(const StateVector& tower, double closure_threshold_kms) const {
    CatchReport report;
    double dx = tower.x - state_.x;
    double dy = tower.y - state_.y;
    double dz = tower.z - state_.z;
    double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

    double rvx = tower.vx - state_.vx;
    double rvy = tower.vy - state_.vy;
    double rvz = tower.vz - state_.vz;
    double closing = std::sqrt(rvx*rvx + rvy*rvy + rvz*rvz);

    report.miss_distance_km = dist;
    report.closing_velocity_kms = closing;
    report.time_to_intercept_s = (closing > 1e-9) ? dist / closing : 0.0;
    report.catchable = (dist < closure_threshold_kms * 10.0) && (closing < closure_threshold_kms);
    return report;
}

StateVector FlightDynamics::get_state() const { return state_; }

} // namespace VectorD::Starship
