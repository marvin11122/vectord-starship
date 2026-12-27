#include "starship/flight_dynamics.h"

namespace VectorD::Starship {

FlightDynamics::FlightDynamics(const StateVector& initial, double mu)
    : state_(initial), mu_(mu) {}

void FlightDynamics::accel(double& ax, double& ay, double& az) const {
    double r2 = state_.x*state_.x + state_.y*state_.y + state_.z*state_.z;
    double r = std::sqrt(r2);
    double r3 = r2 * r;
    double r5 = r3 * r2;
    double factor = -mu_ / r3;

    // J2 perturbation accelerations (ECEF frame)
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

        // Velocity Verlet
        double ax0, ay0, az0;
        accel(ax0, ay0, az0);

        state_.vx += ax0 * step * 0.5;
        state_.vy += ay0 * step * 0.5;
        state_.vz += az0 * step * 0.5;

        state_.x += state_.vx * step;
        state_.y += state_.vy * step;
        state_.z += state_.vz * step;

        double ax1, ay1, az1;
        accel(ax1, ay1, az1);

        state_.vx += ax1 * step * 0.5;
        state_.vy += ay1 * step * 0.5;
        state_.vz += az1 * step * 0.5;

        t += step;
    }
}

void FlightDynamics::apply_burn(const BurnDelta& burn, double dt) {
    double impulse = burn.duration_s > 0 ? burn.duration_s : dt;
    double dvx = burn.dvx * impulse;
    double dvy = burn.dvy * impulse;
    double dvz = burn.dvz * impulse;
    state_.vx += dvx;
    state_.vy += dvy;
    state_.vz += dvz;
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