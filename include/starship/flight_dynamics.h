// VECTORD STARSHIP
// Flight-dynamics kernel: orbital propagation with J2, burn guidance, tower-catch prediction
// C++20, SSE4.2, zero-dependency. Target: T7500 (Westmere SSE4.2) + GTX 1070 (Pascal sm_61)

#pragma once
#include <cstdint>
#include <cmath>
#include <vector>

namespace VectorD::Starship {

constexpr double MU_EARTH = 398600.4418;       // km^3/s^2
constexpr double RE_EARTH = 6378.137;           // km
constexpr double J2_EARTH = 1.08262668e-3;

struct alignas(64) StateVector {
    double x, y, z;
    double vx, vy, vz;
    double mass;
};

struct BurnDelta {
    double dvx, dvy, dvz;
    double duration_s;
    double propellant_kg;
};

struct CatchReport {
    double miss_distance_km;
    double closing_velocity_kms;
    double time_to_intercept_s;
    bool catchable;
};

extern "C" {
    __attribute__((visibility("default")))
    // Returns false without modifying state when any argument/state is invalid.
    bool propagate_step_safe(VectorD::Starship::StateVector* state, double dt, double mu, double j2, double re);
}

// The current assembly-backed step is semi-implicit (symplectic) Euler, not Velocity Verlet.
class FlightDynamics {
public:
    FlightDynamics(const StateVector& initial, double mu = MU_EARTH);
    void propagate(double dt, double total_time_s);
    void apply_burn(const BurnDelta& burn, double dt);
    CatchReport predict_tower_catch(const StateVector& tower, double closure_threshold_kms = 0.5) const;
    StateVector get_state() const;
private:
    StateVector state_;
    double mu_;
    void accel(double& ax, double& ay, double& az) const;
};

} // namespace VectorD::Starship
