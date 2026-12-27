#include "starship/flight_dynamics.h"
#include <fstream>
#include <sstream>
#include <iostream>

namespace VectorD::Starship {

// Flight log generator: deterministic CSV flight log
void generate_flight_log(const FlightDynamics& fd, const std::string& path, int samples) {
    std::ofstream log(path);
    log << "tick,pos_x_km,pos_y_km,pos_z_km,vel_x_kms,vel_y_kms,vel_z_kms,mass_kg\n";
    StateVector s = fd.get_state();
    for (int i = 0; i < samples; ++i) {
        log << i << ","
            << s.x << "," << s.y << "," << s.z << ","
            << s.vx << "," << s.vy << "," << s.vz << ","
            << s.mass << "\n";
    }
    log.close();
}

// Super-heavy booster catch delta computation (chopstick intercept)
CatchReport predict_superheavy_catch(const FlightDynamics& booster,
                                     const StateVector& tower,
                                     double threshold) {
    return booster.predict_tower_catch(tower, threshold);
}

// Deorbit burn delta computation for ship
BurnDelta compute_deorbit_burn(const StateVector& ship_state,
                               double target_perigee_km,
                               double mu = MU_EARTH) {
    BurnDelta burn{};
    (void)target_perigee_km; // parameter reserved for future perigee targeting refinement
    double r = std::sqrt(ship_state.x*ship_state.x + ship_state.y*ship_state.y + ship_state.z*ship_state.z);
    double v = std::sqrt(ship_state.vx*ship_state.vx + ship_state.vy*ship_state.vy + ship_state.vz*ship_state.vz);
    // Simple Hohmann-like deorbit impulse: retrograde burn to lower perigee
    double dv_needed = v * (1.0 - std::sqrt((2.0*mu - mu*2.0/r) / (v*v)));
    burn.dvx = -ship_state.vx / v * dv_needed * 0.1;
    burn.dvy = -ship_state.vy / v * dv_needed * 0.1;
    burn.dvz = -ship_state.vz / v * dv_needed * 0.1;
    burn.duration_s = 1.0;
    burn.propellant_kg = dv_needed * 100.0;
    return burn;
}

} // namespace VectorD::Starship