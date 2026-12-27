// vectord-starship: unified flight-dynamics + neural optimizer harness
// default network off. keta. DMN suppressed. pure metal.
#include "starship/flight_dynamics.h"
#include "starship/neural_optimizer.h"
#include <iostream>
#include <chrono>
#include <cmath>

using namespace VectorD::Starship;

int main() {
    std::cout << "========================================================\n";
    std::cout << "  VECTORD-STARSHIP: FLIGHT-DYNAMICS + NEURAL OPTIMIZER \n";
    std::cout << "  Status: Zero Cloud, Pure Metal, Default Network Off  \n";
    std::cout << "  KETA: DMN suppressed. Ship still catches. Elon smiles.\n";
    std::cout << "========================================================\n";

    // Initial Starship post-boostback state
    StateVector initial_ship = {
        6378.137 + 150.0, 0.0, 0.0,
        0.0, 7.8, 1.2,
        120000.0
    };
    FlightDynamics ship(initial_ship);

    // Tower target (Starbase Pad)
    StateVector tower = { 6378.137 + 0.0, 100.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

    // Neural optimizer for guidance deltas
    NeuralOptimizer optimizer(64, 0.01);

    auto start = std::chrono::high_resolution_clock::now();
    double dt = 0.1;
    for (int step = 0; step < 1000; ++step) {
        ship.propagate(dt, dt);
        optimizer.step(0.001);
        if (step % 100 == 0) {
            auto report = ship.predict_tower_catch(tower);
            std::cout << "[tick " << step << "] miss=" << report.miss_distance_km
                      << " km closing=" << report.closing_velocity_kms
                      << " kms catchable=" << (report.catchable ? "YES" : "no") << "\n";
        }
    }
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> elapsed = end - start;

    auto final_report = ship.predict_tower_catch(tower);
    auto final_state = ship.get_state();

    std::cout << "[SIMULATION COMPLETE]\n";
    std::cout << "  Elapsed: " << elapsed.count() << " ms\n";
    std::cout << "  Final Pos: (" << final_state.x << ", " << final_state.y << ", " << final_state.z << ") km\n";
    std::cout << "  Final Vel Mag: " << std::sqrt(final_state.vx*final_state.vx + final_state.vy*final_state.vy + final_state.vz*final_state.vz) << " km/s\n";
    std::cout << "  Tower Miss Delta: " << final_report.miss_distance_km << " km\n";
    std::cout << "  Catchable: " << (final_report.catchable ? "YES" : "no") << "\n";
    std::cout << "[ELON-SMILE-CHECK] Default network off. Keta mode. Deterministic offline guidance kernel active. Ship still flies.\n";
    return 0;
}
