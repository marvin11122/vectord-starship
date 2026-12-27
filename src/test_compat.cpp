// ASM kernel vs pure C++ Velocity Verlet compatibility test
#include "starship/flight_dynamics.h"
#include <iostream>
#include <cmath>

using namespace VectorD::Starship;

static void cpp_verlet(StateVector& s, double dt, double mu, double j2, double re) {
    double r2 = s.x*s.x + s.y*s.y + s.z*s.z;
    double r = std::sqrt(r2);
    double r3 = r2 * r;
    double r5 = r3 * r2;
    double factor = -mu / r3;
    double z2 = s.z * s.z;
    double j2factor = -1.5 * j2 * mu * re * re / r5;
    double term = 1.0 - 5.0 * z2 / r2;
    
    double ax0 = factor * s.x + j2factor * s.x * term;
    double ay0 = factor * s.y + j2factor * s.y * term;
    double az0 = factor * s.z + j2factor * s.z * (3.0 - 5.0 * z2 / r2);
    
    s.vx += ax0 * dt * 0.5;
    s.vy += ay0 * dt * 0.5;
    s.vz += az0 * dt * 0.5;
    
    s.x += s.vx * dt;
    s.y += s.vy * dt;
    s.z += s.vz * dt;
    
    r2 = s.x*s.x + s.y*s.y + s.z*s.z;
    r = std::sqrt(r2);
    r3 = r2 * r;
    r5 = r3 * r2;
    factor = -mu / r3;
    z2 = s.z * s.z;
    j2factor = -1.5 * j2 * mu * re * re / r5;
    term = 1.0 - 5.0 * z2 / r2;
    
    double ax1 = factor * s.x + j2factor * s.x * term;
    double ay1 = factor * s.y + j2factor * s.y * term;
    double az1 = factor * s.z + j2factor * s.z * (3.0 - 5.0 * z2 / r2);
    
    s.vx += ax1 * dt * 0.5;
    s.vy += ay1 * dt * 0.5;
    s.vz += az1 * dt * 0.5;
}

int main() {
    StateVector s_asm = {6500.0, 100.0, 50.0, 0.5, 7.5, 0.2, 100000.0};
    StateVector s_cpp = s_asm;
    
    for (int i = 0; i < 1000; ++i) {
        propagate_step_safe(&s_asm, 0.1, MU_EARTH, J2_EARTH, RE_EARTH);
        cpp_verlet(s_cpp, 0.1, MU_EARTH, J2_EARTH, RE_EARTH);
    }
    
    double dx = s_asm.x - s_cpp.x;
    double dy = s_asm.y - s_cpp.y;
    double dz = s_asm.z - s_cpp.z;
    double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
    
    double dvx = s_asm.vx - s_cpp.vx;
    double dvy = s_asm.vy - s_cpp.vy;
    double dvz = s_asm.vz - s_cpp.vz;
    double dvel = std::sqrt(dvx*dvx + dvy*dvy + dvz*dvz);
    
    std::cout << "[ASM vs Verlet] position delta: " << dist << " km\n";
    std::cout << "[ASM vs Verlet] velocity delta: " << dvel << " km/s\n";
    std::cout << (dist < 5.0 && dvel < 0.05 ? "[COMPAT] PASS" : "[COMPAT] FAIL") << "\n";
    return (dist < 5.0 && dvel < 0.05) ? 0 : 1;
}