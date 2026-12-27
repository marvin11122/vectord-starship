// Memory-boundary canary test: kernel must not write outside the 7 doubles.
#include "starship/flight_dynamics.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace VectorD::Starship;

int main() {
    constexpr size_t PAD = 64;
    alignas(64) unsigned char arena[sizeof(StateVector) + 2 * PAD];
    std::memset(arena, 0xAB, sizeof(arena));
    StateVector* sv = reinterpret_cast<StateVector*>(arena + PAD);
    *sv = {6500.0, 100.0, 50.0, 0.5, 7.5, 0.2, 100000.0};

    unsigned char before_pre[PAD] = {0};
    unsigned char before_post[PAD] = {0};
    std::memcpy(before_pre, arena, PAD);
    std::memcpy(before_post, arena + PAD + sizeof(StateVector), PAD);

    StateVector original = *sv;
    bool ok = propagate_step_safe(sv, 0.1, MU_EARTH, J2_EARTH, RE_EARTH);
    if (!ok) { std::fprintf(stderr, "CANARY FAIL: kernel rejected valid state\n"); return 1; }

    int pre_dirty = 0, post_dirty = 0;
    for (size_t i = 0; i < PAD; ++i) {
        if (before_pre[i] != arena[i]) ++pre_dirty;
        if (before_post[i] != arena[PAD + sizeof(StateVector) + i]) ++post_dirty;
    }

    if (pre_dirty || post_dirty) {
        std::fprintf(stderr, "CANARY FAIL: %d pre %d post bytes changed outside state\n", pre_dirty, post_dirty);
        return 1;
    }

    // Also verify all seven doubles changed as expected by one step (positions advanced).
    StateVector ref = original;
    // reference semi-implicit euler one step
    const double r2 = ref.x*ref.x+ref.y*ref.y+ref.z*ref.z;
    const double r = std::sqrt(r2), r3=r2*r, r5=r3*r2;
    const double base=-MU_EARTH/r3;
    const double z2r2=(ref.z*ref.z)/r2;
    const double j2f=-1.5*J2_EARTH*MU_EARTH*RE_EARTH*RE_EARTH/r5;
    const double xy=1.0-5.0*z2r2;
    ref.vx += (base*ref.x + j2f*ref.x*xy)*0.1;
    ref.vy += (base*ref.y + j2f*ref.y*xy)*0.1;
    ref.vz += (base*ref.z + j2f*ref.z*(3.0-5.0*z2r2))*0.1;
    ref.x += ref.vx*0.1; ref.y += ref.vy*0.1; ref.z += ref.vz*0.1;

    const double dx=sv->x-ref.x, dy=sv->y-ref.y, dz=sv->z-ref.z;
    const double dvx=sv->vx-ref.vx, dvy=sv->vy-ref.vy, dvz=sv->vz-ref.vz;
    const double err = std::sqrt(dx*dx+dy*dy+dz*dz+dvx*dvx+dvy*dvy+dvz*dvz);
    if (!std::isfinite(err) || err > 1e-12) {
        std::fprintf(stderr, "CANARY FAIL: state drift err=%.3g\n", err);
        return 1;
    }
    std::printf("CANARY PASS: no out-of-bounds writes; 6-component drift err=%.3g\n", err);
    return 0;
}
