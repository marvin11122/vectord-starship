// Independent RK4 reference and first-order convergence check for the NASM step.
#include "starship/flight_dynamics.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace VectorD::Starship;
using Vec6 = std::array<double, 6>;

static Vec6 pack(const StateVector& s) {
    return {s.x, s.y, s.z, s.vx, s.vy, s.vz};
}

static StateVector unpack(const Vec6& v) {
    return {v[0], v[1], v[2], v[3], v[4], v[5], 100000.0};
}

static Vec6 derivative(const Vec6& s) {
    const double x=s[0], y=s[1], z=s[2];
    const double r2=x*x+y*y+z*z;
    const double r=std::sqrt(r2);
    const double r3=r2*r, r5=r3*r2;
    const double base=-MU_EARTH/r3;
    const double j2f=-1.5*J2_EARTH*MU_EARTH*RE_EARTH*RE_EARTH/r5;
    const double q=1.0-5.0*z*z/r2;
    return {s[3], s[4], s[5],
            base*x+j2f*x*q,
            base*y+j2f*y*q,
            base*z+j2f*z*(3.0-5.0*z*z/r2)};
}

static Vec6 add_scaled(const Vec6& a, const Vec6& b, double h) {
    Vec6 out{};
    for (unsigned i=0; i<6; ++i) out[i]=a[i]+h*b[i];
    return out;
}

static Vec6 rk4_step(const Vec6& s, double h) {
    const Vec6 k1=derivative(s);
    const Vec6 k2=derivative(add_scaled(s,k1,h*0.5));
    const Vec6 k3=derivative(add_scaled(s,k2,h*0.5));
    const Vec6 k4=derivative(add_scaled(s,k3,h));
    Vec6 out{};
    for (unsigned i=0; i<6; ++i)
        out[i]=s[i]+(h/6.0)*(k1[i]+2.0*k2[i]+2.0*k3[i]+k4[i]);
    return out;
}

static Vec6 integrate_rk4(Vec6 s, double h, unsigned steps) {
    for (unsigned i=0; i<steps; ++i) s=rk4_step(s,h);
    return s;
}

static StateVector integrate_asm(StateVector s, double h, unsigned steps) {
    for (unsigned i=0; i<steps; ++i)
        propagate_step_safe(&s,h,MU_EARTH,J2_EARTH,RE_EARTH);
    return s;
}

static double position_error(const StateVector& a, const Vec6& b) {
    const double dx=a.x-b[0], dy=a.y-b[1], dz=a.z-b[2];
    return std::sqrt(dx*dx+dy*dy+dz*dz);
}

static double velocity_error(const StateVector& a, const Vec6& b) {
    const double dx=a.vx-b[3], dy=a.vy-b[4], dz=a.vz-b[5];
    return std::sqrt(dx*dx+dy*dy+dz*dz);
}

int main() {
    constexpr double total_s=60.0;
    constexpr double ref_dt=0.001;
    constexpr unsigned ref_steps=60000U;
    constexpr double coarse_dt=0.2;
    constexpr unsigned coarse_steps=300U;
    constexpr double fine_dt=0.1;
    constexpr unsigned fine_steps=600U;

    const StateVector initial={6500.0,100.0,50.0,0.5,7.5,0.2,100000.0};
    const Vec6 reference=integrate_rk4(pack(initial),ref_dt,ref_steps);
    const StateVector coarse=integrate_asm(initial,coarse_dt,coarse_steps);
    const StateVector fine=integrate_asm(initial,fine_dt,fine_steps);

    const double coarse_pos=position_error(coarse,reference);
    const double fine_pos=position_error(fine,reference);
    const double coarse_vel=velocity_error(coarse,reference);
    const double fine_vel=velocity_error(fine,reference);
    const double pos_ratio=coarse_pos/fine_pos;
    const double vel_ratio=coarse_vel/fine_vel;

    if (!std::isfinite(pos_ratio) || !std::isfinite(vel_ratio) ||
        !(fine_pos < coarse_pos) || !(fine_vel < coarse_vel) ||
        pos_ratio < 1.8 || pos_ratio > 2.2 ||
        vel_ratio < 1.8 || vel_ratio > 2.2) {
        std::fprintf(stderr,
            "ORBIT_REFERENCE FAIL: pos %.9g -> %.9g (ratio %.6f), "
            "vel %.9g -> %.9g (ratio %.6f)\n",
            coarse_pos,fine_pos,pos_ratio,coarse_vel,fine_vel,vel_ratio);
        return EXIT_FAILURE;
    }

    std::printf("ORBIT_REFERENCE PASS: RK4 reference h=%.3g s; "
                "position %.6g -> %.6g km (ratio %.6f); "
                "velocity %.6g -> %.6g km/s (ratio %.6f)\n",
                ref_dt,coarse_pos,fine_pos,pos_ratio,
                coarse_vel,fine_vel,vel_ratio);
    return EXIT_SUCCESS;
}
