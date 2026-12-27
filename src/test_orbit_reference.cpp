// Independent RK4 reference and first-order convergence check for the NASM step.
#include "starship/flight_dynamics.h"
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
using namespace VectorD::Starship;
using Vec6 = std::array<double, 6>;
static Vec6 pack(const StateVector& s) { return {s.x,s.y,s.z,s.vx,s.vy,s.vz}; }
static Vec6 derivative(const Vec6& s) {
    const double x=s[0], y=s[1], z=s[2], r2=x*x+y*y+z*z, r=std::sqrt(r2);
    const double r3=r2*r, r5=r3*r2, base=-MU_EARTH/r3;
    const double j2f=-1.5*J2_EARTH*MU_EARTH*RE_EARTH*RE_EARTH/r5;
    const double q=1.0-5.0*z*z/r2;
    return {s[3],s[4],s[5],base*x+j2f*x*q,base*y+j2f*y*q,base*z+j2f*z*(3.0-5.0*z*z/r2)};
}
static Vec6 add_scaled(const Vec6& a,const Vec6& b,double h) {
    Vec6 out{}; for(unsigned i=0;i<6;++i) out[i]=a[i]+h*b[i]; return out;
}
static Vec6 rk4_step(const Vec6& s,double h) {
    const Vec6 k1=derivative(s), k2=derivative(add_scaled(s,k1,h*0.5));
    const Vec6 k3=derivative(add_scaled(s,k2,h*0.5)), k4=derivative(add_scaled(s,k3,h));
    Vec6 out{}; for(unsigned i=0;i<6;++i) out[i]=s[i]+(h/6.0)*(k1[i]+2*k2[i]+2*k3[i]+k4[i]);
    return out;
}
static Vec6 integrate_rk4(Vec6 s,double h,unsigned steps) {
    for (unsigned i = 0; i < steps; ++i) {\n        s = rk4_step(s, h);\n    }\n    return s;
}
static StateVector integrate_asm(StateVector s,double h,unsigned steps) {
    for(unsigned i=0;i<steps;++i) {
        if (!propagate_step_safe(&s,h,MU_EARTH,J2_EARTH,RE_EARTH)) {
            std::fprintf(stderr, "ORBIT_REFERENCE FAIL: safe kernel rejected valid state\\n");
            std::exit(EXIT_FAILURE);
        }
    }
    return s;
}
static double position_error(const StateVector&a,const Vec6&b) {
    const double x=a.x-b[0],y=a.y-b[1],z=a.z-b[2]; return std::sqrt(x*x+y*y+z*z);
}
static double velocity_error(const StateVector&a,const Vec6&b) {
    const double x=a.vx-b[3],y=a.vy-b[4],z=a.vz-b[5]; return std::sqrt(x*x+y*y+z*z);
}
int main() {
    constexpr double total_s=60.0, ref_dt=0.001, coarse_dt=0.2, fine_dt=0.1;
    constexpr unsigned ref_steps=static_cast<unsigned>(total_s/ref_dt);
    constexpr unsigned coarse_steps=static_cast<unsigned>(total_s/coarse_dt);
    constexpr unsigned fine_steps=static_cast<unsigned>(total_s/fine_dt);
    const StateVector initial={6500.0,100.0,50.0,0.5,7.5,0.2,100000.0};
    const Vec6 reference=integrate_rk4(pack(initial),ref_dt,ref_steps);
    const StateVector coarse=integrate_asm(initial,coarse_dt,coarse_steps);
    const StateVector fine=integrate_asm(initial,fine_dt,fine_steps);
    const double cp=position_error(coarse,reference), fp=position_error(fine,reference);
    const double cv=velocity_error(coarse,reference), fv=velocity_error(fine,reference);
    const double pr=cp/fp, vr=cv/fv;
    if(!std::isfinite(pr)||!std::isfinite(vr)||!(fp<cp)||!(fv<cv)||pr<1.8||pr>2.2||vr<1.8||vr>2.2) {
        std::fprintf(stderr,"ORBIT_REFERENCE FAIL: pos %.9g -> %.9g (%.6f), vel %.9g -> %.9g (%.6f)\n",cp,fp,pr,cv,fv,vr);
        return EXIT_FAILURE;
    }
    std::printf("ORBIT_REFERENCE PASS: RK4 h=%.3g s; position %.6g -> %.6g km (%.6f); velocity %.6g -> %.6g km/s (%.6f)\n",ref_dt,cp,fp,pr,cv,fv,vr);
    return EXIT_SUCCESS;
}
