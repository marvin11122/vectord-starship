// Independent RK4 reference across orbit cases: equatorial, inclined, eccentric, J2, long-duration.
#include "starship/flight_dynamics.h"
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
using namespace VectorD::Starship;
using Vec6 = std::array<double, 6>;

static Vec6 pack(const StateVector& s) { return {s.x,s.y,s.z,s.vx,s.vy,s.vz}; }

static Vec6 derivative(const Vec6& s, double mu, double j2, double re) {
    const double x=s[0], y=s[1], z=s[2], r2=x*x+y*y+z*z, r=std::sqrt(r2);
    if (r2 <= 0.0) return {0,0,0,0,0,0};
    const double r3=r2*r, r5=r3*r2, base=-mu/r3;
    const double j2f=-1.5*j2*mu*re*re/r5;
    const double q=1.0-5.0*z*z/r2;
    return {s[3],s[4],s[5],base*x+j2f*x*q,base*y+j2f*y*q,base*z+j2f*z*(3.0-5.0*z*z/r2)};
}
static Vec6 add_scaled(const Vec6& a,const Vec6& b,double h) {
    Vec6 out{}; for(unsigned i=0;i<6;++i) out[i]=a[i]+h*b[i]; return out;
}
static Vec6 rk4_step(const Vec6& s,double h,double mu,double j2,double re) {
    const Vec6 k1=derivative(s,mu,j2,re), k2=derivative(add_scaled(s,k1,h*0.5),mu,j2,re);
    const Vec6 k3=derivative(add_scaled(s,k2,h*0.5),mu,j2,re), k4=derivative(add_scaled(s,k3,h),mu,j2,re);
    Vec6 out{}; for(unsigned i=0;i<6;++i) out[i]=s[i]+(h/6.0)*(k1[i]+2*k2[i]+2*k3[i]+k4[i]);
    return out;
}
static Vec6 integrate_rk4(Vec6 s,double h,unsigned steps,double mu,double j2,double re) {
    for (unsigned i = 0; i < steps; ++i) {\n        s = rk4_step(s, h, mu, j2, re);\n    }\n    return s;
}
static StateVector integrate_asm(StateVector s,double h,unsigned steps) {
    for(unsigned i=0;i<steps;++i) {
        if (!propagate_step_safe(&s,h,MU_EARTH,J2_EARTH,RE_EARTH)) {
            std::fprintf(stderr,"ORBIT_CASES FAIL: kernel rejected valid state\n");
            std::exit(EXIT_FAILURE);
        }
    }
    return s;
}
static double poserr(const StateVector&a,const Vec6&b) {
    const double x=a.x-b[0],y=a.y-b[1],z=a.z-b[2]; return std::sqrt(x*x+y*y+z*z);
}
static double velerr(const StateVector&a,const Vec6&b) {
    const double x=a.vx-b[3],y=a.vy-b[4],z=a.vz-b[5]; return std::sqrt(x*x+y*y+z*z);
}
static double energy(const StateVector& s) {
    const double r2=s.x*s.x+s.y*s.y+s.z*s.z, r=std::sqrt(r2);
    const double v2=s.vx*s.vx+s.vy*s.vy+s.vz*s.vz;
    return v2/2.0 - MU_EARTH/r;
}
static double angmom_z(const StateVector& s) { return s.x*s.vy - s.y*s.vx; }

int main() {
    int fails = 0;
    const double mu=MU_EARTH, j2=J2_EARTH, re=RE_EARTH;
    const double ref_dt=0.0005, T=600.0;
    const unsigned ref_steps=(unsigned)(T/ref_dt);

    struct Case { const char* name; StateVector s0; };
    // Equatorial circular orbit
    StateVector eq = {7000.0,0,0,0,std::sqrt(mu/7000.0),0,1000.0};
    // Inclined orbit
    StateVector inc = {7000.0,0,0,0,std::sqrt(mu/7000.0)*0.8,std::sqrt(mu/7000.0)*0.6,1000.0};
    // Eccentric orbit (perigee 6600 km, apogee ~)
    StateVector ecc = {6600.0,0,0,0,10.2,0,1000.0};
    // Polar
    StateVector pol = {7000.0,0,0,0,0,std::sqrt(mu/7000.0),1000.0};

    Case cases[] = {{"equatorial",eq},{"inclined",inc},{"eccentric",ecc},{"polar",pol}};
    const unsigned NC = sizeof(cases)/sizeof(cases[0]);

    for (unsigned c=0;c<NC;++c) {
        const Vec6 ref = integrate_rk4(pack(cases[c].s0),ref_dt,ref_steps,mu,j2,re);
        StateVector asm_s = cases[c].s0;
        const double h=0.05;
        const unsigned steps=(unsigned)(T/h);
        asm_s = integrate_asm(asm_s,h,steps);
        const double pe=poserr(asm_s,ref), ve=velerr(asm_s,ref);
        std::printf("CASE %-10s pos_err=%.6g km vel_err=%.6g km/s\n", cases[c].name, pe, ve);
        if (!std::isfinite(pe)||!std::isfinite(ve)||pe>50.0||ve>0.5) { std::fprintf(stderr,"CASE %s FAIL\n",cases[c].name); ++fails; }
    }

    // Long-duration stability: energy boundedness over 10 orbits equatorial
    {
        StateVector s = eq;
        double e0 = energy(s);
        double emin=e0, emax=e0;
        const double h=1.0;
        for (unsigned k=0;k<10000;++k) {
            if (!propagate_step_safe(&s,h,mu,j2,re)) { std::fprintf(stderr,"LONGDUR FAIL reject\n"); ++fails; break; }
            double e=energy(s);
            if (e < emin) emin = e;\n            if (e > emax) emax = e;
        }
        const double drift = (emax-emin)/std::fabs(e0);
        std::printf("LONGDUR equatorial: E0=%.6g drift_rel=%.3g over 10000 steps h=1s\n", e0, drift);
        if (!std::isfinite(drift) || drift > 0.01) { std::fprintf(stderr,"LONGDUR FAIL drift\n"); ++fails; }
    }
    // Angular momentum z under J2 axisymmetric force: bounded oscillation, not exact conservation
    {
        StateVector s = inc;
        double l0 = angmom_z(s);
        double lmin=l0,lmax=l0;
        for (unsigned k=0;k<5000;++k) {
            if (!propagate_step_safe(&s,0.5,mu,j2,re)) break;
            double l=angmom_z(s);
            if (l < lmin) lmin = l;\n            if (l > lmax) lmax = l;
        }
        const double rel=(lmax-lmin)/std::fabs(l0);
        std::printf("ANGMOM inclined: rel_osc=%.3g over 5000 steps\n", rel);
        if (!std::isfinite(rel) || rel > 0.05) { std::fprintf(stderr,"ANGMOM FAIL oscillation unbounded\n"); ++fails; }
    }
    // Singular: origin state must be rejected without NaN or mutation
    {
        StateVector s = {0,0,0,0,0,0,1000.0};
        StateVector before = s;
        bool ok = propagate_step_safe(&s,0.1,mu,j2,re);
        bool unchanged = (s.x==before.x)&&(s.y==before.y)&&(s.z==before.z)&&(s.vx==before.vx)&&(s.vy==before.vy)&&(s.vz==before.vz);
        bool finite = std::isfinite(s.x)&&std::isfinite(s.y)&&std::isfinite(s.z)&&std::isfinite(s.vx)&&std::isfinite(s.vy)&&std::isfinite(s.vz);
        std::printf("SINGULAR origin: rejected=%d state_finite=%d unchanged=%d\n", (int)!ok, (int)finite, (int)unchanged);
        if (!finite) { std::fprintf(stderr,"SINGULAR FAIL NaN produced\n"); ++fails; }
        if (ok) { std::fprintf(stderr,"SINGULAR FAIL accepted no-op\n"); ++fails; }
        if (!unchanged) { std::fprintf(stderr,"SINGULAR FAIL mutated on reject\n"); ++fails; }
    }
    // Near-singular: extremely close to origin must propagate without NaN
    {
        StateVector s = {1e-9,0,0,0,0,0,1000.0};
        bool ok = propagate_step_safe(&s,0.1,mu,j2,re);
        bool finite = std::isfinite(s.x)&&std::isfinite(s.y)&&std::isfinite(s.z)&&std::isfinite(s.vx)&&std::isfinite(s.vy)&&std::isfinite(s.vz);
        std::printf("NEARSINGULAR 1e-9: accepted=%d state_finite=%d\n", (int)ok, (int)finite);
        if (!finite) { std::fprintf(stderr,"NEARSINGULAR FAIL NaN\n"); ++fails; }
        if (!ok) { std::fprintf(stderr,"NEARSINGULAR FAIL rejected valid near-singular\n"); ++fails; }
    }
    // Overflow-singular: denormal-r2 radius must be rejected without NaN
    {
        StateVector s = {1e-60,0,0,0,0,0,1000.0};
        StateVector before = s;
        bool ok = propagate_step_safe(&s,0.1,mu,j2,re);
        bool unchanged = (s.x==before.x);
        bool finite = std::isfinite(s.x)&&std::isfinite(s.y)&&std::isfinite(s.z);
        std::printf("OVERFLOWSINGULAR 1e-60: rejected=%d finite=%d unchanged=%d\n", (int)!ok, (int)finite, (int)unchanged);
        if (!finite) { std::fprintf(stderr,"OVERFLOWSINGULAR FAIL NaN\n"); ++fails; }
        if (ok) { std::fprintf(stderr,"OVERFLOWSINGULAR FAIL accepted overflow\n"); ++fails; }
    }
    if (fails==0) { std::printf("ORBIT_CASES PASS\n"); return EXIT_SUCCESS; }
    std::fprintf(stderr,"ORBIT_CASES FAIL %d\n", fails);
    return EXIT_FAILURE;
}
