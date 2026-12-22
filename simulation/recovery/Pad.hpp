// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "LiftCruisePlant.hpp"
#include <algorithm>
#include <cmath>

namespace pad
{
struct Contact {
    ExternalLoads extra{};
    double normal_n[3]{}, effect_n{}, compression_m{};
    unsigned switches{};
};

// Three struts. The reference point is at down = 0 at first level
// contact. Body offsets use CG height 1.2 m above the uncompressed feet.
// Forces are evaluated at 200 Hz, then held over the RK4 substeps.
inline Contact loads(const F11Plant& p, double auxiliary, double grade = 0.) noexcept
{
    constexpr double legs[][3] = {{1.8,0.,1.2},{-.9,-1.55,1.2},{-.9,1.55,1.2}};
    Contact result{};
    auto& extra = result.extra;
    const auto& b = p.body;
    const auto& q = b.q;
    // Surface down coordinate increases with east position at this grade.
    const double down[] = {2.*(q[1]*q[3]-q[0]*q[2]),2.*(q[2]*q[3]+q[0]*q[1]),
                           1.-2.*(q[1]*q[1]+q[2]*q[2])};
    const double east[] = {2.*(q[1]*q[2]+q[0]*q[3]),1.-2.*(q[1]*q[1]+q[3]*q[3]),
                           2.*(q[2]*q[3]-q[0]*q[1])};
    const double north[] = {1.-2.*(q[2]*q[2]+q[3]*q[3]),2.*(q[1]*q[2]-q[0]*q[3]),
                            2.*(q[1]*q[3]+q[0]*q[2])};
    double velocity[3]{}, normal[3]{};
    const double norm = std::hypot(1.,grade);
    for (unsigned i = 0; i < 3; ++i) {
        velocity[i] = b.v[0]*north[i]+b.v[1]*east[i]+b.v[2]*down[i];
        normal[i] = (down[i]-grade*east[i])/norm;
    }
    for (unsigned j = 0; j < 3; ++j) {
        const auto& arm = legs[j];
        double depth = (b.p[2]-grade*b.p[1]-1.2)/norm;
        double v[3]{}, closing{};
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned a = (i+1)%3, c = (i+2)%3;
            v[i] = velocity[i]+b.omega[a]*arm[c]-b.omega[c]*arm[a];
            depth += arm[i]*normal[i];
            closing += v[i]*normal[i];
        }
        if (depth <= 0.)
            continue;
        result.compression_m = std::max(result.compression_m,depth);
        const double load = std::max(0.,150000.*depth+18000.*closing);
        result.normal_n[j] = load;
        if (load > 80.)
            result.switches |= 1u << j;
        double tangential[3]{}, speed2{}, force[3]{};
        for (unsigned i = 0; i < 3; ++i) {
            tangential[i] = v[i]-closing*normal[i];
            speed2 += tangential[i]*tangential[i];
        }
        const double friction = std::min(5000.,.55*load/std::max(.001,std::sqrt(speed2)));
        for (unsigned i = 0; i < 3; ++i) {
            force[i] = -load*normal[i]-friction*tangential[i];
            extra.force[i] += force[i];
        }
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned a = (i+1)%3, c = (i+2)%3;
            extra.moment[i] += arm[a]*force[c]-arm[c]*force[a];
        }
    }
    // Synthetic collective increment only. No induced moment credit.
    double collective = auxiliary;
    for (unsigned i = 0; i < 6; ++i)
        collective += p.actual.thrust[i]*std::cos(p.actual.tilt[i]);
    const double height = std::max(0.,grade*b.p[1]-b.p[2]);
    result.effect_n = .04*collective*std::exp(-height/1.5);
    extra.force[2] -= auxiliary + result.effect_n;
    return result;
}
} // namespace pad
