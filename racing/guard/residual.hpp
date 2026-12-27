#pragma once
#include "../advanced/route.hpp"

namespace guard {
using Correction = std::array<race::Vec<13>,2>;

// A frozen affine approximation of SAC minus the nominal MPC command.
// The correction envelope and the absolute actuator limits both apply.
inline race::U corrected(const race::X& x,const race::Vec<6>& k,race::U base,
                         const Correction& weights) {
    if(!race::finite(x)||!race::finite(k)||!race::finite(base))
        throw std::invalid_argument("Invalid correction input");
    race::Vec<13> phi{1.,x[1]/.15,x[2]/.2,x[3]/3.5,x[4]/.45,
                      k[0],k[1],k[2],k[3],k[4],k[5],base[0]/.45,base[1]/6.};
    constexpr race::U bound{.04,.8};
    for(size_t i=0;i<2;++i) {
        if(!race::finite(weights[i])) throw std::invalid_argument("Invalid correction weights");
        double z=0;
        for(size_t j=0;j<phi.size();++j) z+=phi[j]*weights[i][j];
        base[i]+=std::clamp(z,-bound[i],bound[i]);
    }
    return race::clip(base);
}
} // namespace guard
