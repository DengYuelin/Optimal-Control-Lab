#pragma once
#include "../advanced/route.hpp"

namespace guard {
using Weights = race::Vec<13>;

// Distilled speed policy. The unchanged route follower consumes column ten.
// No friction labels, held-out rollouts or future vehicle states at inference.
inline std::vector<race::Row> speed_table(const std::vector<race::Row>& rows, const Weights& w) {
    const race::Route road(rows,true);
    if(!race::finite(w)) throw std::invalid_argument("Invalid speed policy");
    auto out=rows;
    constexpr race::Vec<6> preview{0.,.3,.6,1.,1.6,2.4};
    for(auto& r:out) {
        double speed=w[0];
        for(size_t i=0;i<preview.size();++i) {
            double k=std::abs(road.at(r[0]+preview[i])[4]);
            speed+=w[1+i]*k+w[7+i]*k*k;
        }
        r[9]=std::clamp(speed,1.15,3.6);
    }
    return out;
}
} // namespace guard
