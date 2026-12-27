#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace ocl {
using RoadSection = std::array<double,4>; // x, y, left and right widths [m]
using LapTarget = std::array<double,3>;   // left offset [m], speed [m/s], curvature [1/m]

// Offline one-lap design. Geometry rows cover one closed loop sampled at
// roughly 0.10 m intervals. Do not duplicate the first row at the end.
inline std::vector<LapTarget> lap_plan(const std::vector<RoadSection>& map,
                                       double mu, double cap=3.4, double use=.76) {
    using XY = std::array<double,2>;
    const std::size_t n = map.size();
    if (n<8 || !std::isfinite(mu) || !std::isfinite(cap) || !std::isfinite(use) ||
        mu<=0 || cap<=0 || use<=0 || use>1)
        throw std::invalid_argument("Invalid map or grip parameters");
    for (const auto& row : map) {
        for (double value : row)
            if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite map point");
        if (row[2]<=.35 || row[3]<=.35)
            throw std::invalid_argument("Insufficient road width");
    }

    const auto before = [n](std::size_t i){ return i==0 ? n-1 : i-1; };
    const auto after = [n](std::size_t i){ return i+1==n ? 0 : i+1; };
    std::vector<XY> normal(n), line(n);
    std::vector<double> bend(n), diagonal(n), x(n), y(n), trial(n);
    double h = 0.;
    for (std::size_t i=0; i<n; ++i) {
        const auto& a = map[before(i)];
        const auto& b = map[after(i)];
        const double dx = b[0]-a[0], dy = b[1]-a[1];
        const double chord = std::hypot(dx,dy);
        if (chord<=1e-6) throw std::invalid_argument("Degenerate chord");
        normal[i] = {-dy/chord,dx/chord};
        bend[i] = (b[0]+a[0]-2*map[i][0])*normal[i][0]
                + (b[1]+a[1]-2*map[i][1])*normal[i][1];
        const double spacing = std::hypot(b[0]-map[i][0],b[1]-map[i][1]);
        if (spacing<=1e-6) throw std::invalid_argument("Duplicated stations");
        h += spacing;
    }
    h /= static_cast<double>(n);
    for (std::size_t i=0; i<n; ++i) {
        const double a = bend[i]/h;
        diagonal[i] = a*a-2;
    }

    // Cyclic small-offset curvature model kappa + d'' + kappa^2*d.
    // The same fixed iteration count as MATLAB keeps the comparison simple.
    constexpr double weight = 2e-4;
    for (int k=1; k<=800; ++k) {
        for (std::size_t i=0; i<n; ++i)
            trial[i] = bend[i]+y[after(i)]+y[before(i)]+diagonal[i]*y[i];
        for (std::size_t i=0; i<n; ++i) {
            const double g = trial[after(i)]+trial[before(i)]+diagonal[i]*trial[i]+weight*y[i];
            const double next = std::clamp(y[i]-g/(16+weight),
                                            -std::min(.40,map[i][3]-.35),
                                             std::min(.40,map[i][2]-.35));
            y[i] = next+((k-1.)/(k+2.))*(next-x[i]);
            x[i] = next;
        }
    }
    for (std::size_t i=0; i<n; ++i)
        line[i] = {map[i][0]+x[i]*normal[i][0],map[i][1]+x[i]*normal[i][1]};

    std::vector<double> ds(n), theta(n), kappa(n), v2(n);
    for (std::size_t i=0; i<n; ++i) {
        const auto& b = line[after(i)];
        const double dx = b[0]-line[i][0], dy = b[1]-line[i][1];
        ds[i] = std::hypot(dx,dy);
        if (!(ds[i]>1e-6)) throw std::invalid_argument("Degenerate line segment");
        theta[i] = std::atan2(dy,dx);
    }
    const double grip = mu*9.81*use;
    const double reserve = mu*9.81*std::sqrt(1-use*use);
    const double drive = std::min({2.5,.52*grip,reserve});
    const double brake = std::min({3.5,.65*grip,reserve});
    for (std::size_t i=0; i<n; ++i) {
        const double change = theta[i]-theta[before(i)];
        kappa[i] = 2*std::atan2(std::sin(change),std::cos(change))/(ds[i]+ds[before(i)]);
        v2[i] = std::min(cap*cap,grip/std::max(std::abs(kappa[i]),1e-6));
    }
    for (int pass=0; pass<2; ++pass) {
        for (std::size_t i=0; i<n; ++i)
            v2[after(i)] = std::min(v2[after(i)],v2[i]+2*drive*ds[i]);
        for (std::size_t i=n; i-->0;)
            v2[i] = std::min(v2[i],v2[after(i)]+2*brake*ds[i]);
    }
    std::vector<LapTarget> plan(n);
    for (std::size_t i=0; i<n; ++i)
        plan[i] = {x[i],std::sqrt(v2[i]),kappa[i]};
    return plan;
}
} // namespace ocl
