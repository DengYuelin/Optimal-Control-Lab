#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace race {
template<size_t N> using Vec = std::array<double,N>;
// X and U are one sample, not the MATLAB trajectory matrices. Index 0
// corresponds to MATLAB row 1. Positive angles and lateral error point left.
using X = Vec<5>;    // s [m], ey [m], epsi [rad], vx [m/s], wheel [rad]
using U = Vec<2>;    // steering target [rad], signed acceleration [m/s^2]
using Row = Vec<11>; // s x y psi kappa left right eyRef epsiRef vRef wheelRef
// dt is the control period Ts. The INI physics step is 0.01 s.
constexpr double dt=.04, L=.256, lr=.12137, pi=3.141592653589793;
inline double wrap(double x) { return x-2*pi*std::floor((x+pi)/(2*pi)); }
inline double sq(double x) { return x*x; }
template<size_t N> bool finite(const Vec<N>& a) {
    return std::all_of(a.begin(),a.end(),[](double x){return std::isfinite(x);});
}
inline U clip(U u) {
    if(!finite(u)) throw std::invalid_argument("Non-finite command");
    return {std::clamp(u[0],-.466,.434),std::clamp(u[1],-6.,6.)};
}

// Continuous geometry. Lap tables include a duplicate endpoint at s=length.
// Longitudinal position is unwrapped; lookup alone is periodic.
class Route {
public:
    std::vector<Row> rows;
    bool loop;
    double length;
    Route(std::vector<Row> p, bool periodic):rows(std::move(p)),loop(periodic) {
        if(rows.size()<3) throw std::invalid_argument("Missing route");
        for(size_t i=0;i<rows.size();++i) {
            const auto& r=rows[i];
            if(!finite(r)||r[5]<=0||r[6]<=0||r[9]<=0||
               (i && (r[0]<=rows[i-1][0] || std::hypot(r[1]-rows[i-1][1],r[2]-rows[i-1][2])<1e-7)))
                throw std::invalid_argument("Invalid route row");
        }
        length=rows.back()[0]-rows.front()[0];
        if(loop && (std::abs(rows[0][0])>1e-8 ||
           std::hypot(rows[0][1]-rows.back()[1],rows[0][2]-rows.back()[2])>1e-6))
            throw std::invalid_argument("Lap must close at its origin");
    }
    double station(double s) const {
        return loop ? s-length*std::floor(s/length) : std::clamp(s,rows.front()[0],rows.back()[0]);
    }
    int index(double s) const {
        auto j=std::upper_bound(rows.begin(),rows.end(),s,[](double s,const Row& r){return s<r[0];});
        return std::clamp(int(j-rows.begin())-1,0,int(rows.size())-2);
    }
    Row at(double progress) const {
        const double s=station(progress);
        int j=index(s);
        const auto &a=rows[j],&b=rows[j+1];
        double w=(s-a[0])/(b[0]-a[0]);
        Row r{};
        for(int i=0;i<11;++i) r[i]=a[i]+w*(b[i]-a[i]);
        r[3]=a[3]+w*wrap(b[3]-a[3]);
        return r;
    }
    // Sensor packet [xCG,yCG,yaw,vx,delta], matched using last estimate only.
    X project(const X& obs,double prev) const {
        if(!finite(obs)||!std::isfinite(prev)) throw std::invalid_argument("Invalid pose");
        double x=obs[0]-lr*std::cos(obs[2]),y=obs[1]-lr*std::sin(obs[2]);
        int mid=index(station(prev)), n=int(rows.size())-1;
        double best=1e100,s=0;
        for(int i=mid-8;i<=mid+8;++i) {
            if(!loop && (i<0||i>=n)) continue;
            int j=((i%n)+n)%n;
            const auto &a=rows[j],&b=rows[j+1];
            double dx=b[1]-a[1],dy=b[2]-a[2];
            double f=std::clamp(((x-a[1])*dx+(y-a[2])*dy)/(dx*dx+dy*dy),0.,1.);
            double d=sq(x-a[1]-f*dx)+sq(y-a[2]-f*dy);
            if(d<best){best=d;s=a[0]+f*(b[0]-a[0]);}
        }
        if(loop) s+=length*std::round((prev-s)/length);
        auto r=at(s);
        return {s,(y-r[2])*std::cos(r[3])-(x-r[1])*std::sin(r[3]),wrap(obs[2]-r[3]),obs[3],obs[4]};
    }
};
} // namespace race
