#pragma once
#include "route.hpp"

namespace race {
// Frozen dictionary GP. Rows contain three normalized inputs and two
// posterior weights. The optional inverse covariance is for uncertainty.
struct Residual {
    std::vector<Vec<5>> basis;
    std::vector<std::vector<double>> inv;
    void validate() const {
        if(basis.size()>64 || (!inv.empty() && inv.size()!=basis.size()))
            throw std::invalid_argument("GP size");
        for(auto t:basis) if(!finite(t)) throw std::invalid_argument("GP weights");
        for(auto& r:inv) if(r.size()!=basis.size() ||
            !std::all_of(r.begin(),r.end(),[](double z){return std::isfinite(z);}))
            throw std::invalid_argument("GP covariance");
    }
    Vec<3> eval(const X& x,U u,bool uncertainty=false) const {
        if(basis.empty()) return {};
        Vec<64> k{};
        Vec<3> y{};
        for(size_t i=0;i<basis.size();++i){
            const auto& z=basis[i];
            k[i]=std::exp(-.5*(sq(x[3]/1.3-z[0])+sq(x[4]/.18-z[1])+sq(u[1]/3-z[2])));
            y[0]+=k[i]*z[3]; y[1]+=k[i]*z[4];
        }
        if(uncertainty&&!inv.empty()){
            double v=1;
            for(size_t i=0;i<basis.size();++i)
                for(size_t j=0;j<basis.size();++j) v-=k[i]*inv[i][j]*k[j];
            y[2]=std::sqrt(std::max(0.,v));
        }
        return y;
    }
};

// Same predictive model in lessons 2.7, 2.8 and 2.11. The simulator retains its own dynamics.
inline X dynamics(const X& x,U u,const Row& r,const Residual& gp) {
    double wheel=x[4],avg=0;
    for(int j=0;j<4;++j) {
        avg+=.25*wheel;
        wheel+=std::clamp(.2121*(u[0]-wheel),-.032,.032);
    }
    double vx=std::max(0.,x[3]+.5*dt*u[1]);
    double ds=vx*std::cos(x[2])/std::max(.35,1-r[4]*x[1]);
    auto dy=gp.eval(x,u);
    double yaw=vx*std::tan(avg)/L+dy[0];
    double vdot=u[1]-.15-.11*std::abs(vx*yaw)+dy[1];
    return {x[0]+dt*ds,x[1]+dt*vx*std::sin(x[2]),x[2]+dt*(yaw-r[4]*ds),
            std::max(0.,x[3]+dt*vdot),wheel};
}
struct Options {
    bool contour=false; // Frenet projection eliminates the virtual progress variable
    bool free_line=false, robust=false;
    double mu=.75, noise=0, margin=.18;
    int horizon=20, iterations=3;
};

// Terminal memory uses estimated states of a completed lap only. Project
// onto a local segment of the history and interpolate its cost-to-go.
struct Memory {
    std::vector<Vec<6>> points;  // s, ey, epsi, v, wheel, remaining seconds
    double length=0;
    void validate() const {
        if(points.empty()) return;
        if(points.size()<3||length<=0) throw std::invalid_argument("Missing completed lap");
        for(size_t i=0;i<points.size();++i)
            if(!finite(points[i])||(i && points[i-1][0]>=points[i][0])||
               (i && points[i-1][5]<points[i][5])||points[i][5]<0)
                throw std::invalid_argument("Invalid terminal memory");
    }
    Vec<6> interpolate(double progress) const {
        double s=progress-length*std::floor(progress/length);
        auto q=std::upper_bound(points.begin(),points.end(),s,[](double s,const auto& z){return s<z[0];});
        size_t j=std::clamp(size_t(q-points.begin()),size_t(1),points.size()-1);
        const auto &a=points[j-1],&b=points[j];
        double w=std::clamp((s-a[0])/(b[0]-a[0]),0.,1.);
        Vec<6> r{};
        for(int i=0;i<6;++i) r[i]=a[i]+w*(b[i]-a[i]);
        r[5]-=points.front()[5]*std::floor(progress/length);
        return r;
    }
};
} // namespace race
