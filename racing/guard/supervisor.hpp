#pragma once
#include "../advanced/model.hpp"
#include <limits>
#include <string>

namespace guard {
using namespace race;
constexpr double decel=3.5;       // planning envelope, not measured adhesion
constexpr double fraction=.65;    // discrete CBF contraction over 40 ms
constexpr double reserve=.18;     // reference-point clearance in metres

struct Decision {
    U requested{}, sent{};
    std::string status="ok";
    bool discard=false, changed=false, emergency=false;
    double h=0, upper=6, forecast=0;
};

inline double margin(const Route& path,const X& x) {
    auto r=path.at(x[0]);
    return std::min(r[5]-x[1],r[6]+x[1])-reserve;
}

// Tightest curvature gate, in metres of braking distance.  The gate is
// fixed in world progress for the next CBF step and recomputed thereafter.
inline double room(const Route& path,const X& x) {
    double best=1.e6;
    for(int j=1;j<=12;++j){
        const double d=.2*j, k=std::abs(path.at(x[0]+d)[4]);
        const double cap2=std::clamp(2.6/std::max(.01,k),1.21,3.7*3.7);
        best=std::min(best,d+cap2/(2*decel));
    }
    return best;
}
inline double used(double v,double u) {
    const double next=std::max(0.,v+dt*u);
    // For a velocity clamped at zero the trapezoid overestimates travel.
    return .5*dt*(v+next)+next*next/(2*decel);
}
inline double limit(double v,double available) {
    // h+ >= (1-fraction)*h. The left side is nonincreasing in a.
    const double h=available-v*v/(2*decel);
    const double budget=available-(1-fraction)*h;
    if(used(v,-6.)>budget) return -std::numeric_limits<double>::infinity();
    if(used(v,6.)<=budget) return 6.;
    double lo=-6.,hi=6.;
    for(int j=0;j<45;++j) {
        double a=.5*(lo+hi);
        if(used(v,a)<=budget) lo=a;
        else hi=a;
    }
    return lo;
}

class Supervisor {
    Route road;
    U previous{};
    unsigned misses=0;

    U backup(const X& x) const {
        auto r=road.at(x[0]);
        return clip({r[10]-2.8*(x[1]-r[7])-1.65*(x[2]-r[8])-.33*(x[4]-r[10]),-decel});
    }
    double check(X x,U u) const {
        // Preserve the measured wheel. The shared model evolves the servo
        // in four 10 ms substeps. Test one candidate plus a braking tail.
        double distance=margin(road,x);
        for(int n=0;n<6;++n) {
            x=dynamics(x,u,road.at(x[0]),{});
            distance=std::min(distance,margin(road,x));
            u=backup(x);
        }
        return distance;
    }
public:
    explicit Supervisor(std::vector<Row> rows,bool loop):road(std::move(rows),loop){}
    void reset(){ previous={}; misses=0; }

    // Diagnose the producer before touching its action. A capped solver
    // reports an unfinished update separately. The test gate supplies an
    // actual one-step reachability certificate, not a solver status code.
    Decision decide(X x,U candidate,double elapsedUs,bool injectedLate,
                    bool unfinished,double gate,bool filter,bool queued) const {
        Decision d;
        d.requested=candidate;
        d.sent=previous;
        if(!finite(x) || !finite(candidate) || !std::isfinite(elapsedUs) ||
           elapsedUs<0 || !std::isfinite(gate)) {
            d.status="invalid";
        } else if(gate>=0 && x[3]>=6.*dt && dt*x[3]-3.*dt*dt>gate) {
            // For v >= 6*dt the fastest brake still travels v*dt-3*dt^2.
            d.status="infeasible";
        } else if(unfinished) d.status="unfinished";
        else if(elapsedUs>40000) d.status="measuredLate";
        else if(injectedLate) d.status="forcedLate";
        if(d.status!="ok"){
            d.discard=true;
            if(d.status=="infeasible") d.sent[1]=-6.;
            else if(misses || d.status=="invalid") d.sent[1]=std::min(d.sent[1],-1.5);
            return d;
        }

        d.sent=clip(candidate);
        if(misses) d.status="recover";
        if(!filter) return d;
        if(queued) x=dynamics(x,previous,road.at(x[0]),{});
        const double v=std::max(0.,x[3]), available=room(road,x);
        d.h=available-v*v/(2*decel);
        d.upper=limit(v,available);
        if(d.h>=0 && d.upper>=-6.) {
            // Exact Euclidean projection on one interval for acceleration.
            d.sent[1]=std::min(d.sent[1],d.upper);
            const double original=d.sent[0];
            // A finite steering search is only a backup check, not a QP.
            for(double e:{0.,-.04,.04,-.10,.10,-.20,.20,-.40,.40}) {
                d.sent=clip({original+e,d.sent[1]});
                d.forecast=check(x,d.sent);
                if(d.forecast>=0) {
                    d.changed=d.sent!=clip(candidate);
                    if(d.changed) d.status="filtered";
                    return d;
                }
            }
        }
        // Lost braking reserve, empty interval, or no tested continuation.
        d.emergency=true;
        d.changed=true;
        d.status="takeover";
        d.sent=backup(x);
        d.forecast=check(x,d.sent);
        return d;
    }
    void accept(const Decision& d) {
        previous=clip(d.sent);
        misses=d.discard?misses+1:0;
    }
    double braking(const X& x) const {return room(road,x)-sq(std::max(0.,x[3]))/(2*decel);}
    double clearance(const X& x) const {return margin(road,x);}
};
} // namespace guard
