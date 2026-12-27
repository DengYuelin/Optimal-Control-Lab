#pragma once
#include "solver.hpp"

namespace race {
// One controller per episode. The off-line policy is computed once; the
// warm start of an online solve is updated only after an on-time command.
enum class Mode { offline, linear, nonlinear };
class Controller {
    Route road;
    Options cfg;
    Residual gp;
    Memory memory;
    Mode mode;
    Optimizer solver;
    std::vector<Policy> policy;
    std::vector<U> warm,seq;
    bool cold, pending=false;
    U previous{};
    double initial,finish;

    U guide(X x) const {
        const auto r=road.at(x[0]);
        return clip({r[10]-2.8*(x[1]-r[7])-1.65*(x[2]-r[8])-.33*(x[4]-r[10]),
                     .2+3.1*(r[9]-x[3])});
    }
    void seed(X z,std::vector<U>& inputs) const {
        for(auto& u:inputs) {
            u=guide(z);
            z=dynamics(z,u,road.at(z[0]),gp);
        }
    }
    Policy interpolate(const X& x) const {
        auto hi=std::lower_bound(policy.begin(),policy.end(),x[0],
             [](const auto& p,double s){return p.x[0]<s;});
        if(hi==policy.end()) return policy.back();
        if(hi==policy.begin()) return *hi;
        const auto& lo=*(hi-1);
        double w=(x[0]-lo.x[0])/(hi->x[0]-lo.x[0]);
        Policy a=lo;
        for(int j=0;j<5;++j) {
            a.x[j]+=w*(hi->x[j]-lo.x[j]);
            for(int i=0;i<2;++i) a.K[i][j]+=w*(hi->K[i][j]-lo.K[i][j]);
        }
        for(int i=0;i<2;++i) a.u[i]+=w*(hi->u[i]-lo.u[i]);
        return a;
    }
public:
    Controller(const Route& route,Options options,Residual residual,Memory mem,
               Mode strategy,bool restart,double start,double stop):
        road(route),cfg(options),gp(std::move(residual)),memory(std::move(mem)),
        mode(strategy),solver(road,cfg,gp,memory),cold(restart),initial(start),finish(stop) {
        gp.validate();memory.validate();
        if(!(initial<finish)||!(cfg.mu>.05)||cfg.horizon<2||cfg.horizon>120||
           cfg.iterations<1||cfg.iterations>20||cfg.noise<0||!std::isfinite(cfg.noise))
            throw std::invalid_argument("Invalid controller configuration");
        seq.resize(cfg.horizon);
        reset();
    }
    Controller(const Controller&)=delete;
    Controller& operator=(const Controller&)=delete;
    void reset() { previous={};warm.clear();pending=false; }
    Report prepare() {
        reset();
        if(mode!=Mode::offline) return {};
        // Initial condition is the declared starting grid, not an INI state.
        X x{initial,0,0,0,0},z=x;
        std::vector<U> controls;
        while(z[0]<finish+.35 && controls.size()<2400) {
            auto u=guide(z);
            controls.push_back(u);
            z=dynamics(z,u,road.at(z[0]),gp);
        }
        if(z[0]<finish) throw std::runtime_error("Failed to seed offline trajectory");
        Report report=solver.solve(x,controls,cfg.iterations,false,&policy);
        for(size_t i=1;i<policy.size();++i)
            if(!(policy[i].x[0]>policy[i-1].x[0]))
                throw std::runtime_error("Non-monotone nominal progress");
        return report;
    }
    const std::vector<Policy>& plan() const { return policy; }
    std::pair<U,Report> request(X x) {
        if(!finite(x)||pending) throw std::invalid_argument("Invalid observation or unacknowledged command");
        Report report;
        U u;
        if(mode==Mode::offline) {
            if(policy.empty()) throw std::runtime_error("Call prepare before offline feedback");
            u=race::apply(interpolate(x),x);
        } else {
            if(cold||warm.empty()) seed(x,seq);
            else {
                std::copy(warm.begin()+1,warm.end(),seq.begin());
                seq.back()=warm.back();
            }
            report=solver.solve(x,seq,cfg.iterations,mode==Mode::linear);
            u=seq.front();
        }
        pending=true;
        return {u,report};
    }
    U fallback() noexcept {
        // Preserve the last steering target and apply mild braking.
        // A consecutive deadline miss must hold this command too.
        pending=false;
        warm.clear();
        previous[1]=-1.5;
        return previous;
    }
    U acknowledge(U requested,bool accepted){
        if(!pending||!finite(requested)) throw std::invalid_argument("Invalid handoff");
        pending=false;
        if(accepted) {
            previous=clip(requested);
            if(mode!=Mode::offline&&!cold) warm=seq;
        } else warm.clear();
        return previous;
    }
};
} // namespace race
