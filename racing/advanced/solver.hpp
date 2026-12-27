#pragma once
#include "model.hpp"

namespace race {
template<size_t N> using Mat=std::array<Vec<N>,N>;
using Gain=std::array<X,2>;
// At one nominal point, apply u + K*(estimate - x). K already includes
// the feedback sign. The line-search feedforward increment is not replayed.
struct Policy { X x; U u; Gain K; };
struct Local {
    std::array<Vec<7>,5> F{}; // [df/dx df/du]
    Vec<7> g{};
    Mat<7> H{};
    U d{}, extra{};
    Gain K{};
};
struct Report {
    int iterations=0, accepted=0;
    double before=0, after=0, violation=0;
};
inline U apply(const Policy& p,const X& x){
    U u=p.u;
    for(int a=0;a<2;++a) for(int j=0;j<5;++j) u[a]+=p.K[a][j]*(x[j]-p.x[j]);
    return clip(u);
}

class Optimizer {
    const Route& road;
    const Options& cfg;
    const Residual& gp;
    const Memory& memory;
    std::vector<Local> lin;
    std::vector<X> states,trial;
    std::vector<U> candidate;
    double reserve=0;

    // 1/2 sum of squares, with hard input projection and soft state limits.
    Vec<10> residual(const X& x,U u,bool end) const {
        Row r=road.at(x[0]);
        double v=x[3], d=x[4];
        const double lat=v*v*std::tan(d)/L;
        const double left=r[5]-cfg.margin-reserve,right=r[6]-cfg.margin-reserve;
        double wall=std::max({0.,x[1]-left,-x[1]-right});
        double grip=std::max(0.,std::hypot(lat,end?0.:u[1])-.88*cfg.mu*9.81);
        double line=cfg.free_line?0.:r[7];
        double refpsi=cfg.free_line?0.:r[8];
        double w=cfg.free_line?1.9:12.;
        double heading=cfg.free_line?2.1:4.0;
        double dv=cfg.contour?std::max(0.,v-3.65):v-r[9];
        double refwheel=cfg.free_line?std::atan(L*r[4]):r[10];
        double f=end?2.:1.;
        return {f*w*(x[1]-line), f*heading*(x[2]-refpsi), f*(cfg.contour?2.:1.55)*dv,
                f*1.2*(d-refwheel),end?0.:1.15*(u[0]-refwheel),end?0.:.17*u[1],
                end?0.:2.*(u[0]-d), 95.*wall, .90*grip,
                cfg.contour?10.*std::max(0.,std::abs(x[1]-line)-(cfg.free_line?.49:.07)):0.};
    }
    // At the terminal station an interpolated successful state defines a
    // relaxed tube. The slack is explicit: no recursive feasibility claim.
    double terminal(const X& x,X* g=nullptr,Mat<5>* H=nullptr) const {
        if(!cfg.contour) return 0;
        constexpr double progress=24.;
        if(memory.points.empty()) {
            if(g) (*g)[0]-=progress;
            return -progress*x[0];
        }
        const auto safe=memory.interpolate(x[0]);
        const auto next=memory.interpolate(x[0]+1e-4);
        const double scale=progress*road.length/memory.points.front()[5];
        double value=scale*safe[5];
        if(g) (*g)[0]+=scale*(next[5]-safe[5])/1e-4;
        constexpr X tube{0,.08,.06,.25,.06};
        constexpr X weights{0,220,65,9,30};
        for(int i=1;i<5;++i) {
            double err=x[i]-safe[i];
            double slack=err-std::clamp(err,-tube[i],tube[i]);
            if(slack==0) continue;
            double a=-(next[i]-safe[i])/1e-4, w=weights[i];
            value+=.5*w*slack*slack;
            if(g) {
                (*g)[0]+=a*w*slack;
                (*g)[i]+=w*slack;
                (*H)[0][0]+=a*a*w;
                (*H)[0][i]+=a*w; (*H)[i][0]+=a*w;
                (*H)[i][i]+=w;
            }
        }
        return value;
    }

    Local derivatives(const X& x,U u,bool end) const {
        const int n=end?5:7;
        Local l{};
        const auto z=residual(x,u,end);
        std::array<Vec<10>,7> J{};
        constexpr double h=1e-5;
        for(int j=0;j<n;++j) {
            X xp=x,xm=x;
            U up=u,um=u;
            if(j<5) {xp[j]+=h; xm[j]-=h;} else {up[j-5]+=h;um[j-5]-=h;}
            auto yp=residual(xp,up,end),ym=residual(xm,um,end);
            for(int i=0;i<10;++i) {
                J[j][i]=(yp[i]-ym[i])/(2*h);
                l.g[j]+=J[j][i]*z[i];
            }
            if(!end) {
                auto fp=dynamics(xp,up,road.at(xp[0]),gp),fm=dynamics(xm,um,road.at(xm[0]),gp);
                for(int i=0;i<5;++i) l.F[i][j]=(fp[i]-fm[i])/(2*h);
            }
        }
        for(int i=0;i<n;++i) for(int j=0;j<n;++j)
            for(int k=0;k<10;++k) l.H[i][j]+=J[i][k]*J[j][k];
        return l;
    }

    // Two-input box QP. Enumerate free/free, four edges and their endpoints.
    static void minimize(Local& l,const U& u) {
        const auto &H=l.H; const auto &g=l.g;
        double a=H[5][5], b=H[5][6], c=H[6][6], det=a*c-b*b;
        if(!(det>1e-14)) throw std::runtime_error("Non-positive control Hessian");
        U lo{-.466-u[0],-6.-u[1]}, hi{.434-u[0],6.-u[1]};
        double best=1e100;
        auto test=[&](double d,double e){
            if(d<lo[0]||d>hi[0]||e<lo[1]||e>hi[1]) return;
            double v=.5*(a*d*d+2*b*d*e+c*e*e)+g[5]*d+g[6]*e;
            if(v<best){best=v;l.d={d,e};}
        };
        test((b*g[6]-c*g[5])/det,(b*g[5]-a*g[6])/det);
        for(double d:{lo[0],hi[0]}) test(d,std::clamp(-(g[6]+b*d)/c,lo[1],hi[1]));
        for(double e:{lo[1],hi[1]}) test(std::clamp(-(g[5]+b*e)/a,lo[0],hi[0]),e);
        bool free0=l.d[0]>lo[0]&&l.d[0]<hi[0],free1=l.d[1]>lo[1]&&l.d[1]<hi[1];
        for(int j=0;j<5;++j){
            const double h=H[5][j],k=H[6][j];
            if(free0) l.K[0][j]=free1?(b*k-c*h)/det:-h/a;
            if(free1) l.K[1][j]=free0?(b*h-a*k)/det:-k/c;
        }
    }
    void backward(const std::vector<U>& seq) {
        auto end=derivatives(states.back(),{},true);
        X v{}; Mat<5> P{};
        for(int i=0;i<5;++i){
            v[i]=end.g[i];
            for(int j=0;j<5;++j) P[i][j]=end.H[i][j];
        }
        terminal(states.back(),&v,&P);
        for(int t=int(seq.size())-1;t>=0;--t) {
            auto& l=lin[t];
            l=derivatives(states[t],seq[t],false);
            for(int i=0;i<7;++i) {
                X pf{};
                for(int a=0;a<5;++a){
                    l.g[i]+=l.F[a][i]*v[a];
                    for(int b=0;b<5;++b) pf[b]+=l.F[a][i]*P[a][b];
                }
                for(int j=0;j<7;++j) for(int b=0;b<5;++b) l.H[i][j]+=pf[b]*l.F[b][j];
                // Local stochastic dynamics: x+ = f + sigma*B_a*u_a*epsilon_a.
                // E[V] adds 1/2*sigma^2*u_a^2*(B_a' P B_a).
                if(i>=5) {
                    double w=0;
                    for(int b=0;b<5;++b) w+=pf[b]*l.F[b][i];
                    l.extra[i-5]=sq(cfg.noise)*std::max(0.,w);
                    l.H[i][i]+=l.extra[i-5]+1e-4;
                    l.g[i]+=l.extra[i-5]*seq[t][i-5];
                }
            }
            minimize(l,seq[t]);
            for(int i=0;i<5;++i){
                v[i]=l.g[i];
                for(int a=0;a<2;++a) v[i]+=l.H[i][a+5]*l.d[a];
                for(int j=0;j<5;++j) {
                    P[i][j]=l.H[i][j];
                    for(int a=0;a<2;++a) P[i][j]+=l.H[i][5+a]*l.K[a][j];
                }
            }
            for(int i=0;i<5;++i) for(int j=0;j<i;++j)
                P[i][j]=P[j][i]=.5*(P[i][j]+P[j][i]);
        }
    }
    double value(const std::vector<X>& path,const std::vector<U>& seq) const {
        double cost=terminal(path.back());
        for(size_t t=0;t<path.size();++t){
            bool end=t==seq.size();
            auto u=end?U{}:seq[t];
            for(double a:residual(path[t],u,end)) cost+=.5*a*a;
            if(!end) for(int i=0;i<2;++i) cost+=.5*lin[t].extra[i]*sq(u[i]);
        }
        return cost;
    }

public:
    Optimizer(const Route& r,const Options& c,const Residual& g,const Memory& m):
        road(r),cfg(c),gp(g),memory(m) {}
    Report solve(X x,std::vector<U>& seq,int iterations,bool linear=false,
                 std::vector<Policy>* policy=nullptr) {
        if(!finite(x)||seq.empty()||iterations<1) throw std::invalid_argument("Bad solve input");
        const int n=int(seq.size());
        lin.resize(n); states.resize(n+1); trial.resize(n+1); candidate.resize(n);
        states[0]=trial[0]=x;
        reserve=cfg.robust?.10*gp.eval(x,seq.front(),true)[2]:0;
        for(int i=0;i<n;++i) {
            seq[i]=clip(seq[i]);
            states[i+1]=dynamics(states[i],seq[i],road.at(states[i][0]),gp);
        }
        Report out;
        for(int k=0;k<iterations;++k) {
            backward(seq);
            double baseline=value(states,seq);
            if(k==0) out.before=baseline;
            ++out.iterations;
            out.after=baseline;
            bool improved=false;
            for(double step:{1.,.5,.25,.125,.0625}) {
                for(int i=0;i<n;++i){
                    const auto& l=lin[i];
                    U u=seq[i];
                    for(int a=0;a<2;++a) {
                        u[a]+=step*l.d[a];
                        for(int j=0;j<5;++j) u[a]+=l.K[a][j]*(trial[i][j]-states[i][j]);
                    }
                    candidate[i]=clip(u);
                    if(linear) {
                        trial[i+1]=states[i+1];
                        for(int j=0;j<5;++j) {
                            for(int a=0;a<5;++a) trial[i+1][j]+=l.F[j][a]*(trial[i][a]-states[i][a]);
                            for(int a=0;a<2;++a) trial[i+1][j]+=l.F[j][5+a]*(candidate[i][a]-seq[i][a]);
                        }
                    } else trial[i+1]=dynamics(trial[i],candidate[i],road.at(trial[i][0]),gp);
                }
                double next=value(trial,candidate);
                if(next<baseline-1e-9) {
                    seq.swap(candidate);
                    states.swap(trial);
                    ++out.accepted;
                    out.after=next;
                    improved=true;
                    break;
                }
            }
            if(linear||!improved) break;
        }
        for(auto& z:states) {
            Row r=road.at(z[0]);
            out.violation=std::max({out.violation,z[1]-r[5]+cfg.margin+reserve,
                                    -z[1]-r[6]+cfg.margin+reserve});
        }
        if(policy) {
            backward(seq);
            policy->clear();
            for(int i=0;i<n;++i) policy->push_back({states[i],seq[i],lin[i].K});
        }
        return out;
    }
};
} // namespace race
