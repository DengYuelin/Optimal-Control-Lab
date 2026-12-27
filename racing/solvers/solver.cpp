// C++ deployment: generated C model, derivatives and active-set QP.
// The full INI car is only called by the Python experiment, never here.
#include "vehicle.h"
#include "../advanced/model.hpp"
#include <memory>
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/string.h>
#include <random>
#include <chrono>
using namespace race;
namespace nb = nanobind;

namespace {
constexpr int H=16, nDecision=2*H; // steering and acceleration per interval
using Plan = std::array<U,H>;
using Preview = std::array<Row,H>;
using Jacobian = Vec<35>;               // CasADi column major [A B]
using Columns = std::array<X,nDecision>;
using Clock = std::chrono::steady_clock;
constexpr X Q{0.,324.,16.,2.25,.36};
constexpr U R{1.,.055}, lo{-.466,-6.}, hi{.434,6.};
constexpr double penalty=500., tol=1e-6;
double us(Clock::time_point start) {
    return std::chrono::duration<double,std::micro>(Clock::now()-start).count();
}
X step(X x,U u,double k,Jacobian* jac=nullptr) {
    const double *in[]={x.data(),u.data(),&k};
    X y;
    double *out[]={y.data(),jac?jac->data():nullptr};
    if(jac) sensitivity(in,out,nullptr,nullptr,0);
    else transition(in,out,nullptr,nullptr,0);
    return y;
}
X error(X x,const Row& r) {
    return {0,x[1]-r[7],x[2]-r[8],x[3]-r[9],x[4]-r[10]};
}
struct Score {
    double J=0., violation=0.;
    X next{};
};
Score rollout(X x,const Plan& U0,const Preview& road,double width,bool hard) {
    Score score;
    for(int i=0;i<H;++i) {
        x=step(x,U0[i],road[i][4]);
        if(i==0) score.next=x;
        X e=error(x,road[i]);
        for(int j=1;j<5;++j) score.J+=.5*Q[j]*sq(e[j]);
        for(int j=0;j<2;++j) score.J+=.5*R[j]*sq(U0[i][j]);
        double gap=std::max(0.,std::abs(x[1])-width);
        score.violation=std::max(score.violation,gap);
        if(!hard) score.J+=.5*penalty*sq(gap);
    }
    return score;
}

// x_i(measured) - xbar_i = Phi_i*(x0 - xbar0) + S_i*du.
// Precompute the Hessian and constraint normals without reading the new packet.
struct LocalQP {
    Vec<nDecision*nDecision> h{};
    Vec<nDecision> g{}, lb{}, ub{};
    Vec<H*nDecision> a{};
    Vec<H> lower{}, upper{};
    std::array<Columns,H> S{};
    std::array<Jacobian,H> D{};
    std::array<X,H> w{};
    X initial;
    LocalQP(X x,const Plan& plan,const Preview& road,double width,bool hard):initial(x) {
        Columns prev{};
        for(int i=0;i<H;++i) {
            auto& J=D[i];
            x=step(x,plan[i],road[i][4],&J);
            X e=error(x,road[i]);
            w[i]=Q;
            if(!hard && std::abs(x[1])>width) {
                w[i][1]+=penalty;
                e[1]=(Q[1]*e[1]+penalty*(x[1]-std::copysign(width,x[1])))/w[i][1];
            }
            lower[i]=hard?-width-x[1]:-1e6;
            upper[i]=hard?width-x[1]:1e6;
            auto& cur=S[i];
            for(int b=0;b<2;++b) {
                int j=2*i+b;
                h[j*nDecision+j]=R[b];
                g[j]=R[b]*plan[i][b];
                lb[j]=lo[b]-plan[i][b];
                ub[j]=hi[b]-plan[i][b];
            }
            for(int j=0;j<2*i+2;++j) {
                for(int r=0;r<5;++r) {
                    if(j>=2*i) cur[j][r]=J[(5+j-2*i)*5+r];
                    else for(int b=0;b<5;++b) cur[j][r]+=J[5*b+r]*prev[j][b];
                    g[j]+=cur[j][r]*w[i][r]*e[r];
                }
                a[j*H+i]=cur[j][1];
                for(int b=0;b<=j;++b) {
                    double v=0;
                    for(int r=1;r<5;++r) v+=cur[j][r]*w[i][r]*cur[b][r];
                    h[nDecision*j+b]+=v;
                    if(j!=b) h[nDecision*b+j]+=v;
                }
            }
            prev=cur;
        }
    }

    // Condense the state innovation, solve, then verify finite values and KKT.
    bool solve(X measured,Vec<nDecision>& du,double &stationarity) const {
        Vec<nDecision> cost=g;
        Vec<H> l=lower, u=upper;
        X dx;
        for(int j=0;j<5;++j) dx[j]=measured[j]-initial[j];
        for(int i=0;i<H;++i) {
            X next{};
            for(int r=0;r<5;++r)
                for(int j=0;j<5;++j) next[r]+=D[i][5*j+r]*dx[j];
            dx=next;
            for(int j=0;j<2*i+2;++j)
                for(int r=1;r<5;++r) cost[j]+=S[i][j][r]*w[i][r]*dx[r];
            l[i]-=dx[1]; u[i]-=dx[1];
        }
        const double *arg[direction_SZ_ARG]={h.data(),cost.data(),a.data(),l.data(),u.data(),lb.data(),ub.data()};
        Vec<nDecision> lam{};
        Vec<H> eta{};
        double *res[direction_SZ_RES]={du.data(),lam.data(),eta.data()};
        casadi_int iw[direction_SZ_IW];
        double work[direction_SZ_W];
        if(direction(arg,res,iw,work,0) || !finite(du)||!finite(lam)||!finite(eta)) return false;
        auto kkt=[](double z,double low,double high,double multiplier) {
            double slack=multiplier>0?high-z:z-low;
            return z>=low-tol && z<=high+tol && std::abs(slack*multiplier)<1e-5;
        };
        for(int i=0;i<H;++i) {
            double y=0;
            for(int j=0;j<nDecision;++j) y+=a[H*j+i]*du[j];
            if(!kkt(y,l[i],u[i],eta[i])) return false;
        }
        stationarity=0;
        for(int i=0;i<nDecision;++i) {
            if(!kkt(du[i],lb[i],ub[i],lam[i])) return false;
            double d=cost[i]+lam[i];
            for(int j=0;j<nDecision;++j) d+=h[j*nDecision+i]*du[j];
            for(int j=0;j<H;++j) d+=a[i*H+j]*eta[j];
            stationarity=std::max(stationarity,std::abs(d));
        }
        return stationarity<1e-5;
    }
};

struct Result {
    Plan plan{};
    int calls=0;
    bool converged=false;
    double kkt=0.;
    std::string status="limit";
};

Result sqp(X x,Plan U0,const Preview& road,double width,bool hard,const LocalQP* early) {
    Result report;
    Score base=rollout(x,U0,road,width,hard);
    int limit=early ? 1 : 10;
    for(int i=0;i<limit;++i) {
        Vec<nDecision> du{};
        double residual=0;
        bool ok=early ? early->solve(x,du,residual)
                      : LocalQP(x,U0,road,width,hard).solve(x,du,residual);
        ++report.calls;
        report.kkt=std::max(report.kkt,residual);
        if(!ok) { report.status="qp_rejected"; break; }
        double norm=0;
        for(double d:du) norm=std::max(norm,std::abs(d));
        if(norm<1e-4) { report.converged=true; report.status="stationary"; break; }
        bool accepted=false;
        for(double scale:{1.,.5,.25,.125,.0625}) {
            Plan candidate=U0;
            for(int j=0;j<H;++j)
                candidate[j]=clip({U0[j][0]+scale*du[2*j],U0[j][1]+scale*du[2*j+1]});
            Score next=rollout(x,candidate,road,width,hard);
            // For hard bounds reduce the primal defect before comparing scores.
            bool feasible=!hard || next.violation<=tol;
            if((hard && base.violation>tol && next.violation<base.violation) ||
               (feasible && next.J<base.J)) {
                accepted=true;
                base=next;
                U0=candidate;
                break;
            }
        }
        if(!accepted) { report.status="no_descent"; break; }
        if(early) report.status="one_qp";
    }
    report.plan=U0;
    return report;
}

Result sample(X x,const Plan& warm,const Preview& road,double width,int count,unsigned seed) {
    // The Gaussian proposal is also the local prior before actuator clipping.
    // The random draws for smaller budgets are prefixes of the larger batch.
    Result result;
    result.plan=warm;
    result.calls=count;
    std::mt19937 rng(seed);
    std::normal_distribution<double> normal;
    double best=1e300;
    std::vector<Plan> noise(count);
    std::vector<double> cost(count,1e300);
    for(int k=0;k<count;++k) {
        Plan u;
        for(int j=0;j<H;++j) {
            noise[k][j]={.085*normal(rng),1.05*normal(rng)};
            u[j]=clip({warm[j][0]+noise[k][j][0],warm[j][1]+noise[k][j][1]});
        }
        auto r=rollout(x,u,road,width,true);
        if(r.violation>tol) continue;
        cost[k]=r.J;
        if(r.J<best) { result.plan=u; best=r.J; }
    }
    result.status="no_sample";
    if(best<1e300) {
        Plan sum{};
        double total=0;
        for(int k=0;k<count;++k) {
            double a=std::exp(-(cost[k]-best)/1.8);
            total+=a;
            for(int j=0;j<H;++j) for(int b=0;b<2;++b) sum[j][b]+=a*noise[k][j][b];
        }
        Plan avg;
        for(int j=0;j<H;++j)
            avg[j]=clip({warm[j][0]+sum[j][0]/total,warm[j][1]+sum[j][1]/total});
        if(rollout(x,avg,road,width,true).violation<=tol) {
            result.plan=avg; result.status="weighted";
        } else result.status="best_valid";
    }
    return result;
}

struct Driver {
    Route road;
    std::string mode;
    double width;
    int count;
    bool hard;
    Plan warm{};
    Preview preview{};
    X predicted{};
    std::unique_ptr<LocalQP> early;
    bool ready=false;

    Driver(std::vector<Row> path,std::string m,double limit,int n):
        road(std::move(path),false),mode(m),width(limit),count(n),hard(m!="soft") {
        if(!(width>0 && std::isfinite(width)) || count<1 || count>20000 ||
          !(mode=="rti"||mode=="sqp"||mode=="soft"||mode=="mppi"))
            throw std::invalid_argument("invalid solver options");
    }
    // No current observation is available when this method runs.
    void prepare(X expected,Plan seed) {
        if(!finite(expected)) throw std::invalid_argument("bad prior");
        predicted=expected;
        warm=seed;
        X y=predicted;
        for(int i=0;i<H;++i) {
            warm[i]=clip(warm[i]);
            preview[i]=road.at(y[0]);
            y=step(y,warm[i],preview[i][4]);
        }
        if(mode=="rti") early=std::make_unique<LocalQP>(predicted,warm,preview,width,true);
        ready=true;
    }
    nb::tuple command(X measured,unsigned seed) {
        if(!ready || !finite(measured)) throw std::invalid_argument("bad measurement or unprepared solver");
        ready=false;
        const double v=std::max(0.,measured[3]-.12);
        // At one sample the steering target cannot change the next lateral position.
        const bool impossible=std::abs(measured[1]+.04*v*std::sin(measured[2]))>width+tol &&
                              measured[1]*std::sin(measured[2])>=0;
        Result r;
        if(hard && impossible) { r.plan=warm; r.status="first_gate_unreachable"; }
        else r=mode=="mppi" ? sample(measured,warm,preview,width,count,seed)
                              : sqp(measured,warm,preview,width,hard,early.get());
        Score check=rollout(measured,r.plan,preview,width,hard);
        bool reject=hard && check.violation>tol;
        U sent=reject ? clip({-.75*measured[1]-.58*measured[2]+preview[0][10],-1.5})
                      : r.plan[0];
        return nb::make_tuple(sent,r.plan,r.status,r.calls,r.kkt,check.violation,reject,check.J);
    }
};
} // namespace

NB_MODULE(ocl_solvers,m) {
    m.def("step",[](X x,U u,double k){
        Jacobian J;
        X y=step(x,u,k,&J);
        return nb::make_tuple(y,J);
    });
    m.def("original",[](X x,U u,double k){
        Row r{}; r[4]=k;
        return dynamics(x,u,r,Residual{});
    });
    nb::class_<Driver>(m,"Driver")
        .def(nb::init<std::vector<Row>,std::string,double,int>())
        .def("prepare",&Driver::prepare)
        .def("command",&Driver::command)
        .def_ro("preview",&Driver::preview);
}
