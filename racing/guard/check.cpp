#include "speed.hpp"
#include "residual.hpp"
#include "supervisor.hpp"
#include <stdexcept>
static void check(bool ok) {if(!ok) throw std::runtime_error("Guard regression");}
int main() {
    std::vector<race::Row> rows{{0,0,0,0,.2,1,1,0,0,3,0},{1,1,0,0,.3,1,1,0,0,3,0},{2,0,0,0,.2,1,1,0,0,3,0}};
    auto speed=guard::speed_table(rows,{2.,1.});
    check(std::abs(speed[0][9]-2.2)<1e-12 && speed[0][9]==speed.back()[9]);
    guard::Supervisor s(rows,true);
    const race::X x{0,0,0,2,0};
    const race::U request{.02,2};
    guard::Correction w{};
    check(guard::corrected(x,{},request,w)==request);
    w[0][0]=1; w[1][0]=-5;
    auto adjusted=guard::corrected(x,{},request,w);
    check(std::abs(adjusted[0]-.06)<1e-12 && std::abs(adjusted[1]-1.2)<1e-12);
    check(guard::corrected(x,{},{.42,-5.8},w)==race::U{.434,-6.});
    const auto good=s.decide(x,request,100,false,false,-1,false,false);
    check(good.status=="ok" && good.sent==request);
    s.accept(good);
    auto d=s.decide(x,{.1,6},40001,false,false,-1,false,false);
    check(d.discard && d.status=="measuredLate" && d.sent==request);
    s.accept(d);
    d=s.decide(x,{.1,6},200,true,false,-1,false,false);
    check(d.discard && d.status=="forcedLate" && d.sent[1]==-1.5);
    s.accept(d);
    check(s.decide(x,request,200,false,false,-1,false,false).status=="recover");
    s.reset();
    check(s.decide(x,request,200,false,true,-1,false,false).status=="unfinished");
    check(s.decide(x,request,200,false,false,.02,false,false).status=="infeasible");
    d=s.decide(x,{NAN,0},200,false,false,-1,false,false);
    check(d.discard && d.status=="invalid" && d.sent[0]==0);
    for(double v=0.;v<4.;v+=.02) {
        double room=.14+v*v/(2*guard::decel);
        double u=guard::limit(v,room);
        check(guard::used(v,u)<=room-.14*(1-guard::fraction)+1.e-12);
        if(u<5.99999) check(guard::used(v,u+1.e-5)>room-.14*(1-guard::fraction));
    }
    // Positive clearance now, but a large left request cannot be held
    // for the first 40 ms while leaving a feasible braking continuation.
    d=s.decide({0,.7,.22,2.5,.14},{.38,0},200,false,false,-1,true,false);
    check(d.changed && !d.emergency && d.forecast>0);
    check(std::abs(d.sent[0]-.18)<1.e-12 && d.sent[1]==0);
    check(s.decide({0,0,0,5,0},request,200,false,false,-1,true,false).emergency);
    check(s.decide({0,.95,0,2,0},request,200,false,false,-1,true,false).emergency);
}
