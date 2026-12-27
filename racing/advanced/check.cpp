#include "controller.hpp"
#include <iostream>
using namespace race;
void check(bool test){if(!test) throw std::runtime_error("Failed check");}
int main(){
    std::vector<Row> rows;
    for(int i=0;i<=80;++i) rows.push_back({i*.1,i*.1,0,0,0,.9,.9,0,0,2.,0.});
    Route route(rows,false);
    X obs{lr+.5,.08,.03,2.,0.};
    X x=route.project(obs,.5);
    check(x[1]>0 && std::abs(x[2]-.03)<1e-10);
    Controller c(route,{}, {}, {}, Mode::nonlinear,false,0,6);
    c.prepare();
    auto [u,t]=c.request(x);
    check(t.after<=t.before&&t.accepted>0&&u[0]<0);
    c.acknowledge(u,true);
    auto next=c.request({.6,-.3,-.1,1.8,0});
    check(c.acknowledge(next.first,false)==u);
    c.reset();
    auto again=c.request(x);
    check(c.acknowledge(again.first,false)==U{});
    bool failed=false;
    try { c.request({0,0,NAN,1,0}); } catch(const std::invalid_argument&){failed=true;}
    check(failed);
    c.reset();
    auto prior=c.acknowledge(c.request(x).first,true);
    U brake=c.fallback();
    check(brake[0]==prior[0] && brake[1]==-1.5);
    check(c.acknowledge(c.request(x).first,false)==brake);
    Residual g;g.basis={{0,0,0,1,-.2}};g.inv={{.9}};g.validate();
    auto y=g.eval({}, {},true);
    check(std::abs(y[0]-1)<1e-12 && std::abs(y[2]-std::sqrt(.1))<1e-9);
    Memory m;m.length=2;m.points={{0,0,0,1,0,2},{1,.2,0,1,0,1},{2,0,0,1,0,0}};m.validate();
    check(std::abs(m.interpolate(2.5)[5]+.5)<1e-9);
    std::cout<<"projection, iLQR cost descent, saturation/hold, reset, GP and lap memory passed\n";
}
