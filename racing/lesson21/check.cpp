#include "controller.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

static void check(bool value) {
    if (!value) throw std::runtime_error("PID self-test failed");
}

int main() {
    const ocl::Tuning p{{16,.8,1.6},{5,1},{-.466,.434},{-10,10},.12137,.04,0};
    ocl::Controller c(p, {{0,0,0},{1,1,0},{2,2,0}});
    const ocl::Observation at{.5+p.lr,.01,0,1.2};
    const auto a = c.step(at,1.2);
    check(std::abs(a.match.s-.5)<1e-12 && std::abs(a.delta+.16032)<1e-12);
    check(a.acceleration==0);
    const auto state = c.memory();
    check(std::abs(state[0]+.0004)<1e-12 && state[1]==0 && std::abs(state[2]+.01)<1e-12);
    for (double invalid : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        for (int col=0; col<5; ++col) {
            double v[] = {at.x,at.y,at.yaw,at.vx,1.2};
            v[col] = invalid;
            try {
                c.step({v[0],v[1],v[2],v[3]},v[4]);
                return 2;
            } catch (const std::invalid_argument&) {}
            check(state==c.memory());
        }
    }
    check(c.step({1,1,0,0},20).delta==p.angle[0]);
    check(c.step({1,-1,0,0},20).delta==p.angle[1]);
    c.reset();
    check(c.memory()==std::array<double,3>{});
    for (int j=0; j<100; ++j)
        check(c.step({1,0,0,0},20).acceleration==10);
    check(c.step({1,0,0,1.2},1.2).acceleration==0);
    c.reset();
    try {
        c.step({0,0,std::numeric_limits<double>::quiet_NaN(),0},1.2);
        return 1;
    } catch (const std::invalid_argument&) {}
    check(c.step(at,1.2).delta==a.delta);
    check(c.project({1,0,3.141592653589793,0}).epsi<0);
}
