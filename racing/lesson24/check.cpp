#include "controller.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

static void expect(double value, double goal) {
    if (!(std::abs(value-goal) < 1e-12)) throw std::runtime_error("Tracker self-test failed");
}

template <class F>
static void rejects(F f) {
    try { f(); } catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Expected invalid_argument");
}

int main() {
    using namespace ocl;
    const Tuning p{{16,.8,1.6},{5,1},{-.466,.434},{-10,10},.12137,.04,0};
    const std::vector<Point> path{{-1,-1,0},{0,0,0},{1,1,0},{2,2,0}};
    const GainRow a{0,0,.01,1,2,.5}, b{1,.1,.05,3,4,1.5};
    Tracker c(p,path,{a,b});
    const auto pose = [&](double s, double y, double psi) {
        return Observation{s+p.lr*std::cos(psi), y+p.lr*std::sin(psi), psi, 1.};
    };
    const auto x = pose(.5,.02,.03);
    expect(c.project(x).s,.5);
    auto cmd = c.step(x,1.2,.08);
    expect(cmd.delta,.03 - 2*.02 - 3*.03 - (.08-.05));
    expect(cmd.acceleration,1.008);
    expect(c.step(x,1.2,.08).acceleration,1.016);
    c.reset();
    expect(c.step(x,1.2,.08).acceleration,cmd.acceleration);
    expect(c.step(pose(-.5,0,0),1.,0).delta,.01);
    expect(c.step(pose(1.5,0,0),1.,.1).delta,.05);
    expect(c.step(pose(.5,1,0),1.,0).delta,p.angle[0]);
    expect(c.step(pose(.5,-1,0),1.,0).delta,p.angle[1]);

    // Both segments share the closest point. Halfway between the two
    // segment headings the reference turns through 45 degrees.
    Tracker bend(p,{{0,0,0},{1,1,0},{2,1,1}}, {a,b});
    const auto vertex = pose(1.02,-.02,0.);
    expect(bend.project(vertex).epsi, -std::acos(-1.)/4);
    expect(bend.step(vertex,1.,0.).match.epsi, -std::acos(-1.)/4);
    const auto inf = std::numeric_limits<double>::infinity();
    auto bad = b;
    bad[4] = inf;
    rejects([&]{ Tracker(p,path,{}); });
    rejects([&]{ Tracker(p,path,{b}); });
    rejects([&]{ Tracker(p,path,{a,a}); });
    rejects([&]{ Tracker(p,path,{a,b,a}); });
    rejects([&]{ Tracker(p,path,{a,bad}); });
    rejects([&]{ c.step(x,1.,inf); });
    rejects([&]{ c.step(x,inf,0.); });
    rejects([&]{ c.step(pose(0,inf,0),1.,0.); });
}
