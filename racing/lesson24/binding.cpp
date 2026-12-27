#include "controller.hpp"
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace ocl;

NB_MODULE(ocl_tracking24, m) {
    // Tuning is registered by ocl_pid21, imported first by the experiment.
    nb::class_<Tracker>(m, "Tracker")
        .def(nb::init<Tuning, const std::vector<Point>&, std::vector<GainRow>>())
        .def("reset", &Tracker::reset)
        .def("project", [](const Tracker& c, double x, double y, double yaw, double vx) {
            auto q = c.project({x,y,yaw,vx});
            return nb::make_tuple(q.s,q.ey,q.epsi);
        })
        .def("step", [](Tracker& c, double x, double y, double yaw, double vx,
                       double vref, double actual_wheel) {
            auto u = c.step({x,y,yaw,vx},vref,actual_wheel);
            return nb::make_tuple(u.match.s,u.match.ey,u.match.epsi,u.delta,u.acceleration);
        });
}
