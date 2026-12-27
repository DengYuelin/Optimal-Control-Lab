#include "controller.hpp"
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace ocl;

NB_MODULE(ocl_pid21, m) {
    nb::class_<Tuning>(m, "Tuning")
        .def(nb::init<>())
        .def_rw("pid", &Tuning::steering)
        .def_rw("pi", &Tuning::speed)
        .def_rw("steer", &Tuning::angle)
        .def_rw("accel", &Tuning::acceleration)
        .def_rw("lr", &Tuning::lr)
        .def_rw("Ts", &Tuning::period)
        .def_rw("s0", &Tuning::start);
    nb::class_<Controller>(m, "Controller")
        .def(nb::init<Tuning, const std::vector<Point>&>())
        .def("reset", &Controller::reset)
        .def("memory", &Controller::memory)
        .def("project", [](const Controller& c, double x, double y, double yaw, double vx) {
            auto q = c.project({x,y,yaw,vx});
            return nb::make_tuple(q.s,q.ey,q.epsi);
        })
        .def("step", [](Controller& c, double x, double y, double yaw, double vx, double vref) {
            auto u = c.step({x,y,yaw,vx},vref);
            return nb::make_tuple(u.match.s,u.match.ey,u.match.epsi,u.delta,u.acceleration);
        });
}
