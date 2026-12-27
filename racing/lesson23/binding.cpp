#include "dynamics.hpp"
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>

namespace nb = nanobind;
using namespace ocl;

NB_MODULE(ocl_dynamics23, m) {
    nb::class_<TireModel>(m, "TireModel")
        .def(nb::init<>())
        .def_rw("lf", &TireModel::lf)
        .def_rw("lr", &TireModel::lr)
        .def_rw("m", &TireModel::mass)
        .def_rw("Iz", &TireModel::inertia)
        .def_rw("dt", &TireModel::dt)
        .def_rw("minV", &TireModel::min_speed)
        .def_rw("C", &TireModel::stiffness)
        .def_rw("limit", &TireModel::limit);
    nb::class_<Predictor>(m, "Predictor")
        .def(nb::init<TireModel,bool>())
        .def("reset", &Predictor::reset)
        .def("step", [](Predictor& model, double vx, double delta) {
            const auto result = model.step(vx,delta);
            return nb::make_tuple(result.vy,result.yaw_rate);
        });
}
