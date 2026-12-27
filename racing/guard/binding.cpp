#include "speed.hpp"
#include "residual.hpp"
#include "supervisor.hpp"
#include <nanobind/stl/string.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/vector.h>
namespace nb=nanobind;
NB_MODULE(ocl_guard,m) {
    m.def("speed_table",&guard::speed_table);
    m.def("corrected",&guard::corrected);
    using guard::Decision;
    using guard::Supervisor;
    nb::class_<Decision>(m,"Decision")
        .def_ro("sent",&Decision::sent).def_ro("status",&Decision::status)
        .def_ro("discard",&Decision::discard).def_ro("changed",&Decision::changed)
        .def_ro("emergency",&Decision::emergency).def_ro("h",&Decision::h)
        .def_ro("upper",&Decision::upper).def_ro("forecast",&Decision::forecast);
    nb::class_<Supervisor>(m,"Supervisor")
        .def(nb::init<std::vector<race::Row>,bool>())
        .def("decide",&Supervisor::decide).def("accept",&Supervisor::accept)
        .def("reset",&Supervisor::reset).def("clearance",&Supervisor::clearance)
        .def("braking",&Supervisor::braking);
}
