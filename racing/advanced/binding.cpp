#include "controller.hpp"
#include "../lesson215/policy.hpp"
#include "../lesson29/lap_plan.hpp"
#include <nanobind/stl/string.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/pair.h>
namespace nb=nanobind;
using namespace race;
NB_MODULE(ocl_race,m) {
    m.def("plan_lap",&ocl::lap_plan);
    nb::class_<ocl::sac::Policy>(m,"Actor")
        .def(nb::init<const std::string&>())
        .def("step",&ocl::sac::Policy::step);
    nb::class_<Route>(m,"Route")
        .def(nb::init<std::vector<Row>,bool>()).def("project",&Route::project)
        .def("at",&Route::at).def_ro("length",&Route::length);
    nb::class_<Residual>(m,"Residual")
        .def(nb::init<>()).def_rw("basis",&Residual::basis).def_rw("inv",&Residual::inv)
        .def("eval",&Residual::eval).def("validate",&Residual::validate);
    nb::class_<Memory>(m,"Memory")
        .def(nb::init<>()).def_rw("points",&Memory::points).def_rw("length",&Memory::length)
        .def("interpolate",&Memory::interpolate).def("validate",&Memory::validate);
    nb::class_<Options>(m,"Options").def(nb::init<>())
        .def_rw("contour",&Options::contour).def_rw("free_line",&Options::free_line)
        .def_rw("robust",&Options::robust).def_rw("noise",&Options::noise)
        .def_rw("mu",&Options::mu).def_rw("margin",&Options::margin)
        .def_rw("iterations",&Options::iterations).def_rw("horizon",&Options::horizon);
    nb::enum_<Mode>(m,"Mode").value("offline",Mode::offline)
        .value("linear",Mode::linear).value("nonlinear",Mode::nonlinear);
    nb::class_<Report>(m,"Report")
        .def_ro("iterations",&Report::iterations).def_ro("accepted",&Report::accepted)
        .def_ro("before",&Report::before).def_ro("after",&Report::after)
        .def_ro("violation",&Report::violation);
    nb::class_<Controller>(m,"Controller")
        .def(nb::init<const Route&,Options,Residual,Memory,Mode,bool,double,double>())
        .def("prepare",&Controller::prepare).def("request",&Controller::request)
        .def("acknowledge",&Controller::acknowledge).def("reset",&Controller::reset)
        .def("fallback",&Controller::fallback)
        .def("plan",[](const Controller& c){
            nb::list a;
            for(auto& p:c.plan()) a.append(nb::make_tuple(p.x,p.u,p.K));
            return a;
        });
    m.def("dynamics",&dynamics);
    m.def("solve",[](const Route& route, const Options& opt,const Residual& g,
                     const Memory& mem,X x,std::vector<U> seq,bool linear){
        g.validate();mem.validate();
        Optimizer solver(route,opt,g,mem);
        auto stats=solver.solve(x,seq,opt.iterations,linear);
        return nb::make_tuple(seq,stats);
    });
}
