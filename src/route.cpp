#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <motion_planning_lab/route.hpp>

namespace py = pybind11;
using namespace motion_planning_lab;

PYBIND11_MODULE(native, module) {
    py::class_<Route>(module, "Route")
        .def_readonly("decision", &Route::decision)
        .def_readonly("waypoint", &Route::waypoint)
        .def_readonly("hazard", &Route::hazard);
    py::class_<RoutePlanner>(module, "RoutePlanner")
        .def(py::init<bool>(), py::arg("pass_memory") = false)
        .def_property_readonly("box", &RoutePlanner::box)
        .def("plan", [](RoutePlanner& planner, Point xy, Point goal,
                       const py::iterable& objects, double margin) {
            std::vector<Track> tracks;
            for (auto object : objects) {
                tracks.push_back({object.attr("identity").cast<std::int64_t>(),
                                  object.attr("xy").cast<Point>(),
                                  object.attr("future").cast<std::vector<Point>>(),
                                  object.attr("moving").cast<bool>()});
            }
            return planner.plan(xy, goal, tracks, margin);
        }, py::arg("xy"), py::arg("goal"), py::arg("objects"), py::arg("margin"));
}
