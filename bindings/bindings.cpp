#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>

#include "QuaternionLib/quaternion.h"
#include "QuaternionLib/stateful_converter.h"

namespace py = pybind11;
using namespace QuatLib;

using BScalar = double;

void register_quaternionlib(py::module_ &m) {
    m.doc() = "Continuity-Aware Quaternion to Euler conversion library";

    py::enum_<RotationOrder>(m, "RotationOrder")
        .value("XYX", RotationOrder::XYX)
        .value("YZY", RotationOrder::YZY)
        .value("ZXZ", RotationOrder::ZXZ)
        .value("XZX", RotationOrder::XZX)
        .value("YXY", RotationOrder::YXY)
        .value("ZYZ", RotationOrder::ZYZ)
        .value("XYZ", RotationOrder::XYZ)
        .value("YZX", RotationOrder::YZX)
        .value("ZXY", RotationOrder::ZXY)
        .value("XZY", RotationOrder::XZY)
        .value("YXZ", RotationOrder::YXZ)
        .value("ZYX", RotationOrder::ZYX)
        .export_values();

    py::class_<EulerAngles<BScalar>>(m, "EulerAngles")
        .def_property_readonly("angles", [](const EulerAngles<BScalar>& self) -> Eigen::Vector3d {
            return self.angles;
        }, "Euler angles in radians, in the order the axes are named (ZYX: [yaw, pitch, roll])");

    py::class_<StatefulConverter<BScalar>>(m, "Converter")
        .def(py::init<RotationOrder, size_t>(),
             py::arg("order"), py::arg("history_size") = 2,
             "Create a converter for one rotation order. history_size >= 2 (the predictor uses the last two frames).")

        .def("update", [](StatefulConverter<BScalar>& self,
                          py::array_t<double, py::array::c_style | py::array::forcecast> input_array,
                          double dt) {

             py::buffer_info buf = input_array.request();

             if (buf.ndim != 1 || buf.size != 4) {
                 throw py::value_error("Input quaternion must be a 1D array of 4 elements [x, y, z, w]");
             }

             const double* ptr = static_cast<const double*>(buf.ptr);
             // Eigen's constructor takes (w, x, y, z); the Python API is scalar-last [x, y, z, w].
             // Invalid input (NaN, zero length, negative dt) raises ValueError.
             Eigen::Quaternion<BScalar> q(ptr[3], ptr[0], ptr[1], ptr[2]);
             return self.update(q, dt);
        },
        py::arg("coeffs"), py::arg("dt") = 1.0,
        "Convert quaternion coefficients [x, y, z, w]. Optional dt (seconds) for variable frame rates.")

        .def("reset", &StatefulConverter<BScalar>::reset, "Clear the history buffer.")
        .def("set_order", &StatefulConverter<BScalar>::set_order, py::arg("new_order"),
             "Change the rotation order (resets history).");
}

PYBIND11_MODULE(quaternionlib, m) {
    register_quaternionlib(m);
}