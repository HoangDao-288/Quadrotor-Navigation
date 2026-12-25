#include <pybind11/pybind11.h>

#include <string>

#include "quadnav/common/version.hpp"

// The only translation unit allowed to know about Python.
PYBIND11_MODULE(_core, m) {
  m.doc() = "quadnav C++ core";
  m.def("version", [] { return std::string(quadnav::version()); }, "Version of the C++ core");
}
