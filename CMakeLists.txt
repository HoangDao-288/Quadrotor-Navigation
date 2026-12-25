cmake_minimum_required(VERSION 3.24)
project(quadnav VERSION 0.1.0 LANGUAGES CXX)

option(QUADNAV_BUILD_TESTS "Build the C++ unit tests" ON)
option(QUADNAV_BUILD_PYTHON "Build the pybind11 extension" ON)
option(QUADNAV_SANITIZE "Enable AddressSanitizer and UBSan" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_VERIFY_INTERFACE_HEADER_SETS ON)

include(cmake/QuadnavModule.cmake)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)

# Dependency rule: algorithm modules link only to common.
add_subdirectory(cpp/common)
add_subdirectory(cpp/planning)
add_subdirectory(cpp/trajectory)
add_subdirectory(cpp/control)
add_subdirectory(cpp/allocation)

if(QUADNAV_BUILD_PYTHON)
  add_subdirectory(cpp/bindings)
endif()

if(QUADNAV_BUILD_TESTS)
  enable_testing()
  add_subdirectory(cpp/tests)
endif()
