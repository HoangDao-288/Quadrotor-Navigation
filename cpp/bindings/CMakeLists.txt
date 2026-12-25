find_package(Python 3.12 EXACT REQUIRED COMPONENTS Interpreter Development.Module)

# Use the pybind11 from the project venv; Ubuntu 22.04's 2.9 predates Python 3.12.
execute_process(
  COMMAND ${Python_EXECUTABLE} -m pybind11 --cmakedir
  OUTPUT_VARIABLE pybind11_DIR
  OUTPUT_STRIP_TRAILING_WHITESPACE
  COMMAND_ERROR_IS_FATAL ANY)
find_package(pybind11 3 REQUIRED CONFIG)

pybind11_add_module(quadnav_core module.cpp)
target_link_libraries(quadnav_core PRIVATE
  quadnav::common quadnav::planning quadnav::trajectory quadnav::control
  quadnav::allocation quadnav_options)
set_target_properties(quadnav_core PROPERTIES
  OUTPUT_NAME _core
  LIBRARY_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/python/quadnav)
