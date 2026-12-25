add_library(quadnav_common STATIC src/validation.cpp)
add_library(quadnav::common ALIAS quadnav_common)
target_sources(quadnav_common PUBLIC FILE_SET HEADERS BASE_DIRS include FILES
  include/quadnav/common/commands.hpp
  include/quadnav/common/errors.hpp
  include/quadnav/common/map.hpp
  include/quadnav/common/path.hpp
  include/quadnav/common/trajectory_point.hpp
  include/quadnav/common/vehicle_parameters.hpp
  include/quadnav/common/vehicle_state.hpp
  include/quadnav/common/version.hpp)
target_compile_definitions(quadnav_common PUBLIC QUADNAV_VERSION="${PROJECT_VERSION}")
target_link_libraries(quadnav_common PUBLIC Eigen3::Eigen PRIVATE quadnav_options)
