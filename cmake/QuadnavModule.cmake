# Warnings and sanitizers shared by every target compiled in this project.
add_library(quadnav_options INTERFACE)
target_compile_options(quadnav_options INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
if(QUADNAV_SANITIZE)
  target_compile_options(quadnav_options INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(quadnav_options INTERFACE -fsanitize=address,undefined)
endif()

# quadnav_add_algorithm_module(<name> <header>...)
#
# Declares quadnav::<name>, which sees only its own headers and quadnav::common.
# Including another algorithm module's header therefore fails to compile; the
# all_verify_interface_header_sets target compiles each header alone to check.
# The target is header-only until the module has sources; it then becomes a
# normal library here.
function(quadnav_add_algorithm_module name)
  list(TRANSFORM ARGN PREPEND include/quadnav/${name}/ OUTPUT_VARIABLE headers)
  add_library(quadnav_${name} INTERFACE)
  add_library(quadnav::${name} ALIAS quadnav_${name})
  target_sources(quadnav_${name} INTERFACE FILE_SET HEADERS BASE_DIRS include FILES ${headers})
  target_link_libraries(quadnav_${name} INTERFACE quadnav::common)
endfunction()
