find_package(GTest REQUIRED)
include(GoogleTest)

# quadnav_add_test(<name> <library>...) builds <name>.cpp against the libraries.
function(quadnav_add_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE ${ARGN} quadnav_options GTest::gtest_main)
  gtest_discover_tests(${name})
endfunction()

quadnav_add_test(test_common quadnav::common)
quadnav_add_test(test_interfaces
  quadnav::planning quadnav::trajectory quadnav::control quadnav::allocation)
