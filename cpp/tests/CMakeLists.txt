find_package(GTest REQUIRED)
include(GoogleTest)

add_executable(test_common test_common.cpp)
target_link_libraries(test_common PRIVATE quadnav::common quadnav_options GTest::gtest_main)
gtest_discover_tests(test_common)
