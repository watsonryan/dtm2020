## @file CMakeLists.txt
# @brief Build the comparison driver against the embedded C++23 library.
# @author Watson

cmake_minimum_required(VERSION 3.25)
project(dtm2020_validation LANGUAGES CXX)

# Exercise the same target that an embedded consumer would link.
set(DTM2020_BUILD_TESTS OFF)
set(DTM2020_BUILD_CLI OFF)
set(DTM2020_INSTALL OFF)
set(DTM2020_ENABLE_RESEARCH ON)
set(DTM2020_STRICT_FP ON)
add_subdirectory(.. library)
add_executable(dtm2020_compare driver.cpp)
target_link_libraries(dtm2020_compare PRIVATE dtm2020::dtm2020)
set_target_properties(dtm2020_compare PROPERTIES CXX_EXTENSIONS OFF)
