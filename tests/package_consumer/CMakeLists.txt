## @file CMakeLists.txt
# @brief Build a downstream executable against an installed or embedded DTM2020 library.
# @author Watson

cmake_minimum_required(VERSION 3.25)
project(dtm2020_package_consumer LANGUAGES CXX)

set(CMAKE_CXX_EXTENSIONS OFF)
if(DTM2020_SOURCE)
  add_subdirectory("${DTM2020_SOURCE}" dtm)
  if(DTM2020_BUILD_CLI OR DTM2020_BUILD_TESTS OR DTM2020_BUILD_BENCHMARKS OR DTM2020_INSTALL)
    message(FATAL_ERROR "Development and install options should be opt-in in a parent build")
  endif()
else()
  if(DTM2020_ENABLE_RESEARCH)
    find_package(dtm2020 0.2 CONFIG REQUIRED COMPONENTS research)
  else()
    find_package(dtm2020 0.2 CONFIG REQUIRED)
  endif()
  if(DEFINED DTM2020_ENABLE_RESEARCH AND NOT DTM2020_ENABLE_RESEARCH AND dtm2020_research_FOUND)
    message(FATAL_ERROR "Unexpected research component")
  endif()
endif()

# Rely entirely on the imported or embedded target for the C++ language requirement.
get_target_property(features dtm2020::dtm2020 INTERFACE_COMPILE_FEATURES)
if(NOT "cxx_std_23" IN_LIST features)
  message(FATAL_ERROR "Missing public C++23 requirement")
endif()
add_executable(dtm2020_package_consumer main.cpp)
target_link_libraries(dtm2020_package_consumer PRIVATE dtm2020::dtm2020)
if(DEFINED DTM2020_ENABLE_RESEARCH)
  target_compile_definitions(dtm2020_package_consumer PRIVATE EXPECT_RESEARCH=$<BOOL:${DTM2020_ENABLE_RESEARCH}>)
endif()

if(NOT SYNTHETIC)
  set(SYNTHETIC "${CMAKE_CURRENT_SOURCE_DIR}/../../testdata/operational_regression_coeff.dat")
endif()
enable_testing()
add_test(NAME consumer_sample COMMAND dtm2020_package_consumer "${SYNTHETIC}")
if(WIN32)
  set_tests_properties(consumer_sample PROPERTIES
    ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:dtm2020::dtm2020>")
endif()
