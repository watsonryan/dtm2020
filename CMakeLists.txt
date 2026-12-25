## @file CMakeLists.txt
# @brief Build the DTM2020 library, optional applications, tests and install rules.
# @author Watson

cmake_minimum_required(VERSION 3.25)
project(dtm2020_cpp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_EXTENSIONS OFF)
option(DTM2020_BUILD_TESTS "Build tests" ${PROJECT_IS_TOP_LEVEL})
option(DTM2020_BUILD_CLI "Build the operational CLI and example" ${PROJECT_IS_TOP_LEVEL})
option(DTM2020_BUILD_BENCHMARKS "Build throughput benchmarks" OFF)
option(DTM2020_INSTALL "Generate library and package installation rules" ${PROJECT_IS_TOP_LEVEL})
option(DTM2020_STRICT_FP "Preserve finite checks and disable floating-point contraction" ON)
option(DTM2020_ENABLE_RESEARCH "Build the research model" ON)
option(DTM2020_ENABLE_PROFILE "Enable profiling-oriented optimization flags" OFF)
option(DTM2020_REQUIRE_REFERENCE_DATA "Require external coefficient tests for all enabled models" OFF)
set(DTM2020_OPERATIONAL_COEFF_FILE "" CACHE FILEPATH "Test path to DTM_2020_F107_Kp.dat")
set(DTM2020_RESEARCH_COEFF_FILE "" CACHE FILEPATH "Test path to DTM_2020_F30_ap60.dat")
set(DTM2020_SANITIZER "" CACHE STRING "Runtime sanitizer")
set_property(CACHE DTM2020_SANITIZER PROPERTY STRINGS "" address undefined thread)

include(cmake/warnings.cmake)
include(cmake/sanitizers.cmake)

# Supporting the C++23 language mode does not imply a usable <expected>.
try_compile(dtm2020_has_expected
  SOURCE_FROM_CONTENT expected.cpp [[
    #include <expected>
    int main() {
      std::expected<int, int> x = 1;
      std::expected<void, int> y = std::unexpected(2);
      return *x + y.error();
    }
  ]]
  NO_CACHE CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF
  OUTPUT_VARIABLE dtm2020_probe_log)
if(NOT dtm2020_has_expected)
  message(FATAL_ERROR "DTM2020 requires a C++23 compiler and standard library with std::expected.\n${dtm2020_probe_log}")
endif()

add_library(dtm2020
  src/dtm2020_operational.cpp
  src/error_utils.cpp
  src/model.cpp
  src/profile.cpp
  src/sigma_uncertainty.cpp)
add_library(dtm2020::dtm2020 ALIAS dtm2020)
if(WIN32 AND BUILD_SHARED_LIBS)
  set_target_properties(dtm2020 PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()
target_compile_features(dtm2020 PUBLIC cxx_std_23)
target_sources(dtm2020 PUBLIC FILE_SET HEADERS BASE_DIRS include FILES
  include/dtm2020/dtm2020.hpp
  include/dtm2020/dtm2020_operational.hpp
  include/dtm2020/error.hpp
  include/dtm2020/input.hpp
  include/dtm2020/logging.hpp
  include/dtm2020/model.hpp
  include/dtm2020/output.hpp
  include/dtm2020/result.hpp
  include/dtm2020/sigma_uncertainty.hpp)
if(DTM2020_ENABLE_RESEARCH)
  target_sources(dtm2020 PRIVATE src/dtm2020_research.cpp
    PUBLIC FILE_SET HEADERS FILES include/dtm2020/dtm2020_research.hpp)
  target_compile_definitions(dtm2020 PUBLIC DTM2020_ENABLE_RESEARCH=1)
endif()

if(DTM2020_STRICT_FP)
  dtm2020_apply_strict_fp_flags(dtm2020)
endif()
dtm2020_apply_common_warnings(dtm2020)
dtm2020_apply_runtime_flags(dtm2020)

## @brief Create an executable with the same warnings and runtime options as the library.
# @param name Executable target name.
# @param source C++ entry point relative to the calling directory.
function(dtm2020_program name source)
  add_executable(${name} "${source}")
  if(WIN32 AND BUILD_SHARED_LIBS)
    # Windows looks for the DLL beside the executable, including test programs.
    set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "$<TARGET_FILE_DIR:dtm2020>")
  endif()
  target_link_libraries(${name} PRIVATE dtm2020::dtm2020)
  dtm2020_apply_common_warnings(${name})
  dtm2020_apply_runtime_flags(${name})
endfunction()

if(DTM2020_BUILD_CLI)
  dtm2020_program(dtm2020_cli examples/dtm2020_cli.cpp)
  dtm2020_program(dtm2020_sample examples/sample.cpp)
endif()
if(DTM2020_BUILD_BENCHMARKS)
  dtm2020_program(dtm2020_workloads benchmarks/workloads.cpp)
endif()
if(DTM2020_INSTALL)
  include(cmake/install.cmake)
endif()
if(PROJECT_IS_TOP_LEVEL AND DTM2020_BUILD_TESTS)
  include(CTest)
endif()
if(DTM2020_REQUIRE_REFERENCE_DATA AND NOT (DTM2020_BUILD_TESTS AND BUILD_TESTING))
  message(FATAL_ERROR "DTM2020_REQUIRE_REFERENCE_DATA requires DTM2020_BUILD_TESTS and BUILD_TESTING")
endif()
if(DTM2020_BUILD_BENCHMARKS OR (DTM2020_BUILD_TESTS AND BUILD_TESTING))
  add_subdirectory(tests)
endif()

if(PROJECT_IS_TOP_LEVEL)
  # Only the explicit documentation target requires Doxygen.
  add_custom_target(docs
    COMMAND "${CMAKE_COMMAND}" "-DDTM2020_DOCS_OUTPUT=${PROJECT_BINARY_DIR}/doxygen"
            -P "${PROJECT_SOURCE_DIR}/cmake/check_documentation.cmake"
    COMMENT "Checking file headers and building the DTM2020 reference"
    VERBATIM)
endif()
