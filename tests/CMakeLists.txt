## @file CMakeLists.txt
# @brief Register offline and coefficient-backed tests, benchmarks and consumer checks.
# @author Watson

if(DTM2020_BUILD_BENCHMARKS)
  dtm2020_program(dtm2020_operational_perf_benchmark operational_perf_benchmark.cpp)
  target_compile_definitions(dtm2020_operational_perf_benchmark PRIVATE DTM2020_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  if(DTM2020_ENABLE_RESEARCH)
    dtm2020_program(dtm2020_research_perf_benchmark research_perf_benchmark.cpp)
    target_compile_definitions(dtm2020_research_perf_benchmark PRIVATE DTM2020_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  endif()
endif()

if(NOT DTM2020_BUILD_TESTS OR NOT BUILD_TESTING)
  return()
endif()
find_package(Threads REQUIRED)

## @brief Build an executable and register it with CTest.
# @param name Shared executable and test name.
# @param source Test source file relative to this directory.
function(dtm2020_test name source)
  dtm2020_program(${name} "${source}")
  target_compile_definitions(${name} PRIVATE DTM2020_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  add_test(NAME ${name} COMMAND ${name})
endfunction()

## @brief Register a test whose numerical comparison needs an external coefficient file.
# @param name Shared executable and test name.
# @param source C++ test entry point.
# @param variable CMake cache variable holding the explicit coefficient path.
# @param default_name Filename to look for in testdata when no path is supplied.
function(dtm2020_reference_test name source variable default_name)
  dtm2020_test(${name} "${source}")
  set(coeff "${${variable}}")
  if(DTM2020_REQUIRE_REFERENCE_DATA)
    if(NOT coeff)
      set(coeff "${PROJECT_SOURCE_DIR}/testdata/${default_name}")
    endif()
    if(NOT EXISTS "${coeff}" OR IS_DIRECTORY "${coeff}")
      message(FATAL_ERROR "Missing ${default_name}. Set ${variable} to a coefficient file.")
    endif()
  else()
    set_tests_properties(${name} PROPERTIES SKIP_RETURN_CODE 77)
  endif()
  target_compile_definitions(${name} PRIVATE ${variable}="${coeff}")
  set_tests_properties(${name} PROPERTIES LABELS reference)
endfunction()

dtm2020_test(dtm2020_sigma_smoke sigma_smoke_test.cpp)
dtm2020_test(dtm2020_operational_smoke operational_smoke_test.cpp)
dtm2020_reference_test(dtm2020_operational_golden operational_golden_test.cpp
  DTM2020_OPERATIONAL_COEFF_FILE DTM_2020_F107_Kp.dat)
dtm2020_test(dtm2020_operational_numerical_regression operational_numerical_regression_test.cpp)
if(DTM2020_ENABLE_RESEARCH)
  dtm2020_test(dtm2020_research_smoke research_smoke_test.cpp)
  dtm2020_reference_test(dtm2020_research_benchmark research_benchmark_test.cpp
    DTM2020_RESEARCH_COEFF_FILE DTM_2020_F30_ap60.dat)
endif()

dtm2020_test(dtm2020_thread_safety_smoke thread_safety_smoke_test.cpp)
target_link_libraries(dtm2020_thread_safety_smoke PRIVATE Threads::Threads)
dtm2020_test(dtm2020_modern_api modern_api_test.cpp)
target_link_libraries(dtm2020_modern_api PRIVATE Threads::Threads)
if(DTM2020_STRICT_FP)
  # The polar regression reads the floating-point exception flags.
  dtm2020_apply_strict_fp_flags(dtm2020_modern_api)
endif()

dtm2020_program(dtm2020_coefficient_contract coefficient_contract_test.cpp)
add_test(NAME operational_coefficient_contract COMMAND dtm2020_coefficient_contract operational)
set_tests_properties(operational_coefficient_contract PROPERTIES TIMEOUT 5)
if(DTM2020_ENABLE_RESEARCH)
  add_test(NAME research_coefficient_contract COMMAND dtm2020_coefficient_contract research)
  set_tests_properties(research_coefficient_contract PROPERTIES TIMEOUT 5)
endif()

if(DTM2020_BUILD_CLI)
  set(synthetic "${PROJECT_SOURCE_DIR}/testdata/operational_regression_coeff.dat")
  add_test(NAME dtm2020_sample COMMAND dtm2020_sample "${synthetic}")
  add_test(NAME dtm2020_cli_sample COMMAND dtm2020_cli "${synthetic}" 400 45 -75 12 100 120 115 3 2)
  set_tests_properties(dtm2020_cli_sample PROPERTIES PASS_REGULAR_EXPRESSION "density_g_cm3=[1-9]")
  add_test(NAME dtm2020_cli_si COMMAND dtm2020_cli --si "${synthetic}" 400 45 -75 12 100 120 115 3 2)
  set_tests_properties(dtm2020_cli_si PROPERTIES
    PASS_REGULAR_EXPRESSION "mass_density_kg_m3=[1-9]"
    FAIL_REGULAR_EXPRESSION "density_g_cm3|mean_mol_mass_g")
  add_test(NAME dtm2020_cli_nonfinite COMMAND dtm2020_cli --si "${synthetic}" nan 45 -75 12 100 120 115 3 2)
  set_tests_properties(dtm2020_cli_nonfinite PROPERTIES WILL_FAIL TRUE)
  add_test(NAME dtm2020_cli_bad_number COMMAND dtm2020_cli "${synthetic}" 400km 45 -75 12 100 120 115 3 2)
  add_test(NAME dtm2020_cli_missing_file COMMAND dtm2020_cli no-table.dat 400 45 -75 12 100 120 115 3 2)
  set_tests_properties(dtm2020_cli_bad_number dtm2020_cli_missing_file PROPERTIES WILL_FAIL TRUE)
endif()

if(PROJECT_IS_TOP_LEVEL AND DTM2020_INSTALL)
  get_property(multi GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
  add_test(NAME dtm2020_package_install_smoke COMMAND ${CMAKE_COMMAND}
    "-DSOURCE=${PROJECT_SOURCE_DIR}" "-DBINARY=${PROJECT_BINARY_DIR}"
    "-DMULTI=${multi}" "-DCONFIG=$<CONFIG>" "-DGENERATOR=${CMAKE_GENERATOR}"
    "-DPLATFORM=${CMAKE_GENERATOR_PLATFORM}" "-DTOOLSET=${CMAKE_GENERATOR_TOOLSET}"
    "-DCXX=${CMAKE_CXX_COMPILER}" "-DSANITIZER=${DTM2020_SANITIZER}"
    "-DCLI=${DTM2020_BUILD_CLI}" "-DBIN_DIR=${CMAKE_INSTALL_BINDIR}" "-DEXE_SUFFIX=${CMAKE_EXECUTABLE_SUFFIX}"
    "-DINCLUDE_DIR=${CMAKE_INSTALL_INCLUDEDIR}" "-DDATA_DIR=${CMAKE_INSTALL_DATADIR}"
    "-DPACKAGE_DIR=${dtm2020_package_dir}" "-DRESEARCH=${DTM2020_ENABLE_RESEARCH}"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/package_install_smoke.cmake")
endif()
