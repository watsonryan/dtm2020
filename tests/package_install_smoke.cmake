## @file package_install_smoke.cmake
# @brief Relocate the installation and exercise installed and embedded consumers.
# @author Watson

cmake_minimum_required(VERSION 3.25)

## @brief Run the command and arguments supplied in ARGV, failing on a nonzero exit code.
function(run)
  execute_process(COMMAND ${ARGV} COMMAND_ERROR_IS_FATAL ANY)
endfunction()

# Use an empty prefix on every run so a previous configuration cannot mask
# a missing export, header or notice. Keep all writes inside this build tree.
foreach(dir IN ITEMS "${BIN_DIR}" "${INCLUDE_DIR}" "${DATA_DIR}" "${PACKAGE_DIR}")
  if(IS_ABSOLUTE "${dir}")
    message(FATAL_ERROR "Relocation testing requires relative GNUInstallDirs paths")
  endif()
endforeach()
string(RANDOM LENGTH 8 id)
set(work "${BINARY}/package-${id}")
set(prefix "${work}/relocated")
file(COPY "${SOURCE}/tests/package_consumer/" DESTINATION "${work}/project")
file(COPY "${SOURCE}/testdata/operational_regression_coeff.dat" DESTINATION "${work}")
# Match the build ABI even when CXXFLAGS was set only during configuration.
# A preload script keeps flags and multi-architecture lists intact across
# CMake command lines. Consumers still get their C++ standard from the target.
file(WRITE "${work}/toolchain-options.cmake" [[
  set(options CMAKE_CXX_FLAGS CMAKE_EXE_LINKER_FLAGS CMAKE_OSX_ARCHITECTURES
              CMAKE_OSX_DEPLOYMENT_TARGET CMAKE_OSX_SYSROOT)
  load_cache("${CMAKE_CURRENT_LIST_DIR}/.." READ_WITH_PREFIX parent_ ${options})
  foreach(option IN LISTS options)
    if(DEFINED parent_${option})
      set(${option} "${parent_${option}}" CACHE STRING "DTM2020 test toolchain option")
    endif()
  endforeach()
]])
set(extra -C "${work}/toolchain-options.cmake")
if(PLATFORM)
  list(APPEND extra -A "${PLATFORM}")
endif()
if(TOOLSET)
  list(APPEND extra -T "${TOOLSET}")
endif()
if(NOT MULTI)
  list(APPEND extra "-DCMAKE_BUILD_TYPE=${CONFIG}")
endif()
if(CONFIG)
  set(config_args --config "${CONFIG}")
  set(ctest_args -C "${CONFIG}")
endif()
run("${CMAKE_COMMAND}" --install "${BINARY}" ${config_args} --prefix "${work}/original")
file(RENAME "${work}/original" "${prefix}")
foreach(name IN ITEMS dtm2020Config.cmake dtm2020ConfigVersion.cmake dtm2020Targets.cmake)
  if(NOT EXISTS "${prefix}/${PACKAGE_DIR}/${name}")
    message(FATAL_ERROR "Missing installed CMake file ${name}")
  endif()
endforeach()
foreach(notice IN ITEMS LICENSE THIRD_PARTY_NOTICES.md)
  if(NOT EXISTS "${prefix}/${DATA_DIR}/licenses/dtm2020/${notice}")
    message(FATAL_ERROR "Missing installed notice ${notice}")
  endif()
endforeach()
if(NOT RESEARCH AND EXISTS "${prefix}/${INCLUDE_DIR}/dtm2020/dtm2020_research.hpp")
  message(FATAL_ERROR "An operational-only install exposed the research header")
endif()

if(CLI)
  run("${prefix}/${BIN_DIR}/dtm2020_cli${EXE_SUFFIX}"
      "${work}/operational_regression_coeff.dat" 400 45 -75 12 100 120 115 3 2)
endif()

foreach(mode IN ITEMS installed embedded)
  if(mode STREQUAL "installed")
    set(options "-Ddtm2020_DIR=${prefix}/${PACKAGE_DIR}")
  else()
    set(options "-DDTM2020_SOURCE=${SOURCE}" "-DDTM2020_SANITIZER=${SANITIZER}")
  endif()
  run("${CMAKE_COMMAND}" -S "${work}/project" -B "${work}/${mode}" -G "${GENERATOR}"
      "-DCMAKE_CXX_COMPILER=${CXX}"
      "-DDTM2020_ENABLE_RESEARCH=${RESEARCH}"
      "-DSYNTHETIC=${work}/operational_regression_coeff.dat" ${extra} ${options})
  run("${CMAKE_COMMAND}" --build "${work}/${mode}" ${config_args} --parallel 3)
  run("${CMAKE_CTEST_COMMAND}" --test-dir "${work}/${mode}" ${ctest_args}
      --output-on-failure --no-tests=error)
endforeach()
