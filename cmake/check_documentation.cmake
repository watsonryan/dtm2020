## @file check_documentation.cmake
# @brief Verify file headers and build the strict Doxygen reference.
# @author Watson

cmake_minimum_required(VERSION 3.25)
get_filename_component(root "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

# Doxygen checks declarations but does not require a file brief or author.
set(files CMakeLists.txt Doxyfile .clang-format .gitignore)
foreach(dir IN ITEMS include src tests benchmarks examples validation tools cmake docs .github/workflows)
  file(GLOB_RECURSE sources RELATIVE "${root}"
    "${root}/${dir}/*.cpp" "${root}/${dir}/*.hpp" "${root}/${dir}/*.F90"
    "${root}/${dir}/*.py" "${root}/${dir}/*.sh" "${root}/${dir}/*.dox"
    "${root}/${dir}/*.cmake" "${root}/${dir}/*.cmake.in" "${root}/${dir}/CMakeLists.txt"
    "${root}/${dir}/*.yml")
  list(APPEND files ${sources})
endforeach()
foreach(path IN LISTS files)
  get_filename_component(name "${path}" NAME)
  file(READ "${root}/${path}" header LIMIT 1024)
  string(REGEX MATCH "@file[ \t]+([^ \r\n\t]+)" tag "${header}")
  if(NOT CMAKE_MATCH_1 STREQUAL name OR NOT header MATCHES "@brief[ \t]+[^ \t\r\n]"
      OR NOT header MATCHES "@author[ \t]+[^ \t\r\n]")
    message(FATAL_ERROR "${path} needs @file ${name}, @brief and @author in its header")
  endif()
endforeach()

find_program(doxygen NAMES doxygen REQUIRED)
if(NOT DEFINED DTM2020_DOCS_OUTPUT)
  set(DTM2020_DOCS_OUTPUT "${root}/build/doxygen")
endif()
file(MAKE_DIRECTORY "${DTM2020_DOCS_OUTPUT}")
file(WRITE "${DTM2020_DOCS_OUTPUT}/reference.doxy"
  "@INCLUDE = Doxyfile\nOUTPUT_DIRECTORY = \"${DTM2020_DOCS_OUTPUT}\"\n")
execute_process(COMMAND "${doxygen}" "${DTM2020_DOCS_OUTPUT}/reference.doxy"
  WORKING_DIRECTORY "${root}" COMMAND_ERROR_IS_FATAL ANY)
message(STATUS "DTM2020 reference at ${DTM2020_DOCS_OUTPUT}/html/index.html")
