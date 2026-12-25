## @file install.cmake
# @brief Install the library, enabled headers, package metadata, notices and optional CLI.
# @author Watson

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(dtm2020_package_dir "${CMAKE_INSTALL_LIBDIR}/cmake/dtm2020")
configure_package_config_file(cmake/dtm2020Config.cmake.in
  "${PROJECT_BINARY_DIR}/dtm2020Config.cmake" INSTALL_DESTINATION "${dtm2020_package_dir}")
write_basic_package_version_file("${PROJECT_BINARY_DIR}/dtm2020ConfigVersion.cmake"
  VERSION "${PROJECT_VERSION}" COMPATIBILITY SameMinorVersion)

install(TARGETS dtm2020 EXPORT dtm2020Targets
  ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
  FILE_SET HEADERS DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(EXPORT dtm2020Targets NAMESPACE dtm2020:: DESTINATION "${dtm2020_package_dir}")
install(FILES "${PROJECT_BINARY_DIR}/dtm2020Config.cmake"
              "${PROJECT_BINARY_DIR}/dtm2020ConfigVersion.cmake"
        DESTINATION "${dtm2020_package_dir}")
install(FILES LICENSE THIRD_PARTY_NOTICES.md DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/dtm2020")
if(DTM2020_BUILD_CLI)
  if(BUILD_SHARED_LIBS AND UNIX)
    # Keep the CLI usable when the install tree moves.
    file(RELATIVE_PATH lib_from_bin "${CMAKE_INSTALL_FULL_BINDIR}" "${CMAKE_INSTALL_FULL_LIBDIR}")
    if(APPLE)
      set(origin "@loader_path")
    else()
      set(origin "$ORIGIN")
    endif()
    set_property(TARGET dtm2020_cli APPEND PROPERTY INSTALL_RPATH "${origin}/${lib_from_bin}")
  endif()
  install(TARGETS dtm2020_cli RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endif()
