## @file warnings.cmake
# @brief Configure compiler diagnostics for DTM2020 targets.
# @author Watson

## @brief Enable compiler-specific warnings without propagating them to consumers.
# @param target_name Library or executable to compile with the warning policy.
function(dtm2020_apply_common_warnings target_name)
  if(MSVC)
    target_compile_options(${target_name} PRIVATE /W4 /permissive- /utf-8)
  else()
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()
