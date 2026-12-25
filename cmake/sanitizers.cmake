## @file sanitizers.cmake
# @brief Apply numerical, profiling and sanitizer settings to individual targets.
# @author Watson

if(NOT DTM2020_SANITIZER MATCHES "^(|address|undefined|thread)$")
  message(FATAL_ERROR "Unknown DTM2020_SANITIZER '${DTM2020_SANITIZER}'")
endif()
if(MSVC AND DTM2020_SANITIZER AND NOT DTM2020_SANITIZER STREQUAL "address")
  message(FATAL_ERROR "Only address sanitizer is supported with MSVC")
endif()

## @brief Preserve finite checks and reference arithmetic in a numerical target.
# @param target_name Target that compiles the model kernels.
function(dtm2020_apply_strict_fp_flags target_name)
  # Respect floating-point exceptions. Otherwise Clang can combine two
  # research divisions into a four-lane x86 instruction with 0/0 in unused
  # lanes, raising FE_INVALID for valid inputs.
  if(MSVC)
    target_compile_options(${target_name} PRIVATE /fp:strict)
  else()
    # Parent projects may enable finite-only assumptions, which break NaN validation.
    target_compile_options(${target_name} PRIVATE -fno-fast-math -ffp-contract=off -ftrapping-math)
  endif()
endfunction()

## @brief Apply optional profiling and sanitizer instrumentation.
# @param target_name Target whose final executable must link any sanitizer runtime.
function(dtm2020_apply_runtime_flags target_name)
  if(DTM2020_ENABLE_PROFILE)
    if(MSVC)
      target_compile_options(${target_name} PRIVATE /O2 /Zi)
    else()
      target_compile_options(${target_name} PRIVATE -O3 -g -fno-omit-frame-pointer)
    endif()
  endif()
  if(DTM2020_SANITIZER)
    # The final executable must link the runtime even if it only consumes a
    # prebuilt, instrumented static library.
    if(MSVC)
      target_compile_options(${target_name} PUBLIC /fsanitize=address PRIVATE /Zi)
      target_link_options(${target_name} PUBLIC /INCREMENTAL:NO)
    else()
      target_compile_options(${target_name} PRIVATE
        "-fsanitize=${DTM2020_SANITIZER}" -fno-omit-frame-pointer -g)
      target_link_options(${target_name} PUBLIC "-fsanitize=${DTM2020_SANITIZER}")
      if(DTM2020_SANITIZER STREQUAL "undefined")
        target_compile_options(${target_name} PRIVATE -fno-sanitize-recover=undefined)
      endif()
    endif()
  endif()
endfunction()
