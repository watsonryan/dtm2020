/**
 * @file coeff_path_config.hpp
 * @brief Resolve optional external coefficient files for reference tests.
 * @author Watson
 */
#pragma once

#include <filesystem>

/// @brief Shared helpers for fixture selection and numerical regression checks.
namespace dtm2020::testutil {

/// @brief Candidate coefficient paths, with empty paths marking absent settings.
struct CoeffPathConfig {
  std::filesystem::path runtime_override{}; ///< Explicit command-line argument.
  std::filesystem::path repo_default{};     ///< Optional file under testdata.
  std::filesystem::path ci_fallback{};      ///< Explicit path configured by CMake.
};

/// @brief Prefer a runtime argument, then a CMake path, then an existing local file.
/// @param config Paths for the model under test.
/// @return The selected path, even if explicitly set but missing, or an empty path to skip.
inline std::filesystem::path ResolveCoeffPath(const CoeffPathConfig& config) {
  if (!config.runtime_override.empty()) {
    return config.runtime_override;
  }
  // An explicitly requested file must reach the loader, even if it is missing.
  if (!config.ci_fallback.empty()) {
    return config.ci_fallback;
  }
  if (!config.repo_default.empty() && std::filesystem::exists(config.repo_default)) {
    return config.repo_default;
  }
  return {};
}

} // namespace dtm2020::testutil
