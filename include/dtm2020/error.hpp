/**
 * @file error.hpp
 * @brief Error codes, diagnostic text and partial batch results.
 * @author Watson
 */
#pragma once

#include <cstddef>
#include <string>
#include <string_view>

namespace dtm2020 {

/// @brief Categories returned by coefficient loading and model evaluation.
enum class ErrorCode {
  kNone,             ///< No error has been recorded.
  kFileOpenFailed,   ///< The coefficient file could not be opened.
  kFileParseFailed,  ///< A malformed or incompatible coefficient table was supplied.
  kInvalidInput,     ///< An input value, model handle or output buffer is invalid.
  kNumericalFailure, ///< The model produced an unusable intermediate value or result.
};

/// @brief Diagnostic information for a failed operation.
struct Error {
  ErrorCode code{ErrorCode::kNone}; ///< Category for programmatic handling.
  std::string message{};            ///< Human-readable explanation.
  std::string detail{};             ///< Optional context, such as the coefficient file path.
  std::string location{};           ///< Name of the reporting routine, when available.
};

/**
 * @brief Convert an error code to a stable lowercase token.
 * @param code Category to describe.
 * @return A view of static text, or `unknown` for an unrecognized value.
 */
[[nodiscard]] std::string_view ToString(ErrorCode code);

/**
 * @brief Format a diagnostic as a single line with escaped quotes and line breaks.
 * @param error Diagnostic to render. Empty detail and location fields are omitted.
 * @return An owned message suitable for an application log.
 */
[[nodiscard]] std::string FormatError(const Error& error);

/**
 * @brief Construct a diagnostic with optional context.
 * @param code Machine-readable category.
 * @param message Explanation of the failure.
 * @param detail Extra information such as a path or a failing hour.
 * @param location Name of the reporting routine.
 * @return An error owning the supplied strings.
 */
[[nodiscard]] Error MakeError(ErrorCode code, std::string message, std::string detail = {},
                              std::string location = {});

/**
 * @brief Failure position and cause for a batch evaluation.
 *
 * On failure, the first `index` samples are valid and the remaining output is unchanged.
 * A short destination buffer always gives index zero.
 */
struct BatchError {
  std::size_t index; ///< Zero-based index of the first unwritten sample.
  Error error;       ///< Cause of the failure.
};

} // namespace dtm2020
