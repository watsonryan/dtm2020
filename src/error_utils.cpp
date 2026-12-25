/**
 * @file error_utils.cpp
 * @brief Stable error tokens and single-line diagnostics for the DTM2020 APIs.
 * @author Watson
 */

#include "dtm2020/error.hpp"

#include <sstream>
#include <utility>

namespace dtm2020 {

std::string_view ToString(ErrorCode code) {
  switch (code) {
  case ErrorCode::kNone:
    return "none";
  case ErrorCode::kFileOpenFailed:
    return "file_open_failed";
  case ErrorCode::kFileParseFailed:
    return "file_parse_failed";
  case ErrorCode::kInvalidInput:
    return "invalid_input";
  case ErrorCode::kNumericalFailure:
    return "numerical_failure";
  }
  return "unknown";
}

std::string FormatError(const Error& error) {
  std::ostringstream out;
  // Quote each field separately so paths with line breaks or embedded quotes
  // still produce one unambiguous diagnostic line.
  const auto field = [&](std::string_view name, std::string_view text) {
    out << ' ' << name << "=\"";
    for (char c : text) {
      switch (c) {
      case '\n':
        out << "\\n";
        break;
      case '\r':
        out << "\\r";
        break;
      case '"':
        out << "\\\"";
        break;
      case '\\':
        out << "\\\\";
        break;
      default:
        out << c;
      }
    }
    out << '"';
  };
  out << "code=" << ToString(error.code);
  field("message", error.message);
  if (!error.detail.empty())
    field("detail", error.detail);
  if (!error.location.empty())
    field("location", error.location);
  return out.str();
}

Error MakeError(ErrorCode code, std::string message, std::string detail, std::string location) {
  return Error{code, std::move(message), std::move(detail), std::move(location)};
}

} // namespace dtm2020
