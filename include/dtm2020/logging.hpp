/**
 * @file logging.hpp
 * @brief Optional application logging callbacks and formatting for DTM2020 errors.
 * @author Watson
 */
#pragma once

#include <functional>
#include <iostream>
#include <string>
#include <string_view>

#include "dtm2020/dtm2020_operational.hpp"

namespace dtm2020 {

/** @brief Log severity levels. */
enum class LogLevel {
  kDebug, ///< Diagnostic details for developers.
  kInfo,  ///< Routine progress or results.
  kWarn,  ///< A condition that permits execution to continue.
  kError, ///< An operation failed.
};

/**
 * @brief Convert a severity level to a lowercase token.
 * @param level Severity to describe.
 * @return A static view of the token, or `unknown` for an unrecognized level.
 */
[[nodiscard]] inline std::string_view ToString(LogLevel level) {
  switch (level) {
    case LogLevel::kDebug:
      return "debug";
    case LogLevel::kInfo:
      return "info";
    case LogLevel::kWarn:
      return "warn";
    case LogLevel::kError:
      return "error";
  }
  return "unknown";
}

/// @brief Synchronous receiver of a severity and a message view valid for the call.
using LogSink = std::function<void(LogLevel, std::string_view)>;

/**
 * @brief Create an application logger that writes to standard error.
 * @return A callback that prefixes each message with its severity.
 */
[[nodiscard]] inline LogSink MakeStderrLogSink() {
  return [](LogLevel level, std::string_view message) {
    std::cerr << "[" << ToString(level) << "] " << message << "\n";
  };
}

/**
 * @brief Send a diagnostic to the configured callback.
 * @param sink Receiver, or an empty callback to suppress the message.
 * @param level Diagnostic severity.
 * @param message Message text borrowed for the duration of the call.
 */
inline void Log(LogSink sink, LogLevel level, std::string_view message) {
  if (sink) {
    sink(level, message);
  }
}

/**
 * @brief Send an error with application context at LogLevel::kError.
 * @param sink Receiver, or an empty callback to suppress the error.
 * @param context Description of the operation that failed.
 * @param error Diagnostic formatted by FormatError().
 */
inline void LogError(LogSink sink, std::string_view context, const Error& error) {
  if (!sink) {
    return;
  }
  std::string line;
  line.reserve(context.size() + 2 + error.message.size() + error.detail.size() + error.location.size() + 64);
  line.append(context.data(), context.size());
  line.append(": ");
  line.append(FormatError(error));
  sink(LogLevel::kError, line);
}

}  // namespace dtm2020
