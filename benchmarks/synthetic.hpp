/**
 * @file synthetic.hpp
 * @brief Shared timing protocol for scalar evaluation with synthetic coefficients.
 * @author Watson
 */
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <vector>

#include "dtm2020/logging.hpp"

#include <string_view>

/// @brief Timing helpers for the legacy operational and research interfaces.
namespace dtm2020::bench {

/// @brief Read a benchmark count in the range 1 through 1,000,000.
/// @param name Name of the environment variable.
/// @param fallback Count to use when the setting is absent or invalid.
/// @return Parsed count or the supplied fallback.
inline int ReadPositiveIntEnv(const char* name, int fallback) {
  const char* raw = std::getenv(name);
  if (raw == nullptr || *raw == '\0') {
    return fallback;
  }
  char* end = nullptr;
  const long v = std::strtol(raw, &end, 10);
  if (end == raw || *end != '\0' || v <= 0 || v > 1000000) {
    return fallback;
  }
  return static_cast<int>(v);
}

/// @brief Warm up the model and report mean, median and 95th percentile time per call.
/// @tparam Model Legacy model with LoadFromFile and Evaluate methods.
/// @tparam Input Input record accepted by the model.
/// @param mode Label for the benchmark report.
/// @param table Path to the synthetic coefficients loaded before timing starts.
/// @param corpus Nonempty sequence of inputs to repeat in each timed iteration.
/// @return Zero on success or a failure status if loading or evaluation fails.
template <class Model, class Input>
int Run(std::string_view mode, const std::filesystem::path& table,
        const std::vector<Input>& corpus) {
  const auto log = dtm2020::MakeStderrLogSink();
  auto model = Model::LoadFromFile(table);
  if (!model) {
    dtm2020::LogError(log, "load failed", model.error());
    return EXIT_FAILURE;
  }

  const int kSamples = ReadPositiveIntEnv("DTM2020_PERF_SAMPLES", 15);
  const int kIterations = ReadPositiveIntEnv("DTM2020_PERF_ITERATIONS", 80);

  double sink = 0.0;
  for (int i = 0; i < 2; ++i) {
    for (const auto& in : corpus) {
      const auto out = model.value().Evaluate(in);
      if (!out) {
        dtm2020::LogError(log, "warmup evaluate failed", out.error());
        return EXIT_FAILURE;
      }
      sink += out.value().density_g_cm3;
    }
  }

  std::vector<double> ns_per_eval;
  ns_per_eval.reserve(static_cast<std::size_t>(kSamples));
  for (int s = 0; s < kSamples; ++s) {
    const auto t0 = std::chrono::steady_clock::now();
    for (int it = 0; it < kIterations; ++it) {
      for (const auto& in : corpus) {
        const auto out = model.value().Evaluate(in);
        if (!out) {
          dtm2020::LogError(log, "evaluate failed", out.error());
          return EXIT_FAILURE;
        }
        sink += out.value().temperature_k * 1e-6;
      }
    }
    const auto t1 = std::chrono::steady_clock::now();
    const auto elapsed_ns =
        static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    const double eval_count = static_cast<double>(kIterations) * static_cast<double>(corpus.size());
    ns_per_eval.push_back(elapsed_ns / eval_count);
  }

  std::sort(ns_per_eval.begin(), ns_per_eval.end());
  const double median = ns_per_eval[ns_per_eval.size() / 2];
  const std::size_t p95_idx =
      static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(ns_per_eval.size()))) - 1;
  const double p95 = ns_per_eval[std::min(p95_idx, ns_per_eval.size() - 1)];
  const double avg = std::accumulate(ns_per_eval.begin(), ns_per_eval.end(), 0.0) /
                     static_cast<double>(ns_per_eval.size());

  std::cout << std::fixed << std::setprecision(2) << mode << "_perf benchmark\n"
            << "samples=" << kSamples << " corpus_size=" << corpus.size()
            << " iterations=" << kIterations << "\n"
            << "ns_per_eval_avg=" << avg << "\n"
            << "ns_per_eval_median=" << median << "\n"
            << "ns_per_eval_p95=" << p95 << "\n"
            << "sink=" << sink << "\n";
  return EXIT_SUCCESS;
}

} // namespace dtm2020::bench
