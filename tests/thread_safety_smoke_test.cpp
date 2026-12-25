/**
 * @file thread_safety_smoke_test.cpp
 * @brief Compare serial and concurrent reads from one legacy operational model.
 * @author Watson
 */
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <thread>
#include <vector>

#include "dtm2020/dtm2020_operational.hpp"

/// @brief Compare concurrent operational evaluations with a serial baseline.
namespace {

/// @brief Compare results using a relative tolerance with an absolute floor.
/// @param a Concurrent result.
/// @param b Serial baseline.
/// @return True within a relative difference of 1e-12 or an absolute difference of 1e-20.
bool NearlyEqual(double a, double b) {
  const double diff = std::abs(a - b);
  const double scale = std::max(std::abs(a), std::abs(b));
  return diff <= std::max(1e-20, 1e-12 * scale);
}

} // namespace

/// @brief Distribute 1,024 queries across workers and compare both temperatures and density.
/// @return Zero if all evaluations succeed and agree with the serial baseline.
int main() {
  const auto coeff_file =
      std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/operational_regression_coeff.dat";

  auto model = dtm2020::Dtm2020Operational::LoadFromFile(coeff_file);
  if (!model) {
    return EXIT_FAILURE;
  }

  std::vector<dtm2020::OperationalInputs> inputs;
  inputs.reserve(1024);
  for (int i = 0; i < 1024; ++i) {
    const double x = static_cast<double>(i);
    inputs.push_back(dtm2020::OperationalInputs{
        .altitude_km = 125.0 + std::fmod(0.73 * x, 875.0),
        .latitude_deg = -90.0 + std::fmod(1.37 * x, 180.0),
        .longitude_deg = -180.0 + std::fmod(2.11 * x, 360.0),
        .local_time_h = std::fmod(0.19 * x, 24.0),
        .day_of_year = 1.0 + std::fmod(3.0 * x, 365.0),
        .f107 = 70.0 + std::fmod(0.51 * x, 230.0),
        .f107m = 70.0 + std::fmod(0.47 * x, 230.0),
        .kp_delayed_3h = std::fmod(0.03 * x, 9.0),
        .kp_mean_24h = std::fmod(0.025 * x, 9.0),
    });
  }

  std::vector<dtm2020::Outputs> baseline(inputs.size());
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    auto out = model.value().Evaluate(inputs[i]);
    if (!out) {
      return EXIT_FAILURE;
    }
    baseline[i] = out.value();
  }

  std::atomic<bool> ok{true};
  const unsigned hw = std::clamp(std::thread::hardware_concurrency(), 2U, 16U);
  std::vector<std::thread> workers;
  workers.reserve(hw);
  for (unsigned tid = 0; tid < hw; ++tid) {
    workers.emplace_back([&, tid]() {
      for (std::size_t i = tid; i < inputs.size(); i += hw) {
        auto out = model.value().Evaluate(inputs[i]);
        if (!out) {
          ok.store(false, std::memory_order_relaxed);
          return;
        }
        if (!NearlyEqual(out.value().temperature_k, baseline[i].temperature_k) ||
            !NearlyEqual(out.value().density_g_cm3, baseline[i].density_g_cm3) ||
            !NearlyEqual(out.value().exospheric_temp_k, baseline[i].exospheric_temp_k)) {
          ok.store(false, std::memory_order_relaxed);
          return;
        }
      }
    });
  }

  for (auto& t : workers) {
    t.join();
  }

  return ok.load(std::memory_order_relaxed) ? EXIT_SUCCESS : EXIT_FAILURE;
}
