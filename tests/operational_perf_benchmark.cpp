/**
 * @file operational_perf_benchmark.cpp
 * @brief Measure legacy operational throughput with a deterministic input sequence.
 * @author Watson
 */
#include "../benchmarks/synthetic.hpp"
#include "dtm2020/dtm2020_operational.hpp"

/// @brief Generate the deterministic F10.7 and Kp query set.
namespace {
/// @brief Vary position, local time, day and F10.7 and Kp across the benchmark.
/// @return A reproducible sequence of 4,096 operational queries.
std::vector<dtm2020::OperationalInputs> MakeCorpus() {
  std::vector<dtm2020::OperationalInputs> corpus;
  corpus.reserve(4096);
  for (int i = 0; i < 4096; ++i) {
    const double x = static_cast<double>(i);
    dtm2020::OperationalInputs in{};
    in.altitude_km = 125.0 + std::fmod(0.73 * x, 875.0);
    in.latitude_deg = -90.0 + std::fmod(1.37 * x, 180.0);
    in.longitude_deg = -180.0 + std::fmod(2.11 * x, 360.0);
    in.local_time_h = std::fmod(0.19 * x, 24.0);
    in.day_of_year = 1.0 + std::fmod(3.0 * x, 365.0);
    in.f107 = 70.0 + std::fmod(0.51 * x, 230.0);
    in.f107m = 70.0 + std::fmod(0.47 * x, 230.0);
    in.kp_delayed_3h = std::fmod(0.03 * x, 9.0);
    in.kp_mean_24h = std::fmod(0.025 * x, 9.0);
    corpus.push_back(in);
  }
  return corpus;
}
} // namespace

/// @brief Time scalar evaluation with the synthetic operational coefficient table.
/// @return Zero on success or a failure status if the workload cannot be evaluated.
int main() {
  const auto table =
      std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/operational_regression_coeff.dat";
  return dtm2020::bench::Run<dtm2020::Dtm2020Operational>("operational", table, MakeCorpus());
}
