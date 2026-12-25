/**
 * @file research_perf_benchmark.cpp
 * @brief Measure legacy research throughput with a deterministic input sequence.
 * @author Watson
 */
#include "../benchmarks/synthetic.hpp"
#include "dtm2020/dtm2020_research.hpp"

/// @brief Generate the deterministic F30 and ap60 query set.
namespace {
/// @brief Vary position, local time, day and F30 and ten ap60 inputs across the benchmark.
/// @return A reproducible sequence of 4,096 research queries.
std::vector<dtm2020::ResearchInputs> MakeCorpus() {
  std::vector<dtm2020::ResearchInputs> corpus;
  corpus.reserve(4096);
  for (int i = 0; i < 4096; ++i) {
    const double x = static_cast<double>(i);
    dtm2020::ResearchInputs in{};
    in.altitude_km = 125.0 + std::fmod(0.73 * x, 875.0);
    in.latitude_deg = -90.0 + std::fmod(1.37 * x, 180.0);
    in.longitude_deg = -180.0 + std::fmod(2.11 * x, 360.0);
    in.local_time_h = std::fmod(0.19 * x, 24.0);
    in.day_of_year = 1.0 + std::fmod(3.0 * x, 365.0);
    in.f30 = 70.0 + std::fmod(0.51 * x, 230.0);
    in.f30m = 70.0 + std::fmod(0.47 * x, 230.0);
    for (int k = 0; k < 10; ++k) {
      in.ap60[static_cast<std::size_t>(k)] =
          std::fmod(5.0 + 0.11 * x + 0.37 * static_cast<double>(k), 70.0);
    }
    corpus.push_back(in);
  }
  return corpus;
}
} // namespace

/// @brief Time scalar evaluation with the synthetic research coefficient table.
/// @return Zero on success or a failure status if the workload cannot be evaluated.
int main() {
  const auto table =
      std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/research_synthetic_coeff.dat";
  return dtm2020::bench::Run<dtm2020::Dtm2020Research>("research", table, MakeCorpus());
}
