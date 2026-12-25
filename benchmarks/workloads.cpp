/**
 * @file workloads.cpp
 * @brief Compare scalar, batch and prepared profile timings over identical altitude sweeps.
 * @author Watson
 */
#include <dtm2020/dtm2020.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <vector>

/// @brief Measure scalar, batch and profile costs over the same altitude sweep.
namespace {
/// @brief Number of altitudes in each sweep, starting at 121 km with a 3 km step.
constexpr std::size_t heights = 256;
/// @brief Number of full sweeps per timed interval.
constexpr int repeats = 120;
/// @brief Number of intervals used to estimate the median.
constexpr int samples = 11;

/// @brief Print a model diagnostic and terminate the benchmark.
/// @param error Failure returned by loading, preparation or evaluation.
[[noreturn]] void Fail(const dtm2020::Error& error) {
  std::cerr << dtm2020::FormatError(error) << '\n';
  std::exit(EXIT_FAILURE);
}

/// @brief Time repeated sweeps and reject any change in the density sum.
/// @tparam Work Callable that performs one sweep and returns its density sum.
/// @param mode Interface name shown next to the median nanoseconds per altitude.
/// @param work Sweep to run once for the reference and then in each timed interval.
/// @return Reference sum of mass densities in kg/m³.
template <class Work> double Measure(std::string_view mode, Work work) {
  const double reference = work();
  std::array<double, samples> times{};
  for (auto& ns : times) {
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < repeats; ++i) {
      if (work() != reference) {
        std::cerr << "Non-repeatable result\n";
        std::exit(EXIT_FAILURE);
      }
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    ns = std::chrono::duration<double, std::nano>(elapsed).count() / (repeats * heights);
  }
  std::sort(times.begin(), times.end());
  std::cout << mode << " median_ns_per_sample=" << std::fixed << std::setprecision(2)
            << times[times.size() / 2] << " density_sum=" << std::scientific
            << std::setprecision(12) << reference << '\n';
  return reference;
}

/// @brief Compare three evaluation paths, preparing one profile per sweep.
/// @tparam Model Operational or research model.
/// @tparam Query Query type paired with the model.
/// @param path Path to the coefficient table for the selected model.
/// @param q Base query whose time, location and weather stay fixed across the sweep.
/// @return Zero when all three density sums agree exactly or a failure status otherwise.
template <class Model, class Query> int Run(const char* path, Query q) {
  auto model = Model::load(path);
  if (!model)
    Fail(model.error());
  std::vector<Query> queries(heights, q);
  for (std::size_t i = 0; i < heights; ++i)
    queries[i].altitude_km = 121.0 + 3.0 * i;
  std::vector<dtm2020::Sample> output(heights);
  const auto scalar = Measure("scalar", [&] {
    double sum = 0;
    for (const auto& query : queries) {
      const auto sample = model->evaluate(query);
      if (!sample)
        Fail(sample.error());
      sum += sample->mass_density_kg_m3();
    }
    return sum;
  });
  const auto batch = Measure("batch", [&] {
    auto result = model->evaluate_batch(queries, output);
    if (!result)
      Fail(result.error().error);
    double sum = 0;
    for (const auto& sample : output)
      sum += sample.mass_density_kg_m3();
    return sum;
  });
  const auto profile = Measure("profile", [&] {
    const auto prepared = model->prepare_profile(q);
    if (!prepared)
      Fail(prepared.error());
    double sum = 0;
    for (const auto& query : queries) {
      const auto sample = prepared->evaluate(query.altitude_km);
      if (!sample)
        Fail(sample.error());
      sum += sample->mass_density_kg_m3();
    }
    return sum;
  });
  if (scalar != batch || scalar != profile) {
    std::cerr << "Interfaces produced different density sums\n";
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
} // namespace

/// @brief Select the atmosphere model and run the altitude benchmark.
/// @param argc Argument count including the program name.
/// @param argv Program name followed by the model name and coefficient path.
/// @return Zero on success or a failure status for invalid arguments or inconsistent results.
int main(int argc, char** argv) {
  if (argc == 3 && std::string_view(argv[1]) == "operational")
    return Run<dtm2020::OperationalModel>(
        argv[2], dtm2020::OperationalQuery{400, 45, -75, 12, 100, 120, 115, 3, 2});
#ifdef DTM2020_ENABLE_RESEARCH
  if (argc == 3 && std::string_view(argv[1]) == "research")
    return Run<dtm2020::ResearchModel>(
        argv[2], dtm2020::ResearchQuery{
                     400, 45, -75, 12, 100, 120, 115, {15, 18, 12, 9, 15, 10, 9, 8, 7, 6}});
#endif
  std::cerr << "Usage: dtm2020_workloads operational"
#ifdef DTM2020_ENABLE_RESEARCH
            << "|research"
#endif
            << " COEFFICIENT_FILE\n";
  return EXIT_FAILURE;
}
