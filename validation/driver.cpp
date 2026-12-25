/**
 * @file driver.cpp
 * @brief Cross-check the typed C++23 APIs and emit legacy units for comparison with Fortran.
 * @author Watson
 */
#include <dtm2020/dtm2020.hpp>
#include <dtm2020/dtm2020_operational.hpp>
#include <dtm2020/dtm2020_research.hpp>

#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

/// @brief Input decoding and consistency checks shared by the comparison modes.
namespace {

/**
 * @brief Read the operational solar flux and Kp inputs into both API representations.
 * @param[in,out] in Input record positioned after the day of year.
 * @param[in,out] q Legacy input with coordinates and time already set.
 * @return Typed query with the same coordinates, time and operational drivers.
 */
dtm2020::OperationalQuery read_drivers(std::istream& in, dtm2020::OperationalInputs& q) {
  in >> q.f107 >> q.f107m >> q.kp_delayed_3h >> q.kp_mean_24h;
  return {q.altitude_km, q.latitude_deg, q.longitude_deg, q.local_time_h, q.day_of_year,
          q.f107,        q.f107m,        q.kp_delayed_3h, q.kp_mean_24h};
}

/**
 * @brief Read the research flux pair and map the ten ap60 slots to named intervals.
 * @param[in,out] in Input record positioned after the day of year.
 * @param[in,out] q Legacy input with coordinates and time already set.
 * @return Typed query with the same coordinates, time and research drivers.
 */
dtm2020::ResearchQuery read_drivers(std::istream& in, dtm2020::ResearchInputs& q) {
  in >> q.f30 >> q.f30m;
  auto& a = q.ap60;
  for (auto& ap : a)
    in >> ap;
  return {q.altitude_km,
          q.latitude_deg,
          q.longitude_deg,
          q.local_time_h,
          q.day_of_year,
          q.f30,
          q.f30m,
          {.four_hours_ago = a[0],
           .current = a[1],
           .one_hour_ago = a[2],
           .two_hours_ago = a[3],
           .three_hours_ago = a[4],
           .average_24h = a[5],
           .average_5_to_7h = a[6],
           .average_9_to_11h = a[7],
           .average_14_to_16h = a[8],
           .average_19_to_21h = a[9]}};
}

/**
 * @brief Compare history packing against the independently computed Python values.
 * @param[in,out] in Record containing 24 hourly ap60 samples, most recent first.
 * @param[in,out] q Reference slots, replaced with the verified C++ packing on success.
 * @param[in,out] query Typed query that receives the C++ history on success.
 * @return True if the individual samples match exactly and the means agree within roundoff.
 */
bool check_hourly(std::istream& in, dtm2020::ResearchInputs& q, dtm2020::ResearchQuery& query) {
  std::array<double, 24> hourly{};
  for (auto& ap : hourly)
    if (!(in >> ap))
      return false;
  const auto history = dtm2020::Ap60History::from_hourly(hourly);
  if (!history)
    return false;
  const auto packed = history->as_array();
  for (std::size_t i = 0; i < packed.size(); ++i) {
    // Python's statistics.mean rounds once. Allow rounding in the C++ sum of up to 24 values.
    const double tolerance =
        i < 5 ? 0.0 : 24.0 * std::numeric_limits<double>::epsilon() * q.ap60[i];
    if (!(std::abs(packed[i] - q.ap60[i]) <= tolerance))
      return false;
  }
  // Exact C++ interface comparisons require identical inputs. Fortran retains the Python means.
  q.ap60 = packed;
  query.ap60 = *history;
  return true;
}

/**
 * @brief Collect the common model outputs in the order written by the Fortran driver.
 * @param o Legacy output for one evaluation.
 * @return Two temperatures, total density, mean molecular mass and six partial densities.
 */
auto fields(const dtm2020::Outputs& o) {
  return std::array{o.temperature_k, o.exospheric_temp_k, o.density_g_cm3, o.mean_mol_mass_g,
                    o.d_h_g_cm3,     o.d_he_g_cm3,        o.d_o_g_cm3,     o.d_n2_g_cm3,
                    o.d_o2_g_cm3,    o.d_n_g_cm3};
}

/**
 * @brief Compare scalar, batch and profile results with the legacy API for each input row.
 * @details Reads whitespace-separated rows from standard input and writes matching results
 * to standard output. Operational rows include the raw uncertainty estimate in percent.
 * @tparam Input Legacy input type for the selected mode.
 * @tparam Query Typed query for the same mode.
 * @param legacy Result of loading the legacy model.
 * @param model Result of loading the typed model with the same coefficients and options.
 * @return Zero on success or a nonzero status for invalid input, model errors or mismatches.
 */
template <class Input, class Query> int evaluate(const auto& legacy, const auto& model) {
  if (!legacy || !model) {
    std::cerr << dtm2020::FormatError(legacy ? model.error() : legacy.error()) << '\n';
    return 2;
  }
  std::vector<Input> inputs;
  std::vector<Query> queries;
  std::string line;
  while (std::getline(std::cin, line)) {
    auto& q = inputs.emplace_back();
    std::istringstream stream(line);
    stream >> q.altitude_km >> q.latitude_deg >> q.longitude_deg >> q.local_time_h >> q.day_of_year;
    queries.push_back(read_drivers(stream, q));
    if constexpr (std::is_same_v<Input, dtm2020::ResearchInputs>) {
      if (stream && !stream.eof() && !(stream >> std::ws).eof() &&
          !check_hourly(stream, q, queries.back())) {
        std::cerr << "Hourly history mismatch at case " << inputs.size() - 1 << '\n';
        return 3;
      }
    }
    if (!stream || !(stream >> std::ws).eof()) {
      std::cerr << "Invalid input at case " << inputs.size() - 1 << '\n';
      return 3;
    }
  }
  std::vector<dtm2020::Sample> batch(queries.size());
  if (auto status = model->evaluate_batch(queries, batch); !status) {
    std::cerr << "Batch case " << status.error().index << " "
              << dtm2020::FormatError(status.error().error) << '\n';
    return 4;
  }
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    const auto result = legacy.value().Evaluate(inputs[i]);
    const auto scalar = model->evaluate(queries[i]);
    // Always prepare above the MCM transition, then sample at the actual altitude.
    auto anchor = queries[i];
    anchor.altitude_km = 400.0;
    const auto profile = model->prepare_profile(anchor);
    if (!result || !scalar || !profile) {
      std::cerr << "Evaluation failed at case " << i << '\n';
      return 5;
    }
    const auto sample = profile->evaluate(inputs[i].altitude_km);
    const auto expected = fields(result.value());
    if (!sample || fields(sample->legacy()) != expected || fields(batch[i].legacy()) != expected ||
        fields(scalar->legacy()) != expected) {
      std::cerr << "C++ interfaces disagree at case " << i << '\n';
      return 6;
    }
    for (double value : expected)
      std::cout << value << ' ';
    if constexpr (std::is_same_v<Input, dtm2020::OperationalInputs>) {
      const double sigma = legacy.value().DensityUncertaintyPercent(inputs[i]);
      const auto checked = model->density_uncertainty_percent(queries[i]);
      if (checked ? *checked != sigma || sigma < 0 : sigma >= 0) {
        std::cerr << "C++ uncertainty interfaces disagree at case " << i << '\n';
        return 7;
      }
      std::cout << sigma;
    }
    std::cout << '\n';
  }
  return std::cin.eof() && std::cout ? 0 : 8;
}

} // namespace

/**
 * @brief Select the model variant and compare the two C++ interfaces.
 * @param argc Argument count, including the program name.
 * @param argv Program name, mode (`mcm`, `plain` or `research`) and coefficient file path.
 * @return One for invalid arguments or the evaluation status for the selected mode.
 */
int main(int argc, char** argv) {
  if (argc != 3)
    return 1;
  const std::string_view mode = argv[1];
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
  if (mode == "research") {
    return evaluate<dtm2020::ResearchInputs, dtm2020::ResearchQuery>(
        dtm2020::Dtm2020Research::LoadFromFile(argv[2]), dtm2020::ResearchModel::load(argv[2]));
  }
  if (mode == "mcm" || mode == "plain") {
    return evaluate<dtm2020::OperationalInputs, dtm2020::OperationalQuery>(
        dtm2020::Dtm2020Operational::LoadFromFile(argv[2],
                                                  {.emulate_mcm_transition = mode == "mcm"}),
        dtm2020::OperationalModel::load(argv[2], {.emulate_mcm_transition = mode == "mcm"}));
  }
  return 1;
}
