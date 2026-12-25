/**
 * @file research_benchmark_test.cpp
 * @brief Check the research model against published benchmarks and dtm5 edge cases.
 * @author Watson
 */
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>

#include "coeff_path_config.hpp"
#include "dtm2020/dtm2020_research.hpp"
#include "dtm2020/logging.hpp"

/// @brief Check research results against published and targeted reference cases.
namespace {

/// @brief Check one result and print the query context on mismatch.
/// @param query Research input providing altitude and F30 for diagnostics.
/// @param field Output name shown on failure.
/// @param actual Value returned by the research model.
/// @param expected Reference value in the same units.
/// @param tolerance Maximum permitted absolute difference.
/// @return True for a finite result within tolerance.
bool CheckField(const dtm2020::ResearchInputs& query, const char* field, double actual,
                double expected, double tolerance) {
  if (std::isfinite(actual) && std::abs(actual - expected) <= tolerance)
    return true;
  std::cerr << std::setprecision(17) << "Research sample at " << query.altitude_km << " km, lat "
            << query.latitude_deg << ", F30 " << query.f30 << ", " << field << " expected "
            << expected << ", got " << actual << ", absolute tolerance " << tolerance << '\n';
  return false;
}

} // namespace

/// @brief Compare four near-noon cases and two density checks for activity and latitude.
/// @param argc Argument count including the program name.
/// @param argv Program name followed by an optional research coefficient path.
/// @return Zero on success, 77 when coefficients are absent or a failure status on error.
int main(int argc, char** argv) {
  const auto log = dtm2020::MakeStderrLogSink();
  if (argc > 2 || (argc == 2 && argv[1][0] == '\0')) {
    dtm2020::Log(log, dtm2020::LogLevel::kError, "expected at most one nonempty coefficient path");
    return EXIT_FAILURE;
  }
  const dtm2020::testutil::CoeffPathConfig cfg{
      .runtime_override = (argc >= 2) ? std::filesystem::path(argv[1]) : std::filesystem::path{},
      .repo_default = std::filesystem::path(DTM2020_SOURCE_DIR) / "testdata/DTM_2020_F30_ap60.dat",
      .ci_fallback = std::string(DTM2020_RESEARCH_COEFF_FILE).empty()
                         ? std::filesystem::path{}
                         : std::filesystem::path(DTM2020_RESEARCH_COEFF_FILE),
  };
  const auto coeff_file = dtm2020::testutil::ResolveCoeffPath(cfg);
  if (coeff_file.empty()) {
    dtm2020::Log(log, dtm2020::LogLevel::kInfo,
                 "skipped because no external coefficient file was supplied");
    return 77;
  }

  auto model = dtm2020::Dtm2020Research::LoadFromFile(coeff_file);
  if (!model) {
    dtm2020::LogError(log, "load failed", model.error());
    return EXIT_FAILURE;
  }

  dtm2020::ResearchInputs in{};
  in.latitude_deg = 0.0;
  in.longitude_deg = 0.0;
  // The original driver uses the literal 3.1415 radians, slightly before noon.
  in.local_time_h = 3.1415 * 12.0 / std::numbers::pi;
  in.day_of_year = 180.0;
  in.ap60.fill(15.0);

  /// @brief Inputs and rounded outputs from Mod_DTM2020F30Hp60_Benchmark.f90.
  struct Case {
    double alt_km; ///< Geometric altitude in kilometers.
    double f30;    ///< Daily F30 solar flux input.
    double f30m;   ///< Mean F30 solar flux input.
    double tz;     ///< Temperature at the specified altitude in kelvin.
    double tinf;   ///< Exospheric temperature in kelvin.
    double ro;     ///< Total mass density in g/cm³.
  };

  const Case cases[] = {
      {300.0, 80.0, 80.0, 835.545, 836.285, 0.93545e-14},
      {300.0, 180.0, 180.0, 1280.280, 1297.688, 0.28889e-13},
      {800.0, 80.0, 80.0, 836.285, 836.285, 0.29765e-17},
      {800.0, 180.0, 180.0, 1297.687, 1297.688, 0.31045e-16},
  };

  for (const auto& c : cases) {
    in.altitude_km = c.alt_km;
    in.f30 = c.f30;
    in.f30m = c.f30m;
    const auto out = model.value().Evaluate(in);
    if (!out) {
      dtm2020::LogError(log, "eval failed", out.error());
      return EXIT_FAILURE;
    }

    // Temperatures are printed to 0.001 K. Densities have five significant
    // figures. Preserve relative checks even for very small values at 800 km.
    if (!CheckField(in, "temperature_k", out.value().temperature_k, c.tz, 1e-3) ||
        !CheckField(in, "exospheric_temp_k", out.value().exospheric_temp_k, c.tinf, 1e-3) ||
        !CheckField(in, "density_g_cm3", out.value().density_g_cm3, c.ro, 2e-5 * c.ro)) {
      return EXIT_FAILURE;
    }
  }

  // Double precision dtm5, MCM a488a7c, with ten ap60 inputs.
  // The temperature and species calls share one damped activity vector.
  dtm2020::ResearchInputs storm{400, 0, 0, 12, 180, 120, 120};
  storm.ap60.fill(400);
  const dtm2020::ResearchInputs edge{650, -32, 30,  12,
                                     180, 140, 100, {2, 2, 200, 2, 2, 42, 2, 2, 2, 2}};
  const auto check = [&](const auto& query, double expected, const char* label) {
    const auto sample = model.value().Evaluate(query);
    if (!sample) {
      dtm2020::LogError(log, label, sample.error());
      return false;
    }
    return CheckField(query, "density_g_cm3", sample.value().density_g_cm3, expected,
                      1e-11 * expected);
  };
  const bool storm_ok = check(storm, 9.643759885585626e-15, "high activity");
  const bool edge_ok = check(edge, 4.495778542159159e-17, "latitude bin");
  // Cases 7167, 7177 and 7187 in the promoted dtm5 branch grid. The degree
  // round trip puts 30 degrees just below the integer bin change.
  dtm2020::ResearchInputs branch{400, 29.999, 0,   23.999,
                                 60,  140,    100, {2, 10, 200, 3, 5, 42, 30, 50, 9, 6}};
  const bool below = check(branch, 1.7322918169892377e-15, "below latitude boundary");
  branch.latitude_deg = 30.;
  const bool on = check(branch, 1.7322908089447536e-15, "at latitude boundary");
  branch.latitude_deg = 30.001;
  const bool above = check(branch, 1.7832882862312945e-15, "above latitude boundary");
  return storm_ok && edge_ok && below && on && above ? EXIT_SUCCESS : EXIT_FAILURE;
}
